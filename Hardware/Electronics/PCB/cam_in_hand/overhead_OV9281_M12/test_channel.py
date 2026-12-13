"""Analytic and regression checks for the OH3 two-port approximation."""
import unittest
from unittest.mock import MagicMock
from transition_summary import load, required_runs
import numpy as np
from channel import OMEGA, chain, diagnostics, incident_solution, line, matrix, shunt, waves
from channel_sections import route, section


class TestChannel(unittest.TestCase):
    def test_boundary_comparison_rejects_changed_inputs(self):
        from boundary_comparison import verify
        from unittest.mock import patch
        import xml.etree.ElementTree as ET
        def xml(wall,geometry='D1'):
            return ET.fromstring(f'<openEMS><FDTD NumberOfTimesteps="5000">'
                f'<Excitation Type="10"/><BoundaryCond xmin="{wall}" xmax="{wall}" '
                f'ymin="{wall}" ymax="{wall}" zmin="PML_4" zmax="PML_4"/></FDTD>'
                f'<ContinuousStructure name="{geometry}"/></openEMS>')
        t = np.arange(5000)*1e-13
        v = np.exp(-.5*((t-1.6e-10)/2e-11)**2)-np.exp(-.5*((t-2.6e-10)/2e-11)**2)
        def check(trial,signal=v):
            with patch('boundary_comparison.ET.parse',side_effect=[xml('PML_4'),trial]), \
                    patch('boundary_comparison.np.loadtxt',return_value=np.column_stack((t,signal))):
                verify(MagicMock(),MagicMock(),'MUR')
        check(xml('MUR'))
        with self.assertRaisesRegex(ValueError,'geometry'):
            check(xml('MUR','D0'))
        with self.assertRaisesRegex(ValueError,'termination'):
            check(xml('PML_4'))
        with self.assertRaisesRegex(ValueError,'imbalance'):
            check(xml('MUR'),v+1e-6)

    def test_diagnostic_pulse_excluded_from_production(self):
        folder = MagicMock()
        (folder/'out.log').read_text.return_value = 'sha CSI_D1_1 pitch 2.018\nDIAGNOSTIC balanced pulse'
        with self.assertRaisesRegex(ValueError,'unexpected boundary or excitation'):
            load(folder,'sha','CSI_D1_1')

    def test_tem_reference(self):
        from tem_reference import reference, PER_MM, Z
        # Independent even and odd half-line input admittances.
        for holdout,width,length,end in ((False,1.,6.,.3),(True,.8,4.,.5)):
            beta = OMEGA*PER_MM
            y = 1j*100*width/Z
            even = y*(np.tan(beta*end)+np.tan(beta*length/2))
            odd = y*(np.tan(beta*end)-1/np.tan(beta*length/2))
            s = reference(holdout)
            for sign,admittance in ((1,even),(-1,odd)):
                np.testing.assert_allclose(s[:,0,0]+sign*s[:,0,1],
                    (1-admittance)/(1+admittance),atol=1e-13)
            self.assertAlmostEqual(diagnostics(s)['max_power_gain'],1.)

    def test_drive_set(self):
        runs = required_runs()
        self.assertEqual(len(runs),40)
        for case in runs:
            self.assertIn(case[:-1] + ('2' if case.endswith('1') else '1'),runs)

    def test_diagnostic_launch_rejected(self):
        folder = MagicMock()
        (folder/'out.log').read_text.return_value = 'sha CSI_D1_1 pitch 2.018\nPORT TEST'
        with self.assertRaisesRegex(ValueError,'diagnostic port geometry'):
            load(folder,'sha','CSI_D1_1')

    def test_secondary_incident_wave(self):
        a = matrix(1.,.004j,.006,1.)
        s = waves(line([115.],[120.]))
        np.testing.assert_allclose(incident_solution(a,s@a),s,atol=1e-14)
        with self.assertRaises(ValueError):
            incident_solution(matrix(1,1,1,1),s)

    def test_coherent_power(self):
        # Both columns alone return less than unity, but coherent excitation
        # exposes a nonpassive two-port.
        s = matrix(.1,.98,.98,.1)
        self.assertTrue((np.sum(abs(s)**2,axis=1)<1).all())
        self.assertGreater(diagnostics(s)['max_power_gain'],1.)

    def test_matched_line(self):
        s = waves(line([100.,100.],[70.,130.]))
        np.testing.assert_allclose(s[:,0,0],0,atol=1e-14)
        np.testing.assert_allclose(s[:,1,0],np.exp(-1j*OMEGA*200e-12),atol=1e-14)
        self.assertAlmostEqual(diagnostics(s)['max_power_gain'],1.)

    def test_quarter_wave(self):
        # 125 ohm line terminated in 100 ohm gives 156.25 ohm at 1 GHz.
        s = waves(line([125.],[250.]))
        self.assertAlmostEqual(s[99,0,0],56.25/256.25)

    def test_shunt(self):
        s = waves(shunt(1.))
        y = 1j*OMEGA*1e-10
        np.testing.assert_allclose(s[:,0,0],-y/(2+y))
        np.testing.assert_allclose(s[:,1,0],2/(2+y))

    def test_orientation_and_cascade(self):
        a,b = line([125.],[200.]),shunt(.75)
        s = waves(a@b)
        self.assertGreater(np.max(abs(s[:,0,0]-s[:,1,1])),.01)
        np.testing.assert_allclose(chain(s[:,::-1,::-1]),b@a,atol=1e-14)
        np.testing.assert_allclose(waves(chain(s)),s,atol=1e-14)

    def test_bad_port(self):
        with self.assertRaises(ValueError):
            chain(matrix(0.,0.,0.,0.))

    def test_homogeneous(self):
        z,ps = section(True,298,100,110,4)
        self.assertAlmostEqual(z,102.239,places=2)
        self.assertAlmostEqual(ps,np.sqrt(4.5)/.299792458)

    def test_symmetric(self):
        r = [[[[0,y],[1,y],.1]] for y in (0.,.3)]
        z,t,skew = route(r,True)
        np.testing.assert_allclose(z,z[0])
        self.assertAlmostEqual(skew,0.)
        self.assertAlmostEqual(t.sum(),np.sqrt(4.5)/.299792458)

    def test_crossing(self):
        with self.assertRaises(ValueError):
            route([[[[0.,0.],[1.,0.],.1]],[[[.5,-.5],[.5,.5],.1]]],True)

    def test_mask(self):
        bare = section(False,200,100,100)
        coated = section(False,200,100,100,cover=10)
        self.assertLess(coated[0],bare[0])
        self.assertGreater(coated[1],bare[1])
        with self.assertRaises(ValueError):
            section(True,200,100,100,cover=10)


if __name__=='__main__':
    unittest.main()
