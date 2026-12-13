"""Independent reflection recovery and rejection checks for the boundary control."""
import unittest
import numpy as np
from absorber_reference import BETA,F,separate,validate_boundary,measure
from unittest.mock import patch,MagicMock
import xml.etree.ElementTree as ET


class Boundary(unittest.TestCase):
    def test_material_and_wall_identity(self):
        root = ET.fromstring('<openEMS><FDTD><BoundaryCond xmin="PEC" xmax="PEC" '
                             'ymin="PMC" ymax="PMC" zmin="PMC" zmax="MUR" '
                             'MUR_PhaseVelocity="141323520.000255"/></FDTD>'
                             '<Material><Property Epsilon="4.5"/></Material></openEMS>')
        validate_boundary(root,'MUR')
        with self.assertRaises(ValueError):
            validate_boundary(root,'PML_8')
        root.find('FDTD/BoundaryCond').set('MUR_PhaseVelocity','299792458')
        with self.assertRaises(ValueError):
            validate_boundary(root,'MUR')

    def test_tap_clock_mismatch(self):
        folder = MagicMock()
        folder.name = '50_PEC'
        (folder/'solver.log').read_text.side_effect = [
            '(-125dB) iterations with','TEM boundary PEC 50 complete']
        signals = [np.array([[0.,1.],[dt,2.]]) for dt in (1e-12,1.1e-12)]
        with patch('absorber_reference.ET.parse'), patch('absorber_reference.validate_boundary'), \
                patch('absorber_reference.np.loadtxt',side_effect=signals):
            with self.assertRaisesRegex(ValueError,'inconsistent tap'):
                measure(folder)

    def test_mixed_waves(self):
        source = (1+.5j)*np.exp(-2j*BETA)
        for gamma in (0,1,-1,.12*np.exp(4j*BETA)):
            taps = [source*((1+gamma)*np.cos(BETA*x)+1j*(1-gamma)*np.sin(BETA*x))
                    for x in (5,3,1)]
            estimate,check = separate(taps)
            np.testing.assert_allclose(estimate,gamma,atol=1e-12)
            self.assertLess(max(check),1e-12)
            taps[1] += .01*source
            estimate,check = separate(taps)
            np.testing.assert_allclose(check,.01,atol=1e-12)

    def test_bad_excitation(self):
        for waves in (np.zeros((3,len(F))),np.full((3,len(F)),np.nan),
                      np.ones((2,len(F)))):
            with self.assertRaises(ValueError):
                separate(waves)


if __name__=='__main__':
    unittest.main()
