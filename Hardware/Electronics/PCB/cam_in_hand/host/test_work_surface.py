import numpy as np
from work_surface import fit_surface, reciprocal_surface


def scene():
    y,x = np.indices((241,321), dtype=float)
    base = np.stack([x-160,y-120,12+.02*(x-160)],axis=-1)
    # Synthetic pinhole at 1012 mm, focal 1000 pixels, looking down.
    projection = np.array([[1000.,0,-160,160*1012],[0,-1000.,-120,120*1012],[0,0,-1,1012]])
    return base,np.zeros(x.shape,bool),projection


def trial(base,mask,proj,endpoint,raw=0.):
    return reciprocal_surface(base,mask,np.array([[endpoint]],float),
        np.array([0.,0.,212.]),proj,np.array([[raw]],float),np.array([[[0.,0.,12.]]]))


def test_tilt_offset_and_sensor_bias():
    b,m,p=scene()
    rng=np.random.default_rng(52)
    b[:,:,2]+=rng.normal(0,3,m.shape)
    good=trial(b,m,p,[0,0,12])
    assert good['range_plane_used'].item()
    assert abs(good['range_residual_mm'].item()) < .3
    shifted=trial(b,m,p,[0,0,-3],raw=15)
    np.testing.assert_array_equal(shifted['stereo_plane_coefficients'],good['stereo_plane_coefficients'])
    assert shifted['range_residual_mm'].item() > 14.7
    assert shifted['range_raw_residual_mm'].item() == 15


def test_jaw_hole_and_outside_fov_cannot_pair_with_background():
    b,m,p=scene()
    m[120,160]=True
    for point in ([0,0,62],[1000,0,12],[0,0,1100],[np.nan,0,12]):
        out=trial(b,m,p,point,raw=-50)
        assert not out['range_reciprocal'].item()
        assert np.isnan(out['range_residual_mm'].item())
        assert out['range_raw_residual_mm'].item()==-50
    m[:]=False
    b[120,160]=np.nan
    assert not trial(b,m,p,[0,0,62])['range_plane_used'].item()


def test_raised_patch_is_not_projected_down_to_table():
    for height in (12,50):
        b,m,p=scene()
        b[114:127,154:167,2]+=height
        # Deliberately conflicting comparison on the separate raised surface.
        out=reciprocal_surface(b,m,np.array([[[0.,0.,12+height+10]]]),
            np.array([0.,0.,212.]),p,np.array([[-10.]]),np.array([[[0.,0.,12+height]]]))
        assert not out['range_plane_used'].item()
        assert out['range_residual_mm'].item()==-10


def test_no_fit_for_multi_level_or_poorly_constrained_support():
    b,m,_=scene()
    b[:120,:,2]+=70
    assert fit_surface(b,m) is None
    b,_,_=scene()
    m[10:]=True
    assert fit_surface(b,m) is None
