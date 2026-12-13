from dataclasses import replace
import numpy as np
from stream import Decoder, Record, OH4_RGB, encode
from overhead_color import register_color


def test_delayed_rgb_uses_original_pair_mask(monkeypatch):
    from itertools import islice
    from threading import Event
    import benchmark_split
    import reconstruct
    import pytest

    class Ready(Exception):
        pass

    fixture = {}
    def capture(chunks,cal,poses,masks,*args,**kwargs):
        fixture.update(wire=list(islice(chunks,4)),cal=cal,poses=poses,masks=masks)
        raise Ready
    monkeypatch.setattr(benchmark_split,'reconstruct',capture)
    with pytest.raises(Ready):
        benchmark_split.benchmark(640,1,500,oh4=True,h4=True,moving=True)
    key = '42-1-4'
    def replay(chunks, overlap):
        results = {}
        def collect(name,r):
            if name == key:
                for k in ('rgb_source','rgb_nearest_stereo_index','scene_color_rows',
                          'scene_color_rgb8','scene_cloud_wrist_pixel','overhead_identity'):
                    results[k] = r[k].copy()
        stats = reconstruct.reconstruct(chunks,fixture['cal'],fixture['poses'],
                                        fixture['masks'],collect,overlap=overlap)
        assert stats['registered_rgb'] == 1 and len(results['scene_color_rows'])
        return results
    expected = replay(fixture['wire'],False)
    reused = Event()
    def delayed(*args):
        assert reused.wait(5)
        return register_color(*args)
    def producer():
        yield from fixture['wire']
        fixture['masks'][key].fill(True)
        reused.set()
    monkeypatch.setattr(reconstruct,'register_color',delayed)
    actual = replay(producer(),True)
    for k in expected:
        np.testing.assert_array_equal(actual[k],expected[k])


def test_cloud_color_requires_time_visibility_and_geometric_agreement():
    from overhead_color import cloud_appearance
    cam = dict(K=[[100,0,320],[0,100,240],[0,0,1]], D=[0]*5,base_from_rgb=np.eye(4))
    cal = dict(rgb=cam,rgb_max_window_us=2000,
               timing=dict(uncertainty_us=dict(rgb=5),residual_mm_s=500,budget_mm=1))
    channels = {k:dict(usable=True,duration_us=50,uncertainty_us=5) for k in ['range','hand_camera']}
    lookup = np.full((240,320),-1)
    lookup[120,160] = 0
    r = dict(rgb_source=[42,1,1,10000,50], hand_us=10000,range_observed_us=10000,
             base_mm=np.array([[[0,0,200.]]]),confidence=np.ones((1,1)),
             scene_hand_veto=False,rgb_nearest_stereo_index=lookup,
             scene_cloud_source=np.array([0,2,2,1]),scene_cloud_source_index=np.array([0,1,2,3]),
             scene_cloud_base_mm=np.array([[0,0,200.],[0,0,201],[0,0,218],[0,0,200]]),
             scene_cloud_stereo_confidence=np.array([1.,0,0,0]),
             scene_cloud_range_sigma_mm=np.array([np.nan,1,1,1]),
             scene_cloud_wrist_pixel=np.array([7,8,9,10]),overhead_rgb8=np.zeros((240,320,3),'u1'))
    r['overhead_rgb8'][120,160] = [210,30,40]
    out = cloud_appearance(r,cal,channels)
    assert out['scene_color_rows'].tolist()==[0,1]
    assert out['scene_color_rgb8'].tolist()==[[210,30,40]]*2
    for invalid in (dict(scene_hand_veto=True),dict(hand_us=5000),dict(range_observed_us=5000)):
        assert cloud_appearance(dict(r,**invalid),cal,channels)['scene_color_rows'].tolist()==[0]


def test_crop_wire_and_registration():
    image = np.zeros((240,320,3),np.uint8)
    image[120,160] = [224,56,51]
    rgb = Record(OH4_RGB,3,42,1,1,0,20000,50,5,image.tobytes())
    pair = tuple(replace(rgb,kind=i,seq=i+1,pair=1,payload=bytes(640*480)) for i in (1,2))
    cal = dict(device=42,revision=5,rgb_max_window_us=2000,
               timing=dict(residual_mm_s=500,budget_mm=1,uncertainty_us=dict(rgb=5,left=5,right=5)),
               rgb=dict(K=[[100,0,320],[0,100,240],[0,0,1]],D=[0]*5,size=[640,480],
                        base_from_rgb=np.eye(4)))
    points = np.array([[[0,0,300],[0,0,200],[0,0,-1],[2,0,100],[500,0,1],[5,0,100]]],float)
    mask = np.array([[False,False,False,True,False,False]])
    def run(record):
        return register_color(record,pair,cal,points,mask)
    out = run(next(Decoder().feed(encode(rgb))))
    np.testing.assert_array_equal(out['overhead_rgb8'],image)
    ids = out['rgb_nearest_stereo_index']
    assert ids[120,160] == 1 and ids[120,165] == 5 and (ids>=0).sum()==2
    assert out['rgb_window_us']==60
    for change in (dict(us=18000),dict(us=22000),dict(exposure=4100),dict(flags=1),
                   dict(epoch=2),dict(device=43),dict(calibration=4),dict(exposure=0)):
        assert not run(replace(rgb,**change))
    for change in (dict(pair=1),dict(flags=7),dict(payload=image.tobytes()[:-1])):
        assert not list(Decoder().feed(encode(replace(rgb,**change))))
    cal['timing']['uncertainty_us']['rgb'] = np.nan
    assert not run(rgb)


def test_color_pixel_order_and_visibility(monkeypatch):
    import fusion
    from overhead_color import _color_index
    k = np.array([[100.,0,320],[0,100,240],[0,0,1]])
    d = np.zeros(5)
    pose = np.eye(4)
    pose[:3,3] = [8,-6,12]
    pose[:3,:3] = [[0,-1,0],[1,0,0],[0,0,1]]
    local = np.array([[[0,0,300],[0,0,100],[0,0,100],[0,0,20],
                       [1.5,0,100],[0,-120,100],[160,0,100],[0,0,-1],[np.nan,0,1]]])
    base = local @ pose[:3,:3].T + pose[:3,3]
    mask = np.zeros(base.shape[:2],bool)
    mask[0,3] = True
    index = _color_index(base,mask,pose,k,d).reshape(240,320)
    assert np.count_nonzero(index >= 0) == 3
    assert (index[120,160],index[120,162],index[0,160]) == (2,4,5)
    monkeypatch.setattr(fusion,'_native',None)
    np.testing.assert_array_equal(index.ravel(),_color_index(base,mask,pose,k,d))
