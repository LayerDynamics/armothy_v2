from types import SimpleNamespace

import numpy as np
from oh4_rgb import ColorTrack
from shape_transfer import landing_guard


def test_detection_filter_cannot_erase_camera_data():
    frame = np.full((240, 320, 3), [46, 89, 140], np.uint8)
    frame[115:125, 65:75] = frame[115:125, 245:255] = [224, 56, 51]
    expected = frame.copy()
    bench = SimpleNamespace(rays={'oh4_rgb': np.empty((480,640,3))},
                            cal={'rgb':dict(base_from_rgb=np.eye(4), K=np.eye(3))},
                            plant=SimpleNamespace(data=SimpleNamespace(time=1.)),
                            cast=lambda _: (frame, None))
    track = ColorTrack(bench)
    def filter_left(image):
        image[:, :160] = 0
    assert track.capture(8, [410,240,1], filter_detection=filter_left) == 'matched'
    np.testing.assert_array_equal(track.images[0], expected)
    np.testing.assert_array_equal(frame, expected)


def test_repeated_obstruction_survives_temporary_occlusion():
    xy = np.mgrid[-16:17:4,-16:17:4].reshape(2,-1).T
    xyz = np.column_stack([xy, np.zeros(len(xy))])
    record = dict(surface_history_mm=xyz.copy(), surface_age_us=np.full(len(xy), 150000),
                  surface_source_mask=np.full(len(xy), 2))
    def check(age=0):
        return landing_guard(np.zeros(3),18,600000,600000-age,record,xyz,[0,0,120])['reason']
    assert check() is None
    assert check(80000) == 'Stale landing observation'
    record['surface_history_mm'][40,2] = 16
    assert check() == 'Raised landing obstruction'
    record['surface_history_mm'][40,2] = 0
    xyz[40,2] = 16
    assert check() == 'Raised landing obstruction'
    xyz[40,2] = 0
    record['surface_age_us'][:40] = 501000
    assert check() == 'Unobserved landing patch'
