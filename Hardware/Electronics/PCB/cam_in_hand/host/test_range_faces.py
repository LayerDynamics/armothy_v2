import numpy as np
from scene_map import range_faces


def test_patch_uses_only_same_time_complete_cells():
    labels = np.zeros((42,54),int)
    labels[:2,:2] = 1
    r = dict(scene_hand_veto=False, scene_range_new=True, scene_range_within_budget=True,
             range_observed_us=12, reference_us=12, scene_cloud_source=np.array([0,1,2,1,1]),
             scene_cloud_range_sigma_mm=np.ones(5), range_status=np.full_like(labels,5),
             scene_range_relief_label=labels, scene_cloud_source_index=np.array([99,0,1,54,55]),
             scene_cloud_base_mm=np.array([[0,0,0],[0,0,15],[3,0,15],[0,3,15],[3,3,15]],float))
    np.testing.assert_array_equal(range_faces(r),[[1,2,4],[1,4,3]])
    for key,value in dict(scene_hand_veto=True,scene_range_new=False,
                          scene_range_within_budget=False,range_observed_us=11,
                          scene_cloud_source=np.array([0,1,1,1,0]),
                          scene_cloud_range_sigma_mm=np.array([1,1,1,1,3])).items():
        assert not range_faces({**r,key:value}).size
    labels[1,1] = 2
    assert not range_faces(r).size
    labels[1,1] = 1
    r['scene_cloud_base_mm'][-1,-1] += 6
    assert not range_faces(r).size
    r['scene_cloud_base_mm'][-1,-1] += 30
    assert not range_faces(r).size
