"""Current PCB solids and optical frames must agree at the actual model entry."""
import mujoco as mj
import numpy as np
from pcb_geometry import verify_current
from workbench_vision import vision_plant, H4_MACRO
from run_sil import MuJoCoPlant, ArmothySilRunner


def test_current_h4_oh4_geometry_and_camera_clearance():
    assert verify_current('H4')['solid_count'] == 306
    assert verify_current('OH4')['solid_count'] == 466
    p = vision_plant(H4_MACRO, rgb_oh4=True)
    assert mj.mj_name2id(p.model, mj.mjtObj.mjOBJ_GEOM, 'h3_thermal') == -1
    assert p.model.geom('H4_pcb').bodyid == p.model.body('h3_ring_trial').id
    mj.mj_forward(p.model, p.data)
    # A ray from each overhead optical center must reach scene geometry,
    # rather than hit its own PCB/lens as the stale pupil transform did.
    for name in ('overhead_cam', 'overhead_right_cam', 'oh4_rgb'):
        camera = p.data.cam(name)
        hit = np.zeros(1, dtype=np.int32)
        distance = mj.mj_ray(p.model, p.data, camera.xpos,
                            -camera.xmat.reshape(3, 3)[:, 2],
                            np.array([1,1,1,0,0,0], np.uint8), True, -1, hit)
        assert distance > .1, (name, distance, hit)


def test_normal_workbench_and_firmware_runner_use_current_sensors():
    normal = MuJoCoPlant(0, 0, model_name='workbench')
    explicit = vision_plant(H4_MACRO, rgb_oh4=True)
    for name in ('H4_pcb', 'H4_assembly', 'Overhead_pcb', 'Overhead_assembly'):
        assert normal.model.geom(name).id >= 0
    assert normal.model.cam('oh4_rgb').id >= 0
    assert mj.mj_name2id(normal.model, mj.mjtObj.mjOBJ_GEOM, 'h3_thermal') == -1
    np.testing.assert_allclose(normal.model.body('h3_ring_trial').pos,
                               explicit.model.body('h3_ring_trial').pos)
    np.testing.assert_allclose(normal.model.body('h3_ring_trial').quat,
                               explicit.model.body('h3_ring_trial').quat)
    from workbench_vision import Workbench
    assert Workbench(normal).h4
    runner = ArmothySilRunner(physics='mujoco', model_name='workbench', use_pty=False)
    try:
        assert runner.plant.model.geom('H4_pcb').id >= 0
        assert runner.plant.model.cam('oh4_rgb').id >= 0
        runner.step_once(1000)
    finally:
        runner.stop()


def test_sensor_physics_limits_are_explicit():
    plant = MuJoCoPlant(0, 0, model_name='workbench')
    assert not plant.sensor_physics['mass_properties_qualified']
    assert not plant.sensor_physics['sensor_contacts_enabled']
    for name in ('H4_pcb', 'H4_assembly', 'Overhead_pcb', 'Overhead_assembly'):
        geom = plant.model.geom(name)
        assert geom.contype[0] == geom.conaffinity[0] == 0
    assert plant.model.body('h3_ring_trial').mass[0] == 0
