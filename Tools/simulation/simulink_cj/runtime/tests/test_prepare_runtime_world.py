"""只在临时目录核对运行world精确后处理与保护边界，不启动Gazebo。"""
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

SCRIPT = Path(__file__).resolve().parents[1] / 'prepare_runtime_world.py'
SPEC = importlib.util.spec_from_file_location('cj_world_prepare', SCRIPT)
p = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(p)


class PrepareTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory(prefix='cj-world-postprocess-')
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        self.generated = self.root / 'generated'
        self.generated.mkdir()
        (self.generated / 'parameters.json').write_text(json.dumps({'assembly': {'px4_reference': {
            'reference_pose': 'zero_joint_positions', 'assembly_nominal_cg_flu_m': [0, 0, .04],
            'parameters': {'EKF2_IMU_POS_Z': .025}}}}))
        self.source = self.root / 'source.sdf'
        self.output = self.root / 'world.sdf'
        sdf = ET.Element('sdf', version='1.10')
        world = ET.SubElement(sdf, 'world', name='test_world')
        physics = ET.SubElement(world, 'physics', name='physics', type='ignored')
        p.set_text(physics, 'max_step_size', .004)
        ET.SubElement(world, 'plugin', filename='gz-sim-physics-system', name='gz::sim::systems::Physics')
        ET.SubElement(world, 'plugin', filename='TargetTrajectory', name='scenario02::TargetTrajectory')
        p.set_text(world, 'gravity', '0 0 -9.80665')
        p.set_text(ET.SubElement(world, 'wind'), 'linear_velocity', '3 4 1')
        sphere = ET.SubElement(world, 'spherical_coordinates')
        for key, value in [('latitude_deg', 32), ('longitude_deg', 119), ('elevation', 4), ('heading_deg', 0)]:
            p.set_text(sphere, key, value)
        for name in ('aircraft_1', 'uncontrolled_2'):
            model = ET.SubElement(world, 'model', name=name)
            p.set_text(model, 'pose', '1 2 5 0 0 0')
            base = ET.SubElement(model, 'link', name='base_link')
            ET.SubElement(base, 'collision', name='body')
            for kind in ('imu', 'navsat', 'camera'):
                sensor = ET.SubElement(base, 'sensor', name=kind, type=kind)
                p.set_text(sensor, 'pose', '0 0 .015 0 0 0')
            ET.SubElement(model, 'joint', name='protected_joint', type='fixed')
            ET.SubElement(model, 'plugin', name='two_axis::GimbalController', filename='protected-controller')
            for channel in range(4):
                motor = ET.SubElement(model, 'plugin', name=p.MOTOR, filename='motor')
                p.set_text(motor, 'motorNumber', channel)
            ET.SubElement(model, 'plugin', name=p.AERO, filename='aero')
        ET.ElementTree(sdf).write(self.source)
        self.libraries = []
        for name in ('engine.so', 'driver.so', 'environment.so'):
            path = self.root / name
            path.write_bytes(b'fixture-library')
            self.libraries.append(path)
        self.aircraft = [{'id': 1, 'model': 'aircraft_1', 'generated_model_dir': self.generated,
                          'source_socket': self.root / 'worker.sock'}]

    def prepare(self, **kwargs):
        return p.prepare_runtime_world(self.source, self.output, self.aircraft,
            engine_path=self.libraries[0], driver_path=self.libraries[1], environment_plugin_path=self.libraries[2],
            **kwargs)

    def test_only_controlled_aircraft_dynamics_are_removed(self):
        original = self.source.read_bytes()
        metadata = self.prepare()
        world = ET.parse(self.output).getroot().find('world')
        controlled = world.find("model[@name='aircraft_1']")
        untouched = world.find("model[@name='uncontrolled_2']")
        self.assertFalse(controlled.findall(f"plugin[@name='{p.MOTOR}']"))
        self.assertFalse(controlled.findall(f"plugin[@name='{p.AERO}']"))
        self.assertEqual(len(untouched.findall(f"plugin[@name='{p.MOTOR}']")), 4)
        self.assertEqual(len(controlled.findall('.//sensor')), 3)
        self.assertEqual(len(controlled.findall('joint')), 1)
        self.assertEqual(len(controlled.findall('.//collision')), 1)
        self.assertIsNotNone(world.find("plugin[@name='scenario02::TargetTrajectory']"))
        driver = controlled.find("plugin[@name='cj_kinematic::Driver']")
        self.assertEqual(driver.findtext('source_protocol'), 'env_v1')
        self.assertEqual(driver.findtext('disturbance'), 'false')
        self.assertEqual(driver.findtext('parallel_requests'), 'true')
        coordinator = world.find("plugin[@name='cj_kinematic::Coordinator']")
        self.assertEqual(coordinator.get('filename'), str(self.libraries[1]))
        self.assertEqual(coordinator.findtext('expected_models'), '1')
        self.assertEqual(coordinator.findtext('step_size'), '0.001')
        self.assertEqual(coordinator.findtext('real_time_factor'), '1.0')
        self.assertEqual(coordinator.findtext('max_catchup_s'), '0.05')
        self.assertEqual(world.findtext('physics/real_time_factor'), '0')
        self.assertTrue(metadata['parallel_requests'])
        self.assertEqual(metadata['models'][0]['base_pose_enu']['position'], [1, 2, 5])
        self.assertEqual(metadata['models'][0]['imu']['position_cg_frd'], [0, 0, .025])
        self.assertEqual(metadata['world_meta']['wind_enu'], [3, 4, 1])
        self.assertEqual(self.source.read_bytes(), original)

    def test_serial_comparison_keeps_coordinator_unloaded(self):
        metadata = self.prepare(parallel_requests=False)
        world = ET.parse(self.output).getroot().find('world')
        self.assertIsNone(world.find("plugin[@name='cj_kinematic::Coordinator']"))
        driver = world.find("model[@name='aircraft_1']/plugin[@name='cj_kinematic::Driver']")
        self.assertEqual(driver.findtext('parallel_requests'), 'false')
        self.assertFalse(metadata['parallel_requests'])

    def test_parallel_group_counts_only_controlled_models(self):
        self.aircraft.append({'id': 2, 'model': 'uncontrolled_2', 'generated_model_dir': self.generated,
                              'source_socket': self.root / 'worker2.sock'})
        metadata = self.prepare(step_s=.004)
        world = ET.parse(self.output).getroot().find('world')
        self.assertEqual(world.findtext("plugin[@name='cj_kinematic::Coordinator']/expected_models"), '2')
        self.assertEqual(len(world.findall("model/plugin[@name='cj_kinematic::Driver']")), 2)
        self.assertEqual(len(metadata['models']), 2)

    def test_existing_coordinator_is_rejected_without_output(self):
        tree = ET.parse(self.source)
        ET.SubElement(tree.getroot().find('world'), 'plugin', name='cj_kinematic::Coordinator', filename='old')
        tree.write(self.source)
        with self.assertRaisesRegex(ValueError, '协调器'):
            self.prepare()
        self.assertFalse(self.output.exists())

    def test_nonzero_heading_is_rejected_without_output(self):
        tree = ET.parse(self.source)
        tree.find('.//heading_deg').text = '10'
        tree.write(self.source)
        with self.assertRaisesRegex(ValueError, 'heading'):
            self.prepare()
        self.assertFalse(self.output.exists())

    def test_missing_motor_does_not_silently_pass(self):
        tree = ET.parse(self.source)
        model = tree.find(".//model[@name='aircraft_1']")
        model.remove(model.find(f"plugin[@name='{p.MOTOR}']"))
        tree.write(self.source)
        with self.assertRaisesRegex(ValueError, 'motor'):
            self.prepare()
        self.assertFalse(self.output.exists())

    def test_existing_output_is_not_overwritten(self):
        self.output.write_text('保留证据')
        with self.assertRaisesRegex(ValueError, '覆盖'):
            self.prepare()
        self.assertEqual(self.output.read_text(), '保留证据')

    def test_aisheng_d65_controller_is_protected(self):
        tree = ET.parse(self.source)
        model = tree.find(".//model[@name='aircraft_1']")
        plugin = model.find("plugin[@name='two_axis::GimbalController']")
        plugin.set('name', 'aisheng_d65::GimbalController')
        plugin.set('filename', 'libgz-aisheng-d65-controller.so')
        tree.write(self.source)
        self.prepare()
        world = ET.parse(self.output).getroot().find('world')
        controlled = world.find("model[@name='aircraft_1']")
        self.assertIsNotNone(controlled.find("plugin[@name='aisheng_d65::GimbalController']"))


    def test_hf2603_controller_is_protected(self):
        tree = ET.parse(self.source)
        model = tree.find(".//model[@name='aircraft_1']")
        plugin = model.find("plugin[@name='two_axis::GimbalController']")
        plugin.set('name', 'hf_2603::GimbalController')
        plugin.set('filename', 'gz-hf-2603-controller')
        tree.write(self.source)
        self.prepare()
        world = ET.parse(self.output).getroot().find('world')
        controlled = world.find("model[@name='aircraft_1']")
        self.assertIsNotNone(controlled.find("plugin[@name='hf_2603::GimbalController']"))


if __name__ == '__main__':
    unittest.main()
