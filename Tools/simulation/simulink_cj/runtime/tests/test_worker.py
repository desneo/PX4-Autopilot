"""实时worker的因果时序契约；物理数值由真实模型对照另外验证。"""
import configparser
from pathlib import Path
import socket
import sys
import tempfile
import unittest
from unittest.mock import patch
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from cj_worker import Worker
from environment import EnvironmentFrame, rotate
from hil import HilError, HilUdp, mavlink_dialect
from model import OUTPUT_KEYS

WORLD = '''<sdf version="1.9"><world name="w"><gravity>0 0 -9.8</gravity>
<spherical_coordinates><surface_model>EARTH_WGS84</surface_model><world_frame_orientation>ENU</world_frame_orientation>
<latitude_deg>32</latitude_deg><longitude_deg>119</longitude_deg><elevation>4</elevation><heading_deg>0</heading_deg>
</spherical_coordinates></world></sdf>'''


class ClockPlant:
    def __init__(self):
        self.time_ns = 0
        self.calls = []

    def initialize(self, nav, motors, env):
        self.calls.append(('initialize', self.time_ns, motors, env))
        self.output = dict.fromkeys(OUTPUT_KEYS, 0.)
        for key,value in zip(('x_n_m','y_n_m','z_n_m'),nav.position_ned_m):
            self.output['state.'+key]=value
        for index,value in enumerate(nav.quaternion_wxyz,1):
            self.output[f'state.q[{index}]']=value
        rotation=np.column_stack([rotate(nav.quaternion_wxyz,axis) for axis in np.eye(3)])
        for index,value in enumerate(rotation.T.flatten(order='F'),1):
            self.output[f'state.DCM_n2b[{index}]']=value
        return self.output.copy()

    def evaluate(self, motors, env):
        self.calls.append(('evaluate', self.time_ns, motors, env))
        return self.output.copy()

    def advance(self, motors, env):
        self.time_ns += 1_000_000
        self.calls.append(('advance', self.time_ns, motors, env))
        return self.output.copy()

    def prepare(self, motors, env):
        self.calls.append(('prepare', self.time_ns, motors, env))
        return self.output.copy()


class UdpProbe:
    def __init__(self, motors):
        self.motors = motors
        self.last_receive_s = 0.
        self.last_actuator_timestamp = 0
        self.messages = []

    def send(self, message):
        self.messages.append(message)

    def handshake(self):
        pass

    def receive(self, now):
        self.last_receive_s = now

    def controls(self, now, allow_bootstrap=False):
        return self.motors


class WorkerTimingTest(unittest.TestCase):
    def test_four_substeps_endpoint_and_independent_instances(self):
        with tempfile.TemporaryDirectory() as directory:
            world = Path(directory)/'world.sdf'
            world.write_text(WORLD)
            config = configparser.ConfigParser()
            config.read_dict({'model': {'cg_flu_m': '0 0 .04', 'ground_reference_flu_m': '0 0 -.215'},
                              'environment': {'world_path': str(world)},
                              'hil': {'control_wait_s': '0'}})
            meta = dict(gravity_enu=(0, 0, -9.8), wind_enu=(2, 1, 0),
                        temperature_sea_level_K=288.15, pressure_sea_level_Pa=101325.,
                        temperature_gradient_K_per_m=-.0065, latitude_deg=32., longitude_deg=119.,
                        elevation_m=4., heading_deg=0.)
            requests = [EnvironmentFrame(i+1, i*4_000_000, (i+1)*4_000_000, i*4_000_000,
                                         (0, 0, .96), (1, 0, 0, 0), (0, 0, 0), (0, 0, 0), meta)
                        for i in range(2)]
            a, b = ClockPlant(), ClockPlant()
            ua, ub = UdpProbe((.2, .3, .4, .5)), UdpProbe((.5, .4, .3, .2))
            wa = Worker(config, lambda record: None, lambda e, n: 0., ua, a)
            wb = Worker(config, lambda record: None, lambda e, n: 0., ub, b)
            for request in requests:
                frame = wa.frame(request)
                self.assertEqual((frame.start_ns, frame.end_ns), (request.start_ns, request.end_ns))
            self.assertEqual(a.time_ns, 8_000_000)
            self.assertEqual(b.time_ns, 0)
            wb.frame(requests[0])
            self.assertEqual(b.time_ns, 4_000_000)
            updates = [call for call in a.calls if call[0] == 'advance']
            self.assertEqual(len(updates), 8)
            self.assertTrue(all(call[2] == (0.,)*4 for call in updates[:4]))
            self.assertTrue(all(call[2] == ua.motors for call in updates[4:]))
            self.assertEqual([message.time_usec for message in ua.messages if message.get_type() == 'HIL_SENSOR'], [0, 4000])
            self.assertIs(updates[0][3], updates[3][3])
            with self.assertRaisesRegex(ValueError, '不连续'):
                wa.frame(requests[0])
            class WrongInitialPlant(ClockPlant):
                def initialize(self, nav, motors, env):
                    result=super().initialize(nav,motors,env)
                    result['state.x_n_m']+=1.
                    return result
            bad_udp=UdpProbe((0.,)*4)
            bad=Worker(config,lambda record: None,lambda e,n: 0.,bad_udp,WrongInitialPlant())
            with self.assertRaisesRegex(RuntimeError,'NavInit'):
                bad.frame(requests[0])
            self.assertEqual(bad_udp.messages,[])


class WorkerControlsUdpTest(unittest.TestCase):
    """真实MAVLink编码/loopback收包配合等待边界替身，不启动PX4或场景。"""

    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        world = Path(self.directory.name)/'world.sdf'
        world.write_text(WORLD)
        self.px4 = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.px4.bind(('127.0.0.1', 0))
        self.addCleanup(self.px4.close)
        self.udp = HilUdp(('127.0.0.1', 0), self.px4.getsockname(), 1, actuator_timeout_s=.05)
        self.addCleanup(self.udp.close)
        self.mavlink = mavlink_dialect()
        self.encoder = self.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
        config = configparser.ConfigParser()
        config.read_dict({'model': {'cg_flu_m': '0 0 .04', 'ground_reference_flu_m': '0 0 -.215'},
                          'environment': {'world_path': str(world)},
                          'hil': {'control_wait_s': '.02', 'bootstrap_timeout_s': '.01'}})
        self.worker = Worker(config, lambda record: None, lambda e, n: 0., self.udp, ClockPlant())

    def send_controls(self, timestamp_us, first_four=(.1, .2, .3, .4), armed=True):
        message = self.mavlink.MAVLink_hil_actuator_controls_message(
            timestamp_us, [*first_four, *([0.]*12)], 128 if armed else 0, 1)
        self.px4.sendto(message.pack(self.encoder), self.udp.local_address)

    def assert_mapped(self, actual, first_four):
        for value, expected in zip(actual, (first_four[0], first_four[3], first_four[1], first_four[2])):
            self.assertAlmostEqual(value, expected, places=6)

    def test_queued_current_step_controls_are_consumed_without_wait(self):
        self.send_controls(4000, (.11, .22, .33, .44))
        with patch('cj_worker.select.select', side_effect=AssertionError('已收到本步控制，不应重复等待')):
            motors = self.worker.controls(4_000_000)
        self.assert_mapped(motors, (.11, .22, .33, .44))
        self.assertEqual(self.udp.received_messages, 1)
        self.assertEqual(self.udp.last_actuator_timestamp, 4000)
        self.assertEqual(self.udp.last_receive_s, .004)

    def test_old_step_packet_still_waits_and_consumes_new_control(self):
        self.send_controls(4000)
        def ready_with_current_step(readers, writers, errors, timeout):
            # 首轮drain已解码旧步包；模拟有界等待期间真正到达的新步MAVLink包。
            self.assertEqual(self.udp.last_actuator_timestamp, 4000)
            self.send_controls(8000, (.21, .32, .43, .54))
            return readers, [], []
        with patch('cj_worker.select.select', side_effect=ready_with_current_step) as wait:
            motors = self.worker.controls(8_000_000)
        wait.assert_called_once_with([self.udp.socket], [], [], .02)
        self.assert_mapped(motors, (.21, .32, .43, .54))
        self.assertEqual(self.udp.received_messages, 2)
        self.assertEqual(self.udp.last_actuator_timestamp, 8000)

    def test_heartbeat_does_not_replace_actuator_ready_condition(self):
        heartbeat = self.mavlink.MAVLink_heartbeat_message(
            self.mavlink.MAV_TYPE_QUADROTOR, self.mavlink.MAV_AUTOPILOT_PX4, 0, 0,
            self.mavlink.MAV_STATE_ACTIVE, 3)
        self.px4.sendto(heartbeat.pack(self.encoder), self.udp.local_address)
        with patch('cj_worker.select.select', return_value=([], [], [])) as wait:
            self.assertEqual(self.worker.controls(4_000_000), (0.,)*4)
        wait.assert_called_once_with([self.udp.socket], [], [], .02)
        self.assertEqual(self.udp.received_messages, 1)
        self.assertIsNone(self.udp.last_receive_s)
        self.assertIsNone(self.udp.last_actuator_timestamp)

    def test_bounded_wait_preserves_bootstrap_deadline(self):
        with patch('cj_worker.select.select', return_value=([], [], [])) as wait:
            self.assertEqual(self.worker.controls(0), (0.,)*4)
            self.assertEqual(self.worker.controls(10_000_000), (0.,)*4)
            with self.assertRaisesRegex(RuntimeError, '自举超时'):
                self.worker.controls(10_000_001)
        self.assertEqual(wait.call_count, 3)
        for call in wait.call_args_list:
            self.assertEqual(call.args, ([self.udp.socket], [], [], .02))

    def test_pause_same_sim_time_keeps_cache_then_resume_enforces_age(self):
        self.send_controls(4000)
        with patch('cj_worker.select.select', side_effect=AssertionError('相同仿真时刻有控制，不应等待')):
            first = self.worker.controls(4_000_000)
            self.assertEqual(self.worker.controls(4_000_000), first)
            self.assertEqual(self.worker.controls(4_000_000), first)
        self.assertEqual(self.udp.last_receive_s, .004)
        with patch('cj_worker.select.select', return_value=([], [], [])) as wait:
            # 恢复到下一步时可在接收超时内保持旧控制，但仍保留有界等待。
            self.assertEqual(self.worker.controls(8_000_000), first)
            self.assertEqual(self.udp.last_receive_s, .004)
            with self.assertRaisesRegex(HilError, '失联'):
                self.worker.controls(60_000_000)
        self.assertEqual(wait.call_count, 2)
        self.assertEqual(self.udp.received_messages, 1)

    def test_disarmed_current_step_still_returns_safe_zero_without_wait(self):
        self.send_controls(8000, (.7, .6, .5, .4), armed=False)
        with patch('cj_worker.select.select', side_effect=AssertionError('本步解锁状态已经收到，不应等待')):
            self.assertEqual(self.worker.controls(8_000_000), (0.,)*4)
        self.assertEqual(self.udp.last_actuator_timestamp, 8000)


if __name__ == '__main__':
    unittest.main()
