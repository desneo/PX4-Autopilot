"""实时worker的因果时序契约；物理数值由真实模型对照另外验证。"""
import configparser
from pathlib import Path
import sys
import tempfile
import unittest
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from cj_worker import Worker
from environment import EnvironmentFrame, rotate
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


if __name__ == '__main__':
    unittest.main()
