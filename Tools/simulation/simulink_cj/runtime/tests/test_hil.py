"""真值→传感器数学、MAVLink2字段及本机独立UDP端点回归。"""
from pathlib import Path
import math
import socket
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from environment import EnvBus, NavInit
from hil import (HilError, HilSynthesizer, HilUdp, RigidBodyState, SensorExtrinsics,
                 SENSOR_UPDATED, mavlink_dialect, normalized_controls)


NAV = NavInit((0, 0, 0), (0, 0, 0), (1, 0, 0, 0), (0, 0, 0), 32, 119, 20)
ENV = EnvBus((0, 0, 9.80665), (0, 0, 0), 288.15, 101325, 1.225, 340.3, (0,)*15)


def state(q=(1, 0, 0, 0), velocity=(0, 0, 0), acceleration=(0, 0, 0),
          omega=(0, 0, 0), alpha=(0, 0, 0), position=(0, 0, 0)):
    return RigidBodyState(position, q, velocity, acceleration, omega, alpha)


class HilMathTest(unittest.TestCase):
    def setUp(self):
        self.m = mavlink_dialect()
        self.synth = HilSynthesizer(NAV, (.2, 0, .4))

    def test_stationary_specific_force_and_freefall(self):
        sensor = self.synth.sensor(0, state(), ENV)
        self.assertEqual(sensor.zacc, -9.80665)
        self.assertEqual((sensor.xacc, sensor.yacc), (0, 0))
        freefall = self.synth.sensor(1000, state(acceleration=(0, 0, 9.80665)), ENV)
        self.assertEqual((freefall.xacc, freefall.yacc, freefall.zacc), (0, 0, 0))
        self.assertEqual(sensor.abs_pressure, 1013.25)
        self.assertAlmostEqual(sensor.temperature, 15)
        self.assertEqual(sensor.fields_updated, SENSOR_UPDATED)
        self.assertFalse(sensor.fields_updated & (1 << 10))

    def test_baro_noise_seed_reproducibility_isolation_and_unchanged_environment(self):
        before = ENV.to_dict()
        same_a = HilSynthesizer(NAV, (.2, 0, .4), baro_noise_stddev_pa=1, noise_seed=17041)
        same_b = HilSynthesizer(NAV, (.2, 0, .4), baro_noise_stddev_pa=1, noise_seed=17041)
        other = HilSynthesizer(NAV, (.2, 0, .4), baro_noise_stddev_pa=1, noise_seed=17042)
        a = [same_a.sensor(i*4000, state(), ENV).abs_pressure for i in range(3)]
        # 另一个实例的调用不影响同种子实例的局部序列。
        distinct = [other.sensor(i*4000, state(), ENV).abs_pressure for i in range(3)]
        b = [same_b.sensor(i*4000, state(), ENV).abs_pressure for i in range(3)]
        self.assertEqual(a, b)
        self.assertNotEqual(a, distinct)
        self.assertGreater(len(set(a)), 1)
        self.assertEqual(ENV.to_dict(), before)
        self.assertEqual(self.synth.sensor(0, state(), ENV).abs_pressure, ENV.pressure_Pa/100)

    def test_baro_altitude_uses_the_same_noisy_pressure(self):
        synth = HilSynthesizer(NAV, (.2, 0, .4), baro_noise_stddev_pa=1, noise_seed=17041)
        sensor = synth.sensor(0, state(), ENV)
        measured_pa = sensor.abs_pressure*100
        expected_altitude = 44330.76923076923*(1-(measured_pa/101325.0)**0.1902632365084836)
        self.assertTrue(math.isfinite(measured_pa) and measured_pa > 0)
        self.assertNotEqual(measured_pa, ENV.pressure_Pa)
        self.assertAlmostEqual(sensor.pressure_alt, expected_altitude, places=10)

    def test_mag_noise_seed_reproducible_independent_and_measurement_only(self):
        body = state()
        before = ENV.to_dict()
        magnetic_truth = (.2, 0, .4)
        options = dict(noise_seed=17041, mag_noise_stddev_gauss=.0001)
        a = HilSynthesizer(NAV, magnetic_truth, baro_noise_stddev_pa=1, **options)
        b = HilSynthesizer(NAV, magnetic_truth, baro_noise_stddev_pa=0, **options)
        other = HilSynthesizer(NAV, magnetic_truth, noise_seed=17042, mag_noise_stddev_gauss=.0001)
        def measurements(synth):
            result = []
            for i in range(3):
                message = synth.sensor(i*4000, body, ENV)
                result.append((message.xmag, message.ymag, message.zmag))
            return result
        actual = measurements(a)
        self.assertEqual(actual, measurements(b))
        self.assertNotEqual(actual, measurements(other))
        self.assertNotEqual(actual[0], magnetic_truth)
        self.assertEqual(a.magnetic_ned_gauss, magnetic_truth)
        self.assertEqual(ENV.to_dict(), before)
        self.assertEqual(body, state())
        clean = self.synth.sensor(0, body, ENV)
        self.assertEqual((clean.xmag, clean.ymag, clean.zmag), magnetic_truth)

    def test_rotated_gravity_and_magnetic_axes(self):
        q = (math.sqrt(.5), 0, math.sqrt(.5), 0)  # pitch +90deg
        sensor = self.synth.sensor(0, state(q=q), ENV)
        self.assertAlmostEqual(sensor.xacc, 9.80665)
        self.assertAlmostEqual(sensor.zacc, 0, places=12)
        self.assertAlmostEqual(sensor.xmag, -.4)
        self.assertAlmostEqual(sensor.zmag, .2)

    def test_imu_lever_arm_alpha_and_centripetal(self):
        synth = HilSynthesizer(NAV, (.2, 0, .4), SensorExtrinsics((1, 0, 0), (0, 0, 0)))
        sensor = synth.sensor(0, state(omega=(0, 0, 2), alpha=(0, 0, 3)), ENV)
        self.assertEqual((sensor.xacc, sensor.yacc), (-4, 3))
        self.assertEqual(sensor.zgyro, 2)

    def test_gps_horizontal_ground_speed_and_lever_arm(self):
        synth = HilSynthesizer(NAV, (.2, 0, .4), SensorExtrinsics((0, 0, 0), (1, 0, 0)))
        gps = synth.gps(20000, state(velocity=(3, 4, 12), omega=(0, 0, 2)))
        self.assertEqual((gps.vn, gps.ve, gps.vd), (300, 600, 1200))
        self.assertEqual(gps.vel, round(math.hypot(3, 6)*100))
        self.assertGreater(gps.lat, 320000000)
        self.assertEqual(gps.alt, 20000)
        self.assertEqual(self.synth.gps(0, state()).cog, 65535)

    def test_model_flu_extrinsics(self):
        extrinsics = SensorExtrinsics.from_model_flu((1, 2, 3), (2, 4, 6), (0, 1, 2))
        self.assertEqual(extrinsics.imu_offset_body_m, (1, -2, -3))
        self.assertEqual(extrinsics.gps_offset_body_m, (-1, 1, 1))

    def test_truth_millig_units_and_air_velocity(self):
        truth = self.synth.truth(4000, state(velocity=(3, 4, 0), acceleration=(0, 0, 9.80665)), ENV)
        self.assertEqual(truth.zacc, 1000)
        self.assertEqual(truth.true_airspeed, 500)
        self.assertEqual(truth.vx, 300)
        self.assertEqual(truth.attitude_quaternion, (1, 0, 0, 0))

    def test_mavlink2_sensor_gps_truth_roundtrip(self):
        encoder = self.m.MAVLink(None, srcSystem=255, srcComponent=51)
        decoder = self.m.MAVLink(None)
        for message in (self.synth.sensor(1000, state(), ENV), self.synth.gps(1000, state()),
                        self.synth.truth(1000, state(), ENV)):
            packed = message.pack(encoder)
            self.assertEqual(packed[0], 0xFD)
            received = decoder.parse_buffer(packed)[0]
            self.assertEqual(received.get_type(), message.get_type())
            self.assertEqual(received.time_usec, 1000)
            self.assertEqual(received.get_srcSystem(), 255)
        with self.assertRaises(HilError):
            self.synth.gps(1, state(velocity=(400, 0, 0)))
        with self.assertRaises(ValueError):
            self.synth.sensor(-1, state(), ENV)

    def test_actuator_mapping_arming_and_validation(self):
        msg = self.m.MAVLink_hil_actuator_controls_message(1000, [.1, .2, .3, .4]+[0]*12, 128, 1)
        self.assertEqual(normalized_controls(msg), (.1, .4, .2, .3))
        msg.mode = 0
        msg.controls[0] = float('nan')
        self.assertEqual(normalized_controls(msg), (0,)*4)
        msg.mode = 128
        for bad in (float('nan'), -1, 1000):
            msg.controls[0] = bad
            with self.assertRaises(HilError):
                normalized_controls(msg)

    def test_flat_output_adapter(self):
        data = {f'state.{key}': 0 for key in ('x_n_m', 'y_n_m', 'z_n_m', 'u_b_mps', 'v_b_mps',
            'w_b_mps', 'p_b_rps', 'q_b_rps', 'r_b_rps', 'p_b_dot', 'q_b_dot', 'r_b_dot')}
        data.update({f'state.q[{i}]': int(i == 1) for i in range(1, 5)})
        data.update({f'state.Accb_mps2[{i}]': i for i in range(1, 4)})
        self.assertEqual(RigidBodyState.from_output(data).acceleration_body_mps2, (1, 2, 3))


class HilUdpTest(unittest.TestCase):
    def setUp(self):
        self.m = mavlink_dialect()
        self.px4 = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.px4.bind(('127.0.0.1', 0))
        self.px4.settimeout(.5)
        self.link = HilUdp(('127.0.0.1', 0), self.px4.getsockname(), 1, actuator_timeout_s=.1)
        self.encoder = self.m.MAVLink(None, srcSystem=1, srcComponent=1)

    def tearDown(self):
        self.link.close()
        self.px4.close()

    def send_controls(self, stamp=1000, mode=128, system=None):
        encoder = self.encoder if system is None else self.m.MAVLink(None, srcSystem=system)
        msg = self.m.MAVLink_hil_actuator_controls_message(stamp, [.1, .2, .3, .4]+[0]*12, mode, 1)
        self.px4.sendto(msg.pack(encoder), self.link.local_address)

    def test_active_first_peer_packet_and_sensor(self):
        self.link.handshake()
        first, source = self.px4.recvfrom(4096)
        self.assertEqual(source, self.link.local_address)
        self.assertEqual(self.m.MAVLink(None).parse_buffer(first)[0].get_type(), 'HEARTBEAT')
        sensor = HilSynthesizer(NAV, (.2, 0, .4)).sensor(0, state(), ENV)
        self.link.send(sensor)
        second, _ = self.px4.recvfrom(4096)
        self.assertEqual(self.m.MAVLink(None).parse_buffer(second)[0].get_type(), 'HIL_SENSOR')

    def test_bootstrap_timeout_pause_and_disarm(self):
        self.assertEqual(self.link.controls(0, allow_bootstrap=True), (0,)*4)
        with self.assertRaises(HilError):
            self.link.controls(0)
        self.send_controls()
        self.link.receive(.01)
        self.assertAlmostEqual(self.link.controls(.01)[1], .4, places=6)
        # 同一仿真时刻重复检查不会因墙钟暂停而过期。
        self.assertEqual(self.link.controls(.01), self.link.controls(.01))
        with self.assertRaises(HilError):
            self.link.controls(.111)
        self.send_controls(2000, mode=0)
        self.link.receive(.12)
        self.assertEqual(self.link.controls(.12), (0,)*4)
        self.send_controls(1000)
        with self.assertRaises(HilError):
            self.link.receive(.13)

    def test_foreign_peer_and_wrong_aircraft_are_ignored(self):
        other = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            message = self.m.MAVLink_hil_actuator_controls_message(1, [0]*16, 128, 1)
            other.sendto(message.pack(self.encoder), self.link.local_address)
        finally:
            other.close()
        self.send_controls(system=2)
        self.assertEqual(self.link.receive(0), [])
        self.assertEqual(self.link.ignored_datagrams, 2)
        self.assertIsNone(self.link.last_controls)


if __name__ == '__main__':
    unittest.main()
