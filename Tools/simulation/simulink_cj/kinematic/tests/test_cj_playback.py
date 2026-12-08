"""验证坐标、惯性加速度、重心杠杆项及时间保留，不重复电机标定。"""
import csv
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np


MODULE = Path(__file__).resolve().parents[1] / 'cj_playback.py'
SPEC = importlib.util.spec_from_file_location('cj_playback', MODULE)
playback = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(playback)


def row(time=0., yaw=0., **changes):
    # CJ yaw 绕 NED +Z；C 是 navigation→body，数组按 C 头文件列优先。
    cosine, sine = np.cos(yaw), np.sin(yaw)
    c = np.array([[cosine, sine, 0.], [-sine, cosine, 0.], [0., 0., 1.]])
    result = {'time': time}
    for name in ('x_n_m', 'y_n_m', 'z_n_m', 'u_b_mps', 'v_b_mps', 'w_b_mps',
                 'p_b_rps', 'q_b_rps', 'r_b_rps', 'p_b_dot', 'q_b_dot', 'r_b_dot'):
        result[f'state.{name}'] = 0.
    for i, value in enumerate(c.flatten(order='F'), 1):
        result[f'state.DCM_n2b[{i}]'] = value
    for i in range(1, 4):
        result[f'state.Accb_mps2[{i}]'] = 0.
    result.update(changes)
    return result


class TransformTests(unittest.TestCase):
    def test_identity_ned_orientation_is_north_in_enu(self):
        source = row(17.125, **{
            'state.x_n_m': 1, 'state.y_n_m': 2, 'state.z_n_m': -3,
            'state.u_b_mps': 4, 'state.v_b_mps': 5, 'state.w_b_mps': 6,
            'state.Accb_mps2[1]': 1, 'state.Accb_mps2[2]': -2, 'state.Accb_mps2[3]': 3,
            'state.p_b_rps': .2, 'state.q_b_rps': -.1, 'state.r_b_rps': .3,
            'state.p_b_dot': .4, 'state.q_b_dot': .5, 'state.r_b_dot': .6,
        })
        actual = playback.transform_row(source, [0, 0, 0], [0, 0, 0])
        self.assertEqual(actual[0], 17.125)
        np.testing.assert_allclose(actual[1:4], [2, 1, 3])
        np.testing.assert_allclose(actual[4:8], [np.sqrt(.5), 0, 0, np.sqrt(.5)], atol=1e-15)
        np.testing.assert_allclose(actual[8:11], [5, 4, -6])
        np.testing.assert_allclose(actual[11:14], [-.1, .2, -.3])
        np.testing.assert_allclose(actual[14:17], [-2, 1, -3])
        np.testing.assert_allclose(actual[17:20], [.5, .4, -.6])

    def test_yaw90_and_column_major_dcm(self):
        source = row(yaw=np.pi / 2, **{'state.u_b_mps': 2})
        actual = playback.transform_row(source, [0, 0, 0], [0, 0, 0])
        np.testing.assert_allclose(actual[4:8], [1, 0, 0, 0], atol=1e-15)
        np.testing.assert_allclose(actual[8:11], [2, 0, 0], atol=1e-15)

    def test_freefall_inertial_acceleration_keeps_gravity(self):
        source = row(**{'state.Accb_mps2[3]': 9.81})
        actual = playback.transform_row(source, [0, 0, 0], [0, 0, 0])
        np.testing.assert_allclose(actual[14:17], [0, 0, -9.81])

    def test_base_lever_velocity_tangential_and_centripetal_acceleration(self):
        # CJ yaw90 对应模型 FLU 与 ENU 轴重合，角速度／角加速度沿 ENU +Z。
        source = row(yaw=np.pi / 2, **{'state.r_b_rps': -2, 'state.r_b_dot': -3})
        actual = playback.transform_row(source, [1, 0, 0], [0, 0, 0])
        np.testing.assert_allclose(actual[1:4], [-1, 0, 0], atol=1e-15)
        np.testing.assert_allclose(actual[8:11], [0, -2, 0], atol=1e-15)
        np.testing.assert_allclose(actual[14:17], [4, -3, 0], atol=1e-15)

    def test_anchor_only_translates_position(self):
        source = row(3.125, yaw=.4, **{'state.p_b_rps': .2, 'state.Accb_mps2[2]': 5})
        first = playback.transform_row(source, [.1, -.2, .3], [0, 0, 0])
        shifted = playback.transform_row(source, [.1, -.2, .3], [7, 8, 9])
        self.assertEqual(first[0], shifted[0])
        np.testing.assert_array_equal(shifted[4:], first[4:])
        np.testing.assert_allclose(shifted[1:4] - first[1:4], [7, 8, 9])
        self.assertEqual(source['time'], 3.125)

    def test_preserves_grid_and_quaternion_hemisphere(self):
        # ENU yaw 穿过 180 度，独立矩阵转换的规范符号会翻转；轨迹必须连续。
        yaws = -np.pi / 2 + np.array([-.01, 0, .01])
        source = [row(7.25 + i * .001, yaw=yaw) for i, yaw in enumerate(yaws)]
        raw = np.array([playback.transform_row(x, [0, 0, 0])[4:8] for x in source])
        self.assertTrue(np.any(np.sum(raw[1:] * raw[:-1], axis=1) < 0))
        actual = playback.convert_rows(source, [0, 0, 0], [0, 0, 0])
        np.testing.assert_array_equal(actual[:, 0], [x['time'] for x in source])
        self.assertTrue(np.all(np.sum(actual[1:, 4:8] * actual[:-1, 4:8], axis=1) >= 0))

    def test_rejects_duplicate_or_nonuniform_time_without_resampling(self):
        for times in ((0, 0), (0, .001, .003)):
            with self.subTest(times=times), self.assertRaises(ValueError):
                playback.convert_rows([row(t) for t in times], [0, 0, 0])

    def test_rejects_invalid_dcm_and_nonfinite_vector(self):
        for source in (row(**{'state.DCM_n2b[1]': 0}),
                       row(**{'state.Accb_mps2[3]': float('nan')})):
            with self.assertRaises(ValueError):
                playback.transform_row(source, [0, 0, 0])

    def test_default_d75_cg_is_fixed_nominal_reference(self):
        cg, provenance = playback.load_cg_model()
        np.testing.assert_array_equal(cg, [-.00017626139553215636,
                                         -3.4260534197300605e-9, .044398504844945418])
        self.assertEqual(provenance['reference_pose'], 'zero_joint_positions')
        self.assertEqual(len(provenance['manifest']['sha256']), 64)


class OutputTests(unittest.TestCase):
    def test_writes_20_columns_manifest_and_refuses_overwrite(self):
        values = playback.convert_rows([row(4), row(4.001)], [0, 0, 0])
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            output = root / 'new/trajectory.csv'
            with patch.object(playback, 'LOCAL_ROOT', root):
                manifest = playback.write_trajectory(output, values, {'source': 'test'})
                with output.open() as source:
                    rows = list(csv.reader(source))
                self.assertEqual(rows[0], list(playback.TRAJECTORY_COLUMNS))
                self.assertEqual(len(rows[0]), 20)
                self.assertEqual(float(rows[1][0]), 4.)
                info = json.loads(manifest.read_text())
                self.assertEqual(info['samples'], 2)
                self.assertEqual(info['first_time_s'], 4.)
                self.assertEqual(len(info['trajectory']['sha256']), 64)
                before = output.read_bytes()
                with self.assertRaises(FileExistsError):
                    playback.write_trajectory(output, values, {})
                self.assertEqual(output.read_bytes(), before)

    def test_refuses_paths_outside_local_output_directory(self):
        values = playback.convert_rows([row(0), row(.001)], [0, 0, 0])
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            with patch.object(playback, 'LOCAL_ROOT', root / '_local'):
                with self.assertRaises(ValueError):
                    playback.write_trajectory(root / 'old_baseline.csv', values, {})
            self.assertFalse((root / 'old_baseline.csv').exists())

    def test_cli_checks_workspace_before_loading_sources(self):
        with patch.object(playback, 'assert_workspace', side_effect=RuntimeError('分支错误')):
            with patch.object(playback, 'read_reference') as read:
                self.assertEqual(playback.main(['--reference', 'missing.csv']), 1)
                read.assert_not_called()


if __name__ == '__main__':
    unittest.main()
