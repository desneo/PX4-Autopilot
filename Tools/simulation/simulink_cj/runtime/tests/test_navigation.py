"""出生状态应能无损恢复实际Gazebo基座，而不是重新放到平地。"""
import math
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from environment import EnvironmentFrame, rotate
from model import OUTPUT_KEYS
from navigation import (S_NED_TO_ENU, cg_position_enu, cg_position_enu_from_values,
                        initial_navigation, trajectory, trajectory_from_values)


class InitialNavigationTest(unittest.TestCase):
    def test_arbitrary_spawn_with_rotating_cg_lever(self):
        q = np.array((.8, -.2, .3, .4))
        q /= np.linalg.norm(q)
        snapshot = EnvironmentFrame(1, 0, 4_000_000, 0, (14., -6., 3.2), tuple(q),
                                    (.4, -.2, .1), (.2, -.1, .3),
                                    dict(latitude_deg=32.2, longitude_deg=119.1, elevation_m=4.02))
        cg = (.02, -.03, .044)
        nav = initial_navigation(snapshot, cg)
        c_nb = np.column_stack([rotate(nav.quaternion_wxyz, axis) for axis in np.eye(3)])
        row = dict(zip(('state.x_n_m', 'state.y_n_m', 'state.z_n_m'), nav.position_ned_m))
        for names, values in ((('u_b_mps', 'v_b_mps', 'w_b_mps'), nav.velocity_body_mps),
                              (('p_b_rps', 'q_b_rps', 'r_b_rps'), nav.angular_velocity_body_rps),
                              (('p_b_dot', 'q_b_dot', 'r_b_dot'), (0., 0., 0.))):
            row.update({f'state.{key}': value for key, value in zip(names, values)})
        row.update({f'state.DCM_n2b[{i}]': value for i, value in enumerate(c_nb.T.flatten(order='F'), 1)})
        # 给质心恰当向心加速度，使基座加速度为零。
        r = np.asarray(rotate(q, cg))
        omega = np.asarray(snapshot.base_angular_velocity_enu)
        a_cg = np.cross(omega, np.cross(omega, r))
        a_body = c_nb.T @ S_NED_TO_ENU.T @ a_cg
        row.update({f'state.Accb_mps2[{i}]': value for i, value in enumerate(a_body, 1)})
        restored = trajectory(row, 0, cg)
        np.testing.assert_allclose(restored[1:4], snapshot.base_position_enu, atol=1e-12)
        self.assertAlmostEqual(abs(np.dot(restored[4:8], q)), 1.)
        np.testing.assert_allclose(restored[8:11], snapshot.base_linear_velocity_enu, atol=1e-12)
        np.testing.assert_allclose(restored[11:14], snapshot.base_angular_velocity_enu, atol=1e-12)
        np.testing.assert_allclose(restored[14:17], 0., atol=1e-12)

    def test_world_east_heading_is_cj_ninety_degrees(self):
        snapshot = EnvironmentFrame(1, 0, 4_000_000, 0, (0, 0, 1), (1, 0, 0, 0),
                                    (0, 0, 0), (0, 0, 0),
                                    dict(latitude_deg=32, longitude_deg=119, elevation_m=4))
        nav = initial_navigation(snapshot, (0, 0, 0))
        self.assertAlmostEqual(nav.quaternion_wxyz[0], math.sqrt(.5))
        self.assertAlmostEqual(nav.quaternion_wxyz[3], math.sqrt(.5))

    def test_fast_scalar_trajectory_matches_reference_across_octants(self):
        cg = (.02, -.03, .044)
        for q_raw in ((.8, -.2, .3, .4), (.1, .9, -.2, .1), (.1, -.2, .95, .1), (.05, .1, -.2, .97)):
            q = np.array(q_raw, dtype=float)
            q /= np.linalg.norm(q)
            c_nb = np.column_stack([rotate(tuple(q), axis) for axis in np.eye(3)])
            row = {k: 0. for k in OUTPUT_KEYS}
            row.update({'state.x_n_m': 12.3, 'state.y_n_m': -45.6, 'state.z_n_m': -32.1,
                        'state.u_b_mps': 18.5, 'state.v_b_mps': -1.2, 'state.w_b_mps': .4,
                        'state.p_b_rps': .3, 'state.q_b_rps': -.4, 'state.r_b_rps': .2,
                        'state.p_b_dot': 1.1, 'state.q_b_dot': -0.8, 'state.r_b_dot': 0.5,
                        'state.Accb_mps2[1]': 2.1, 'state.Accb_mps2[2]': -.7, 'state.Accb_mps2[3]': -9.5})
            row.update({f'state.DCM_n2b[{i}]': float(v) for i, v in enumerate(c_nb.T.flatten(order='F'), 1)})
            vals = tuple(row[k] for k in OUTPUT_KEYS)
            expected = trajectory(row, 16_000_000, cg)
            actual = trajectory_from_values(vals, 16_000_000, cg)
            np.testing.assert_allclose(actual, expected, rtol=0, atol=1e-14)
            np.testing.assert_allclose(cg_position_enu_from_values(vals), cg_position_enu(row), rtol=0, atol=1e-15)


if __name__ == '__main__':
    unittest.main()
