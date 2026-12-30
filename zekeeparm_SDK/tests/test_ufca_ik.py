import unittest
from unittest.mock import patch

import numpy as np
import pinocchio as pin

from zekeeparm_SDK.kinematics import (
    compute_fk,
    get_end_effector_frame_id,
    load_robot_model,
    solve_ik,
    solve_ik_all,
)


class UfcaIKTest(unittest.TestCase):
    def test_reachable_targets_and_angle_wrapping(self):
        model = load_robot_model()
        data = model.createData()
        frame = get_end_effector_frame_id(model)
        lower, upper = model.lowerPositionLimit, model.upperPositionLimit
        rng = np.random.default_rng(46)
        samples = rng.uniform(lower + 1e-4, upper - 1e-4, (64, 6))
        samples[:8, 1:3] = rng.uniform(np.pi + 0.01, 3.65, (8, 2))
        multiple = 0
        for q in samples:
            target = pin.SE3(compute_fk(model, q)[2])
            seed = np.clip(q + 0.02, lower, upper)
            candidates = solve_ik_all(model, data, frame, target, seed)
            self.assertTrue(candidates, q)
            multiple += len(candidates) > 1
            self.assertLess(min(np.max(np.abs(r.q - q)) for r in candidates), 1e-3)
            for result in candidates:
                self.assertTrue(np.all(result.q >= lower))
                self.assertTrue(np.all(result.q <= upper))
                actual = pin.SE3(compute_fk(model, result.q)[2])
                self.assertLess(np.linalg.norm(pin.log6(actual.actInv(target)).vector), 1e-4)
            selected = solve_ik(model, data, frame, target, seed)
            np.testing.assert_allclose(selected.q, candidates[0].q, atol=1e-6)
        self.assertGreater(multiple, 0)

    def test_numerical_fallback(self):
        model = load_robot_model()
        q = np.array([0.1, 0.7, 0.7, -0.6, 0.1, 0.1])
        target = pin.SE3(compute_fk(model, q)[2])
        with patch("zekeeparm_SDK.kinematics.inverse_kinematics.solve_ik_all", return_value=[]):
            result = solve_ik(model, model.createData(), get_end_effector_frame_id(model),
                              target, q + 0.02)
        self.assertTrue(result.success)
        self.assertLess(result.error, 1e-4)

    def test_unreachable_pose_returns_no_analytic_solution(self):
        model = load_robot_model()
        target = pin.SE3(np.eye(3), np.array([10., 0., 0.]))
        candidates = solve_ik_all(model, model.createData(), get_end_effector_frame_id(model),
                                  target, np.zeros(6))
        self.assertEqual(candidates, [])
