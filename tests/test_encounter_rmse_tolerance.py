"""A trial RMSE changes one quality gate, not geometry or holdout coverage."""
import unittest
from unittest.mock import patch

import numpy as np
from map_relations import se2, validate_alignment
from map_relation_initializer import solve_encounter


class EncounterToleranceTests(unittest.TestCase):
    def cloud(self):
        x, y = np.meshgrid(np.linspace(-1, 1, 9), np.linspace(-1, 1, 9))
        return np.c_[x.ravel(), y.ravel()]

    def test_95mm_residual_passes_100mm_gate_but_fails_90mm_gate(self):
        source = self.cloud(); target = source + [.095, 0.]
        with self.assertRaisesRegex(ValueError, 'fit quality'):
            validate_alignment(source, target, se2(), max_inlier_rmse=.09)
        report = validate_alignment(source, target, se2(), max_inlier_rmse=.10)
        self.assertAlmostEqual(report['inlier_rmse_m'], .095)
        self.assertEqual(report['source_overlap'], 1.)

    def test_residual_above_trial_gate_is_still_rejected(self):
        source = self.cloud()
        with self.assertRaisesRegex(ValueError, 'fit quality'):
            validate_alignment(source, source + [.105, 0.], se2(), max_inlier_rmse=.10)

    def test_trial_rmse_does_not_waive_bidirectional_overlap(self):
        source = self.cloud(); target = np.r_[source, source + [10., 10.]]
        with self.assertRaisesRegex(ValueError, 'fit quality'):
            validate_alignment(source, target, se2(), max_inlier_rmse=.10)

    def test_same_override_is_used_for_training_and_each_holdout(self):
        source = self.cloud(); pairs = [(source, source, i, i) for i in range(12)]
        settings = dict(max_separation_m=4., angular_starts=36, min_overlap=.6,
                        inlier_distance_m=.15, max_inlier_rmse_m=.10, ambiguity_ratio=.08)
        anchors = {r: {'map_base': se2()} for r in ('r1', 'r2')}
        with patch('map_relation_initializer.register_scans', return_value=(se2(), {})) as fit, \
             patch('map_relation_initializer.validate_alignment', return_value={}) as holdout:
            matrix, _, report, _, _ = solve_encounter(pairs, anchors, 'r1', 'r2', settings)
        self.assertEqual(fit.call_args.args[6], .10)
        self.assertEqual(holdout.call_count, 4)
        for call in holdout.call_args_list:
            self.assertEqual(call.args[5], .10)
        np.testing.assert_array_equal(matrix, se2())
        self.assertEqual(report['validation_pairs'], 4)


if __name__ == '__main__':
    unittest.main()
