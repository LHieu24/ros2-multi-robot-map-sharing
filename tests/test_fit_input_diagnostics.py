"""Retain real fit inputs and distinguish training versus holdout rejection."""
from collections import deque
from concurrent.futures import Future
import json
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
from map_relations import se2
from map_relation_initializer import EncounterInitializer, save_fit_input, solve_encounter


class FitInputDiagnosticsTests(unittest.TestCase):
    def inputs(self):
        rng = np.random.default_rng(11)
        self.pairs = [(rng.uniform(-2, 2, (60+i, 2)), rng.uniform(-2, 2, (70+i, 2)),
                       100_000_000_000+i*130_000_000, 100_000_000_001+i*130_000_000)
                      for i in range(13)]
        self.anchors = {'r1': {'map_base': se2(1, 2, .3)},
                        'r2': {'map_base': se2(-2, 4, -.2)}}
        self.settings = dict(max_separation_m=4., angular_starts=36, min_overlap=.6,
                             inlier_distance_m=.15, max_inlier_rmse_m=.09, ambiguity_ratio=.08,
                             min_pairs=12, min_duration_sec=1.5, collection_timeout_sec=40.)

    def test_pickle_free_archive_preserves_whole_pairs_anchors_and_split(self):
        self.inputs()
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'diagnostics'/'inputs.npz'
            save_fit_input(path, self.pairs, self.anchors, 'r1', 'r2', self.settings, {'r1': {'yaml': 'hash'}})
            with np.load(path, allow_pickle=False) as archive:
                metadata = json.loads(str(archive['metadata_json']))
                self.assertEqual(metadata['source'], 'r1')
                self.assertEqual(metadata['settings'], self.settings)
                self.assertEqual(metadata['map_fingerprints'], {'r1': {'yaml': 'hash'}})
                np.testing.assert_array_equal(archive['holdout_mask'], np.arange(13) % 3 == 0)
                for key, side, robot in (('source', 0, 'r1'), ('target', 1, 'r2')):
                    points, offsets = archive[key+'_points'], archive[key+'_offsets']
                    for index, pair in enumerate(self.pairs):
                        np.testing.assert_array_equal(points[offsets[index]:offsets[index+1]], pair[side])
                    np.testing.assert_array_equal(archive[key+'_map_base'], self.anchors[robot]['map_base'])
                np.testing.assert_array_equal(archive['scan_stamps_ns'], [[p[2], p[3]] for p in self.pairs])
            # A UUID collision must not replace a previously recorded input.
            original = path.read_bytes()
            with self.assertRaises(FileExistsError):
                save_fit_input(path, self.pairs, self.anchors, 'r1', 'r2', self.settings, {})
            self.assertEqual(path.read_bytes(), original)

    def test_training_error_identifies_stage_and_preserves_reason(self):
        self.inputs()
        with patch('map_relation_initializer.register_scans', side_effect=ValueError('bad fit')):
            with self.assertRaisesRegex(ValueError, 'Training registration: bad fit'):
                solve_encounter(self.pairs, self.anchors, 'r1', 'r2', self.settings)

    def test_holdout_error_identifies_pair_and_never_returns_map_relation(self):
        self.inputs()
        with patch('map_relation_initializer.register_scans', return_value=(se2(), {})), \
             patch('map_relation_initializer.validate_alignment', side_effect=[{}, ValueError('bad holdout')]):
            with self.assertRaisesRegex(ValueError, 'Holdout validation pair 2/5: bad holdout'):
                solve_encounter(self.pairs, self.anchors, 'r1', 'r2', self.settings)

    def node(self, tmp):
        self.inputs()
        node = object.__new__(EncounterInitializer)
        node.settings = self.settings; node.robots = ('r1', 'r2'); node.source = 'r1'; node.target = 'r2'
        node.cfg = {'registry_path': Path(tmp)/'relations.json'}; node.versions = {}
        node.anchors = self.anchors; node.pairs = self.pairs
        node.state = 'COLLECTING'; node.started = time.monotonic(); node.future = None
        node.raw = {r: deque() for r in node.robots}; node.ready = {r: deque() for r in node.robots}
        node.fit_input_path = ''; node.worker = Mock(); node.worker.submit.return_value = Future()
        node.publish_status = Mock(); node.get_logger = Mock(return_value=Mock()); node.commit = Mock()
        return node

    def test_input_archive_survives_optimizer_rejection_without_registry_write(self):
        with tempfile.TemporaryDirectory() as tmp:
            node = self.node(tmp); node.tick()
            self.assertEqual(node.state, 'FITTING')
            archive = Path(node.fit_input_path); self.assertTrue(archive.exists())
            node.future.set_exception(ValueError('Training registration: bad fit'))
            node.tick()
            self.assertEqual(node.state, 'REJECTED')
            self.assertTrue(archive.exists()); node.commit.assert_not_called()
            self.assertFalse(node.cfg['registry_path'].exists())

    def test_capture_io_failure_does_not_bypass_registration(self):
        with tempfile.TemporaryDirectory() as tmp:
            node = self.node(tmp)
            with patch('map_relation_initializer.save_fit_input', side_effect=OSError('disk full')):
                node.tick()
            self.assertEqual(node.state, 'FITTING'); self.assertEqual(node.fit_input_path, '')
            node.worker.submit.assert_called_once(); node.commit.assert_not_called()
            node.future.set_exception(ValueError('Training registration: bad fit')); node.tick()
            self.assertEqual(node.state, 'REJECTED'); node.commit.assert_not_called()


if __name__ == '__main__':
    unittest.main()
