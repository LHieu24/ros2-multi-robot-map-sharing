"""Stage a third map without mutating the working two-robot configuration."""
import importlib.util
import math
from pathlib import Path
import tempfile
import unittest

import numpy as np
from PIL import Image
import yaml

from map_relations import load_config, RelationGraph, se2, inverse
from prepare_relation_registry import prepare_registry
from check_system_ready import inspect_maps

ROOT = Path(__file__).resolve().parents[1]


def fixture(root, include_third_map=True):
    for robot in ('robot1', 'robot2', 'robot3'):
        if robot == 'robot3' and not include_third_map:
            continue
        Image.new('L', (80, 80), 254).save(root / (robot + '.pgm'))
        (root / (robot + '.yaml')).write_text(yaml.safe_dump(dict(
            image=robot + '.pgm', resolution=.05, origin=[-2., -2., 0], mode='trinary',
            negate=0, occupied_thresh=.65, free_thresh=.196)))
    data = yaml.safe_load((ROOT / 'config/map_relations_3robots.yaml').read_text())
    data.update(project_root='.', registry='relations_3robots.json',
                robots={r: dict(map_yaml=r + '.yaml') for r in ('robot1', 'robot2', 'robot3')})
    config = root / 'config.yaml'; config.write_text(yaml.safe_dump(data))
    cfg, specs = load_config(config)
    old = root / 'relations_2robots.json'
    graph = RelationGraph.load(old, {r: specs[r] for r in ('robot1', 'robot2')})
    graph.add('robot1', 'robot2', se2(.2, -.1, .3), {'existing_accepted': True})
    graph.save(old)
    return config, old, cfg, specs


class Robot3PreparationTests(unittest.TestCase):
    def test_opt_in_config_keeps_current_two_robot_session_separate(self):
        old_cfg, old = load_config(ROOT / 'config/map_relations.yaml')
        cfg, specs = load_config(ROOT / 'config/map_relations_3robots.yaml')
        self.assertEqual(list(old), ['robot1', 'robot2'])
        self.assertEqual(list(specs), ['robot1', 'robot2', 'robot3'])
        self.assertNotEqual(cfg['registry_path'], old_cfg['registry_path'])
        self.assertEqual(specs['robot3'].yaml_path, ROOT / 'maps/map_robot3.yaml')
        self.assertEqual(specs['robot3'].scan_topic, '/robot3/scan_filtered')
        self.assertEqual(specs['robot3'].tf_topic, '/robot3/tf')
        self.assertEqual(specs['robot3'].tf_static_topic, '/robot3/tf_static')
        self.assertEqual(specs['robot3'].pose_topic, '/robot3/amcl_pose')

    def test_missing_third_map_cannot_create_a_fake_registry(self):
        with tempfile.TemporaryDirectory() as tmp:
            config, old, cfg, specs = fixture(Path(tmp), include_third_map=False)
            before = old.read_bytes()
            with self.assertRaises(FileNotFoundError):
                prepare_registry(config, old)
            self.assertEqual(old.read_bytes(), before)
            self.assertFalse(cfg['registry_path'].exists())
            self.assertFalse(cfg['registry_path'].with_suffix('.lock').exists())

    def test_import_then_indirect_link_and_repeat_preserves_all_edges(self):
        with tempfile.TemporaryDirectory() as tmp:
            config, old, cfg, specs = fixture(Path(tmp))
            old_bytes = old.read_bytes()
            result = prepare_registry(config, old)
            self.assertTrue(result['created'])
            self.assertEqual(result['accepted_edges'], 1)
            self.assertEqual(result['missing_relations'], ['robot3'])
            self.assertEqual(old.read_bytes(), old_bytes)
            graph = RelationGraph.load(cfg['registry_path'], specs)
            m21 = graph.lookup('robot1', 'robot2')[0]
            m32 = se2(.1, .15, -math.pi / 2)
            graph.add('robot2', 'robot3', m32, {'synthetic_encounter': True})
            graph.save(cfg['registry_path'])
            before = cfg['registry_path'].read_bytes()
            result = prepare_registry(config, old)
            self.assertFalse(result['created'])
            self.assertEqual(result['accepted_edges'], 2)
            self.assertEqual(result['missing_relations'], [])
            self.assertEqual(result['paths_to_reference']['robot3'], ['robot3', 'robot2', 'robot1'])
            self.assertEqual(cfg['registry_path'].read_bytes(), before)
            self.assertEqual(old.read_bytes(), old_bytes)
            graph = RelationGraph.load(cfg['registry_path'], specs)
            np.testing.assert_allclose(graph.lookup('robot1', 'robot3')[0], m32 @ m21)
            np.testing.assert_allclose(graph.lookup('robot3', 'robot1')[0], inverse(m32 @ m21), atol=1e-12)
            self.assertFalse(inspect_maps(config, require_relations=True)['missing_relations'])

    def test_changed_known_map_rejects_import_without_writing_target(self):
        with tempfile.TemporaryDirectory() as tmp:
            config, old, cfg, specs = fixture(Path(tmp))
            before = old.read_bytes()
            image = Path(tmp) / 'robot1.pgm'
            Image.new('L', (80, 80), 250).save(image)
            with self.assertRaisesRegex(ValueError, 'fingerprint'):
                prepare_registry(config, old)
            self.assertEqual(old.read_bytes(), before)
            self.assertFalse(cfg['registry_path'].exists())

    def test_shared_launch_derives_three_robot_manager_and_own_reference_map(self):
        spec = importlib.util.spec_from_file_location('three_robot_shared', ROOT / 'launch/se2_shared_obstacles.launch.py')
        launch = importlib.util.module_from_spec(spec); spec.loader.exec_module(launch)
        specs, args = launch.session_arguments(ROOT / 'config/map_relations_3robots.yaml', 'robot1')
        self.assertEqual(list(specs), ['robot1', 'robot2', 'robot3'])
        self.assertIn("robot_namespaces:=['robot1', 'robot2', 'robot3']", args)
        self.assertIn('map_yaml:=' + str(ROOT / 'maps/map_robot1.yaml'), args)
        self.assertIn('observation_prefix:=/shared_input', args)
        self.assertIn('free_confirmations:=2', args)


if __name__ == '__main__':
    unittest.main()
