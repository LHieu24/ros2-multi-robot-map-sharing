"""Regression checks for launch wiring and read-only multi-map preflight."""
import importlib.util
from pathlib import Path
import tempfile
import unittest
import yaml
from PIL import Image
from launch import LaunchContext
from launch.actions import RegisterEventHandler, ExecuteProcess
from rclpy.parameter import parameter_dict_from_yaml_file
from nav2_common.launch import RewrittenYaml
from check_system_ready import inspect_maps
from map_relations import load_config,RelationGraph,se2

ROOT=Path(__file__).resolve().parents[1]


def module(name,path):
    spec=importlib.util.spec_from_file_location(name,path)
    out=importlib.util.module_from_spec(spec);spec.loader.exec_module(out)
    return out


class RuntimeTests(unittest.TestCase):
    def test_existing_slam_namespace_topics_and_parameters(self):
        launch=module('slam_review',ROOT/'launch/filtered_slam.launch.py')
        for ns in ('robot1','robot2','robot3'):
            context=LaunchContext()
            context.launch_configurations.update(namespace=ns,sync='true',use_sim_time='false',
                autostart='true',use_lifecycle_manager='false',params=str(ROOT/'config/custom_slam.yaml'))
            group=launch.launch_setup(context)[0]
            self.assertIsNotNone(group)
            # Verify the same namespaced YAML selector consumed by SLAM.
            path=RewrittenYaml(source_file=str(ROOT/'config/custom_slam.yaml'),root_key='/'+ns,
                param_rewrites={'scan_topic':'/'+ns+'/scan_filtered'},convert_types=True).perform(context)
            try:
                p=parameter_dict_from_yaml_file(path,target_nodes=['/'+ns+'/slam_toolbox'])
                self.assertEqual(p['scan_topic'].value.string_value,'/'+ns+'/scan_filtered')
            finally:Path(path).unlink()

    def test_shared_launch_registers_shutdown_for_both_processes(self):
        launch=module('shared_review',ROOT/'launch/se2_shared_obstacles.launch.py')
        context=LaunchContext();context.launch_configurations.update(
            config=str(ROOT/'config/map_relations.yaml'),reference_robot='robot1',use_sim_time='false')
        actions=launch.setup(context)
        self.assertEqual(sum(isinstance(a,RegisterEventHandler) for a in actions),2)
        self.assertEqual(sum(isinstance(a,ExecuteProcess) for a in actions),2)

    def test_preflight_requires_links_but_not_live_intermediate_robot(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            for r in ('robot1','robot2','robot3'):
                Image.new('L',(40,40),254).save(root/(r+'.pgm'))
                (root/(r+'.yaml')).write_text(yaml.safe_dump(dict(image=r+'.pgm',mode='trinary',
                    resolution=.05,origin=[0,0,0],negate=0,occupied_thresh=.65,free_thresh=.196)))
            cfg=yaml.safe_load((ROOT/'config/map_relations.yaml').read_text())
            cfg.update(project_root='.',registry='relations.json',
                robots={r:dict(map_yaml=r+'.yaml') for r in ('robot1','robot2','robot3')})
            config=root/'config.yaml';config.write_text(yaml.safe_dump(cfg))
            report=inspect_maps(config,require_relations=False)
            self.assertEqual(set(report['missing_relations']),{'robot2','robot3'})
            with self.assertRaisesRegex(ValueError,'No accepted relation'):inspect_maps(config,require_relations=True)
            parsed,specs=load_config(config)
            graph=RelationGraph({r:s.fingerprint() for r,s in specs.items()})
            graph.add('robot1','robot2',se2(.2,0,.1),{})
            graph.add('robot2','robot3',se2(.3,0,-.1),{})
            graph.save(parsed['registry_path'])
            report=inspect_maps(config,require_relations=True)
            self.assertEqual(report['paths_to_reference']['robot3'],['robot3','robot2','robot1'])
            # Removing/changing the intermediate map file must not reuse calibration.
            (root/'robot2.yaml').write_text((root/'robot2.yaml').read_text()+'\n# changed\n')
            with self.assertRaisesRegex(ValueError,'fingerprint'):inspect_maps(config,require_relations=True)


if __name__=='__main__':unittest.main()
