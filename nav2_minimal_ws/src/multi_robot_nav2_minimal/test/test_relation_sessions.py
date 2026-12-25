"""An existing connected group can be extended by one accepted pair edge."""
from pathlib import Path
import sys

import numpy as np
from PIL import Image
import pytest
import yaml

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from mr_nav.relations import load_config, RelationGraph, se2
from mr_nav.session import navigation_contract, compatible_contract, bridge_ready, validate_input_metadata


def fixture(root, robots):
    for robot in robots:
        Image.new('L',(60,60),254).save(root/(robot+'.pgm'))
        (root/(robot+'.yaml')).write_text(yaml.safe_dump(dict(image=robot+'.pgm',resolution=.05,
            origin=[-1.,-1.,0.],mode='trinary',negate=0,free_thresh=.196,occupied_thresh=.65)))
    path=root/'config.yaml'
    path.write_text(yaml.safe_dump(dict(project_root='.',registry='relations.json',
        robots={r:dict(map_yaml=r+'.yaml') for r in robots})))
    cfg,specs=load_config(path)
    return path,cfg,specs


def contract(path,robot):
    return navigation_contract(path,robot,path.parent/(robot+'.yaml'),f'/{robot}/shared_obstacles')


def test_initial_group_then_robot4_links_to_only_robot2(tmp_path):
    path,cfg,specs=fixture(tmp_path,['robot1','robot2','robot3'])
    graph=RelationGraph.load(cfg['registry_path'],specs)
    graph.add('robot2','robot1',se2(.5,.2,.3),{})
    graph.add('robot3','robot2',se2(-.2,.4,-.1),{})
    graph.save(cfg['registry_path'])
    old=contract(path,'robot3')
    path,cfg,specs=fixture(tmp_path,['robot1','robot2','robot3','robot4'])
    # Existing navigation still has a valid route while robot4 awaits its pair.
    compatible_contract(old,contract(path,'robot3'))
    with pytest.raises(ValueError,match='No accepted relation path'):
        contract(path,'robot4')
    graph=RelationGraph.load(cfg['registry_path'],specs)
    graph.add('robot4','robot2',se2(.1,-.2,.4),{})
    graph.save(cfg['registry_path'])
    compatible_contract(old,contract(path,'robot3'))
    c=contract(path,'robot4')
    assert c['path']==['robot4','robot2','robot1']
    np.testing.assert_allclose(c['matrix'],graph.lookup('robot2','robot1')[0]@graph.lookup('robot4','robot2')[0])
    assert len(graph.edges)==3


def test_n_robots_need_a_connected_path_not_all_pairs(tmp_path):
    robots=[f'robot{i}' for i in range(1,9)]
    path,cfg,specs=fixture(tmp_path,robots)
    graph=RelationGraph.load(cfg['registry_path'],specs)
    for source,target in zip(robots[1:],robots[:-1]):
        graph.add(source,target,se2(.1,.2,.02),{})
    graph.save(cfg['registry_path'])
    assert contract(path,'robot8')['path']==list(reversed(robots))
    assert len(graph.edges)==7


def test_refit_map_change_or_wrong_shared_topic_cannot_silently_change_navigation(tmp_path):
    path,cfg,specs=fixture(tmp_path,['robot1','robot2'])
    graph=RelationGraph.load(cfg['registry_path'],specs)
    graph.add('robot2','robot1',se2(.2,.1,.1),{});graph.save(cfg['registry_path'])
    old=contract(path,'robot2')
    graph.add('robot2','robot1',se2(.21,.1,.1),{});graph.save(cfg['registry_path'])
    with pytest.raises(ValueError,match='transform changed'):
        compatible_contract(old,contract(path,'robot2'))
    with pytest.raises(ValueError,match='shared_topic'):
        navigation_contract(path,'robot2',specs['robot2'].yaml_path,'/shared_obstacles')
    (tmp_path/'robot2.yaml').write_text((tmp_path/'robot2.yaml').read_text()+'# changed\n')
    with pytest.raises(ValueError,match='fingerprint'):
        contract(path,'robot2')


def test_bridge_readiness_accepts_a_larger_connected_group():
    status="READY reference=robot1; connected=['robot1', 'robot2', 'robot3', 'robot4']; waiting=[]"
    assert bridge_ready(status,['robot1','robot4'],'robot1')
    assert not bridge_ready(status,['robot5'],'robot1')
    assert not bridge_ready(status,['robot1'],'robot2')


def test_empty_snapshot_valid_but_wrong_frame_and_live_map_rotation_rejected():
    from geometry_msgs.msg import PoseArray,PoseWithCovarianceStamped
    from nav_msgs.msg import OccupancyGrid
    grid=OccupancyGrid();grid.header.frame_id='map'
    grid.info.width=grid.info.height=60;grid.info.resolution=.05;grid.info.origin.orientation.w=1.
    pose=PoseWithCovarianceStamped();pose.header.frame_id='map';pose.pose.pose.orientation.w=1.
    snapshot=PoseArray();snapshot.header.frame_id='map'
    expected=dict(width=60,height=60,resolution=.05,origin=[0.,0.,0.])
    validate_input_metadata(grid,pose,snapshot,expected,'map')
    with pytest.raises(ValueError,match='amcl_pose$'):
        validate_input_metadata(grid,None,snapshot,expected,'map')
    with pytest.raises(ValueError,match='shared_obstacles$'):
        validate_input_metadata(grid,pose,None,expected,'map')
    snapshot.header.frame_id='other_map'
    with pytest.raises(ValueError,match='frame'):
        validate_input_metadata(grid,pose,snapshot,expected,'map')
    snapshot.header.frame_id='map';grid.info.origin.orientation.z=.1
    with pytest.raises(ValueError,match='orientation'):
        validate_input_metadata(grid,pose,snapshot,expected,'map')
