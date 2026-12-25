#!/usr/bin/env python3
"""Read-only ROS relation service over JSON String request/response topics.

No arbitrary loops are broadcast into TF. Each query states source/target robot IDs.
Persistent edges are loaded only while their map fingerprints remain valid.
"""
import json
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String
from geometry_msgs.msg import PoseWithCovarianceStamped, Point
from visualization_msgs.msg import Marker, MarkerArray

from map_relations import load_config, RelationGraph, transform_points, se2, pose_values

ROOT=Path(__file__).resolve().parents[1]


def answer_query(graph, request):
    result=dict(request_id=request.get('request_id',''), source=request.get('source'),
                target=request.get('target'), success=False)
    try:
        matrix,path=graph.lookup(request['source'],request['target'])
        result.update(success=True,matrix=matrix.tolist(),path=path,
                      convention='T_target_source',
                      source_map_version=graph.versions[request['source']],
                      target_map_version=graph.versions[request['target']])
        if 'points' in request:
            result['points']=transform_points(matrix,request['points']).tolist()
        if 'pose' in request:
            x,y,yaw=request['pose']
            result['pose']=pose_values(matrix@se2(x,y,yaw))
    except (KeyError,ValueError,TypeError) as exc:
        result.update(success=False,error=str(exc))
    return result


def project_pose(message, matrix, target_frame):
    """Planar pose and covariance only; transform uncertainty is not estimated."""
    import copy
    out=copy.deepcopy(message)
    p,q=message.pose.pose.position,message.pose.pose.orientation
    if (not np.isfinite([p.x,p.y,q.x,q.y,q.z,q.w]).all() or
            abs(np.linalg.norm([q.x,q.y,q.z,q.w])-1.)>.01):
        raise ValueError('Invalid peer pose')
    yaw=np.arctan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    x,y,angle=pose_values(matrix@se2(p.x,p.y,float(yaw)))
    out.header.frame_id=target_frame
    out.pose.pose.position.x=x;out.pose.pose.position.y=y
    out.pose.pose.orientation.x=out.pose.pose.orientation.y=0.
    out.pose.pose.orientation.z=float(np.sin(angle/2));out.pose.pose.orientation.w=float(np.cos(angle/2))
    jac=np.eye(6);jac[:2,:2]=matrix[:2,:2]
    covariance=np.asarray(message.pose.covariance).reshape(6,6)
    if not np.isfinite(covariance).all():raise ValueError('Invalid pose covariance')
    out.pose.covariance=(jac@covariance@jac.T).ravel().tolist()
    return out


class MapRelationRegistry(Node):
    def __init__(self):
        super().__init__('map_relation_registry')
        self.declare_parameter('config',str(ROOT/'config/map_relations_multi.yaml'))
        self.declare_parameter('peer_pose_max_age_sec',30.)
        self.cfg,self.specs=load_config(self.get_parameter('config').value)
        self.graph=None;self.last_state=None;self.poses={}
        state_qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub=self.create_publisher(String,'/map_relations/state',state_qos)
        self.response_pub=self.create_publisher(String,'/map_relations/responses',10)
        self.create_subscription(String,'/map_relations/requests',self.query,10)
        self.peer_pubs={};self.marker_pubs={};self.pose_subs=[]
        pose_qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for source,spec in self.specs.items():
            self.pose_subs.append(self.create_subscription(PoseWithCovarianceStamped,spec.pose_topic,
                lambda msg,r=source:self.poses.__setitem__(r,msg),pose_qos))
            self.marker_pubs[source]=self.create_publisher(MarkerArray,f'/map_relations/{source}/peers',10)
            for target in self.specs:
                if source!=target:
                    self.peer_pubs[(source,target)]=self.create_publisher(PoseWithCovarianceStamped,
                        f'/map_relations/{target}/peer/{source}/pose',10)
        self.create_timer(1.,self.reload)
        self.create_timer(.5,self.publish_peers)
        self.reload()

    def reload(self):
        try:
            graph=RelationGraph.load(self.cfg['registry_path'],self.specs)
            payload=dict(available=True,**graph.payload())
            self.graph=graph
        except Exception as exc:
            self.graph=None;payload=dict(available=False,error=str(exc))
        serialized=json.dumps(payload,allow_nan=False,sort_keys=True)
        if serialized!=self.last_state:
            self.state_pub.publish(String(data=serialized));self.last_state=serialized

    def query(self,msg):
        try:
            request=json.loads(msg.data)
            if not isinstance(request,dict):raise ValueError('Request must be JSON object')
            self.reload()  # Queries never intentionally use a stale map fingerprint.
            if self.graph is None:
                response=dict(success=False,request_id=request.get('request_id',''),error='Registry unavailable; inspect state')
            else:response=answer_query(self.graph,request)
        except Exception as exc:
            response=dict(success=False,error=str(exc))
        self.response_pub.publish(String(data=json.dumps(response,allow_nan=False)))

    def publish_peers(self):
        arrays={target:MarkerArray() for target in self.specs}
        for array in arrays.values():
            clear=Marker();clear.action=Marker.DELETEALL;array.markers.append(clear)
        if self.graph is not None:
            for index,((source,target),pub) in enumerate(self.peer_pubs.items()):
                msg=self.poses.get(source)
                if msg is None or msg.header.frame_id!=self.specs[source].frame:continue
                stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
                age=self.get_clock().now().nanoseconds/1e9-stamp
                if age<-.5 or age>float(self.get_parameter('peer_pose_max_age_sec').value):continue
                try:
                    matrix,_=self.graph.lookup(source,target)
                    out=project_pose(msg,matrix,self.specs[target].frame)
                except ValueError:continue
                pub.publish(out)
                marker=Marker();marker.header=out.header;marker.ns='peer_poses';marker.id=index
                marker.type=Marker.ARROW;marker.action=Marker.ADD;marker.pose=out.pose.pose
                marker.scale.x=.35;marker.scale.y=.08;marker.scale.z=.08
                marker.color.g=.8;marker.color.b=1.;marker.color.a=1.
                arrays[target].markers.append(marker)
                label=Marker();label.header=out.header;label.ns='peer_labels';label.id=index
                label.type=Marker.TEXT_VIEW_FACING;label.action=Marker.ADD
                label.pose.position=Point(x=out.pose.pose.position.x,y=out.pose.pose.position.y,z=.5)
                label.pose.orientation.w=1.;label.scale.z=.15;label.color.r=label.color.g=label.color.b=label.color.a=1.
                label.text=f'{source} in {target} (pose age {age:.1f}s)'
                arrays[target].markers.append(label)
        for target,array in arrays.items():self.marker_pubs[target].publish(array)


def main():
    rclpy.init();node=None
    try:
        node=MapRelationRegistry();rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if node is not None:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
