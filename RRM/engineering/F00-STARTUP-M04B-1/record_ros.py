#!/usr/bin/env python3
"""Read-only full-callback startup recorder, run only through owned supervisor.

Config JSON argv1: output directory, domain, duration_s<=205, expected robot_1.
This is an observer, never a vehicle/launch owner. No service clients/publishers.
"""
import json
import os
from pathlib import Path
import sys
import time
from capture import Records,marker


def main(config):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy,ReliabilityPolicy
    from rosidl_runtime_py.convert import message_to_ordereddict
    from mavros_msgs.msg import State,ExtendedState
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Bool,String
    from rosgraph_msgs.msg import Clock
    from action_msgs.msg import GoalStatusArray
    domain=config['domain'];duration=config['duration_s'];out=Path(config['output'])
    if type(domain) is not int or str(domain)!=os.environ.get('ROS_DOMAIN_ID'):
        raise ValueError('DOMAIN_IDENTITY')
    if type(duration) not in (float,int) or not 0<duration<=205:
        raise ValueError('CAPTURE_DURATION')
    out.mkdir(parents=True,exist_ok=True)
    writer=Records(out/'telemetry.jsonl',config.get('limit_bytes',64*1024*1024))
    rclpy.init()
    node=rclpy.create_node('rrm_startup_observer',enable_rosout=False,start_parameter_services=False)
    start=time.monotonic();counts={};stop=[];subscriptions=[];initial_positions={}
    topics={'/robot_1/interface/mavros/state':State,'/robot_1/interface/mavros/extended_state':ExtendedState,
            '/robot_1/interface/mavros/local_position/odom':Odometry,'/robot_1/odometry_conversion/odometry':Odometry,
            '/robot_1/interface/actuation_ready':Bool,'/robot_1/interface/actuation_status':String,'/clock':Clock}
    topics.update({'/robot_1/tasks/'+a+'/_action/status':GoalStatusArray for a in ('takeoff','land','fixed_trajectory','navigate','exploration')})
    try:
        def callback(topic):
            def received(message,info):
                fields=message_to_ordereddict(message)
                data=dict(topic=topic,type=type(message).__name__,message=fields,
                    middleware_source_ns=getattr(info,'source_timestamp',None),
                    middleware_received_ns=getattr(info,'received_timestamp',None),
                    publisher_gid_hex=bytes(info.publisher_gid).hex() if hasattr(info,'publisher_gid') else None)
                writer.put('message',data);counts[topic]=counts.get(topic,0)+1
                if isinstance(message,State) and message.armed:stop.append('ARMED')
                if isinstance(message,ExtendedState) and message.landed_state in (2,3,4):stop.append('NON_GROUNDED')
                if isinstance(message,GoalStatusArray) and any(s.status in (1,2,3) for s in message.status_list):stop.append('ACTIVE_OR_PENDING_GOAL')
                if isinstance(message,Odometry):
                    # No motion allowance is invented. Nonzero requires PD/truth review.
                    v=message.twist.twist.linear
                    p=message.pose.pose.position;xyz=(p.x,p.y,p.z)
                    initial_positions.setdefault(topic,xyz)
                    if xyz!=initial_positions[topic]:stop.append('NONZERO_DISPLACEMENT_UNRESOLVED')
                    if any(x!=0 for x in (v.x,v.y,v.z)):stop.append('NONZERO_VELOCITY_UNRESOLVED')
            return received
        for topic,kind in topics.items():
            qos=QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE) if kind is GoalStatusArray else qos_profile_sensor_data
            subscriptions.append(node.create_subscription(kind,topic,callback(topic),qos))
        writer.put('observer_identity',dict(domain=domain,robot='robot_1',pid=os.getpid(),topics={k:v.__name__ for k,v in topics.items()},transaction_capture='NONE; telemetry and graph only',fixture_label=config.get('fixture_label')))
        marker(out/'recorder-ready.json',dict(pid=os.getpid(),domain=domain,robot='robot_1',wall_ns=time.time_ns(),monotonic_ns=time.monotonic_ns(),duration_s=duration))
        previous=None;last_graph=0
        while rclpy.ok() and time.monotonic()-start<duration and not stop:
            rclpy.spin_once(node,timeout_sec=.025)
            if (out/'observer-error.json').exists():stop.append('LAUNCH_OBSERVER_FAILURE')
            if time.monotonic()-last_graph>=.2:
                graph={'topics':dict(node.get_topic_names_and_types()),'parameter_services':{k:v for k,v in node.get_service_names_and_types() if k.startswith('/robot_1/interface/mavros/setpoint_raw/')}}
                for topic,kind in topics.items():
                    expected=kind.__module__.split('.')[0]+'/msg/'+kind.__name__
                    if topic in graph['topics'] and graph['topics'][topic]!=[expected]:stop.append('TOPIC_TYPE_CONFLICT:'+topic)
                if graph!=previous:writer.put('graph',graph);previous=graph
                last_graph=time.monotonic()
        writer.put('capture_end',dict(callback_counts=counts,stop_reasons=stop,elapsed_monotonic_s=time.monotonic()-start,
            coverage='All received callbacks retained; DDS delivery loss not independently bounded; no native transaction payload capture'))
        writer.close()
        print(json.dumps(dict(status='STOP' if stop else 'CAPTURE_COMPLETE',counts=counts,stop_reasons=stop)),flush=True)
        return 10 if stop else 0
    except Exception as error:
        print(json.dumps(dict(status='CAPTURE_FAILURE',error=repr(error))),file=sys.stderr,flush=True)
        return 21
    finally:
        node.destroy_node();rclpy.shutdown()
        if not writer.file.closed:writer.close()


if __name__=='__main__':
    raise SystemExit(main(json.loads(Path(sys.argv[1]).read_text())))
