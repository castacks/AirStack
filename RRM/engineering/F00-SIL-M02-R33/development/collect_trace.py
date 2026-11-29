"""Prospective bounded subscription-only collector. Never run against ROS in R33."""
import argparse
import json
import math
from pathlib import Path
import time

CODES=set(range(1,24))


def validate_trace(events):
    samples=[e for e in events if e.get('schema')=='rrm-guard-readback/v1']
    summaries=[e for e in events if e.get('schema')=='rrm-guard-readback-summary/v1']
    if len(summaries)!=1:raise ValueError('MISSING_OR_DUPLICATE_SUMMARY')
    summary=summaries[0]
    if not 1<=len(samples)<=512:raise ValueError('NO_EVENTS_OR_BOUND')
    if any(type(summary[k]) is not int or summary[k]<0 for k in ('captured','dropped','sent','publish_failed','last_started','last_completed')):raise ValueError('SUMMARY_FIELDS')
    if summary['dropped'] or summary['publish_failed']:raise ValueError('DIAGNOSTIC_LOSS')
    if summary['captured']!=summary['sent'] or summary['sent']!=len(samples):raise ValueError('CAPTURE_COUNT_MISMATCH')
    for i,event in enumerate(samples):
        if type(event['seq']) is not int or event['seq']!=i:raise ValueError('SEQUENCE_GAP')
        if any(type(event[k]) is not int for k in ('seq','request','mono_ns','code','age_ns','count','type','flags','dropped','publish_failed','verified_ns','freshness_deadline_ns')):raise ValueError('EVENT_FIELDS')
        if type(event['double_value']) not in (int,float) or not math.isfinite(event['double_value']):raise ValueError('NONFINITE_EVENT')
        if event['code'] not in CODES or type(event['request']) is not int or event['request']<0:raise ValueError('EVENT_FIELDS')
        if event['dropped'] or event['publish_failed']:raise ValueError('DIAGNOSTIC_LOSS')
        expected=event['verified_ns']+500000000 if event['verified_ns'] else -1
        if event['freshness_deadline_ns']!=expected:raise ValueError('FRESHNESS_DEADLINE')
    begun={e['request'] for e in samples if e['code']==1 and e['request']>0}
    finished={e['request'] for e in samples if e['code'] in {6,7,8,9,10,11,12} and e['request']>0}
    pending=sorted(begun-finished)
    return dict(trace_completeness='PASS',events=len(samples),
                attempt_coverage='PARTIAL_WINDOW' if pending else 'COMPLETE_CAPTURED_ATTEMPTS',
                complete_attempts=len(begun & finished),unresolved_requests=pending,
                meaning='Wire coverage only; open boundary attempts remain unknown. Native failure codes are findings, not F00 verdicts')


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);p.add_argument('--run-id',required=True);args=p.parse_args()
    import os
    if os.environ.get('ROS_DOMAIN_ID')!='1' or os.environ.get('ROBOT_NAME')!='robot_1':raise ValueError('TARGET')
    out=Path(args.output).resolve()
    allowed=Path('/root/AirStack/robot/ros_ws/.rrm-diagnostics').resolve()
    if allowed not in out.parents:raise ValueError('DIAGNOSTIC_OUTPUT_BIND_REQUIRED')
    import rclpy
    from std_msgs.msg import String,Bool
    from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
    rclpy.init(args=[]);node=rclpy.create_node('rrm_r33_readback_trace',enable_rosout=False,start_parameter_services=False,use_global_arguments=False)
    file=out.open('xb');size=0;count=0;events=[];subscriptions=[];summary=False
    def write(row):
        nonlocal size,count
        raw=(json.dumps(row,allow_nan=False)+'\n').encode()
        if len(raw)>2048 or size+len(raw)+4096>512*1024 or count>=1024:raise ValueError('OUTPUT_BOUND')
        file.write(raw);file.flush();size+=len(raw);count+=1
    def callback(topic):
        def receive(msg):
            nonlocal summary
            value=msg.data
            if isinstance(value,str) and len(value.encode())>512:raise ValueError('MESSAGE_BOUND')
            write(dict(topic=topic,data=value,receipt_wall_ns=time.time_ns(),receipt_monotonic_ns=time.monotonic_ns()))
            if topic.endswith('actuation_readback_diagnostic'):
                event=json.loads(value)
                if event.get('schema') not in ('rrm-guard-readback/v1','rrm-guard-readback-summary/v1'):raise ValueError('SCHEMA')
                if len(events)>=513:raise ValueError('TRACE_COUNT_BOUND')
                events.append(event)
                if event['schema'].endswith('summary/v1'):summary=True
        return receive
    try:
        qos=QoSProfile(depth=513,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for suffix,kind in [('actuation_readback_diagnostic',String),('actuation_status',String),('actuation_ready',Bool)]:
            topic='/robot_1/interface/'+suffix;subscriptions.append(node.create_subscription(kind,topic,callback(topic),qos if suffix=='actuation_readback_diagnostic' else QoSProfile(depth=10)))
        write(dict(kind='start',run_id=args.run_id,scope='PASSIVE_NATIVE_TRACE_ONLY'))
        start=time.monotonic()
        while time.monotonic()-start<8.5 and not summary:rclpy.spin_once(node,timeout_sec=.025)
        result=validate_trace(events)
        write(dict(kind='end',result=result,elapsed_s=time.monotonic()-start))
        print(json.dumps(dict(output=str(out),bytes=size,records=count,result=result)))
    finally:file.close();node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
