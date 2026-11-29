"""R38 bounded passive state observer; existing R20 validators, no services."""
import json,os,time,signal
import rclpy
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy,qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py.convert import message_to_ordereddict
# Existing R20 TOPICS/unsafe/callback_metadata are prepended, unchanged.
assert os.environ.get('ROS_DOMAIN_ID')=='1' and os.environ.get('ROBOT_NAME')=='robot_1'
bindings={t:k for t,k in TOPICS.items() if k!='nav_msgs/msg/Odometry' and t!='/clock'}
stop=False
def halt(*args):
 global stop
 stop=True
signal.signal(signal.SIGINT,halt);signal.signal(signal.SIGTERM,halt)
rclpy.init(args=[]);n=rclpy.create_node('rrm_r38_safety_watch',enable_rosout=False,start_parameter_services=False,use_global_arguments=False)
start=time.monotonic();count=0;total_bytes=0;initial={};subs=[]
def output(row):
 global total_bytes
 text=json.dumps(row,allow_nan=False);total_bytes+=len(text.encode())+1
 if total_bytes>2*1024*1024:raise RuntimeError('WATCH_OUTPUT_BOUND')
 print(text,flush=True)
def callback(topic,kind):
 def receive(message,info):
  global count
  data=message_to_ordereddict(message);reason=unsafe(topic,data,initial)
  if kind=='std_msgs/msg/Bool' and type(data.get('data')) is not bool:reason='INVALID_BOOL'
  if kind=='std_msgs/msg/String' and not isinstance(data.get('data'),str):reason='INVALID_STRING'
  if topic.endswith('/state_health_reason') and data['data']!='healthy':reason='MONITOR_NOT_HEALTHY'
  if topic.endswith('/pause_intervention_status'):
   state=json.loads(data['data'])
   if any(state.get(k) for k in ('active','escalation_required','deadline_exceeded')):reason='MONITOR_INTERVENTION_ACTIVE'
  count+=1
  if count>4096:raise RuntimeError('WATCH_CALLBACK_BOUND')
  output(dict(kind='sample',topic=topic,type=kind,message=data,receipt_wall_ns=time.time_ns(),receipt_monotonic_ns=time.monotonic_ns(),metadata=callback_metadata(info),critical=reason))
 return receive
try:
 for topic,kind in bindings.items():
  qos=qos_profile_sensor_data
  if kind=='action_msgs/msg/GoalStatusArray':qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
  subs.append(n.create_subscription(get_message(kind),topic,callback(topic,kind),qos))
 output(dict(kind='observer_started',pid=os.getpid(),wall_ns=time.time_ns(),monotonic_ns=time.monotonic_ns(),topics=bindings,bound_s=45,record_bound=4096,output_bound=2097152))
 # Targeted endpoint metadata only; no graph-wide discovery.
 next_metadata=start+1.0
 while not stop and time.monotonic()-start<45:
  rclpy.spin_once(n,timeout_sec=.01)
  if next_metadata and time.monotonic()>=next_metadata:
   rows={}
   for topic in bindings:
    pubs=n.get_publishers_info_by_topic(topic)
    if len(pubs)>8:raise RuntimeError('PUBLISHER_METADATA_BOUND')
    rows[topic]=[dict(node=p.node_name,namespace=p.node_namespace,type=p.topic_type,gid=list(p.endpoint_gid)) for p in pubs]
   output(dict(kind='endpoints',wall_ns=time.time_ns(),monotonic_ns=time.monotonic_ns(),publishers=rows));next_metadata=None
 output(dict(kind='observer_finished',count=count,elapsed_s=time.monotonic()-start,requested_stop=stop))
except BaseException as error:
 output(dict(kind='observer_error',critical=repr(error)));raise
finally:
 n.destroy_node();rclpy.try_shutdown()

