"""Read-only fixed journal verifier/correlator. No ROS, service or control APIs."""
import argparse,collections,hashlib,json,math,struct,time
from pathlib import Path
H=struct.Struct('<8s4I13Q64s64s');E=struct.Struct('<5Q6q4I16sdQ24s')
NAMES={1:'MAP_CLIENT',2:'MAP_SERVICE',3:'MAP_CALLBACK',4:'WRITER_ALIAS',10:'SEND_BEGIN',11:'SEND_END',12:'SERVER_TAKE',13:'CALLBACK_BEGIN',14:'CALLBACK_END',15:'RESPONSE_BEGIN',16:'RESPONSE_END',17:'CLIENT_TAKE',30:'CREATED',31:'ASYNC_RETURN',32:'WAIT_BEGIN',33:'WAIT_END',34:'REMOVE_PENDING',40:'HANDLE_ENTER',41:'PENDING_FOUND',42:'PROMISE_BEFORE',43:'PROMISE_AFTER',44:'UNMATCHED_RESPONSE',50:'GUARD',51:'STARTUP_RESULT'}

def read(path,allow_early=False):
 raw=Path(path).read_bytes()
 if len(raw)<H.size:raise ValueError('INCOMPLETE_HEADER')
 h=H.unpack_from(raw)
 magic,version,size,cap,pid=h[:5];start,duration,wall,lo,hi,ticks,lock,count,drops,failures,sealed,errors,last=h[5:18]
 if magic!=b'RRM37V1\0' or version!=1 or size!=E.size or cap not in (512,1024) or len(raw)!=H.size+cap*E.size:raise ValueError('LAYOUT_OR_TRUNCATION')
 if lock or not sealed:raise ValueError('INCOMPLETE_COMMIT_OR_UNSEALED')
 if drops or failures or errors:raise ValueError('LOSS_OR_DIAGNOSTIC_FAILURE')
 if not 0<count<=cap:raise ValueError('EMPTY_OR_COUNT')
 if not lo<=hi or not ticks or not pid or duration!=8_000_000_000:raise ValueError('CLOCK_OR_IDENTITY')
 if sealed<start+duration and not allow_early:raise ValueError('EARLY_END')
 run=h[18].split(b'\0')[0].decode();clock=h[19].split(b'\0')[0].decode()
 if not run or not clock.startswith('time:['):raise ValueError('CLOCK_PROVENANCE')
 events=[];previous={}
 for i in range(count):
  b=bytearray(raw[H.size+i*E.size:H.size+(i+1)*E.size]);r=E.unpack(b);expected=r[14];b[100:104]=bytes(4);crc=2166136261
  for byte in b:crc=((crc^byte)*16777619)&0xffffffff
  if crc!=expected:raise ValueError('RECORD_CHECKSUM')
  index,ns,tid,local,handle,wire,code,a,bb,src,recv,kind,service,flags,_,guid,scalar,aux,_=r
  if index!=i or ns<previous.get(tid,0) or not start<=ns<=start+duration or kind not in NAMES or not math.isfinite(scalar):raise ValueError('SEQUENCE_CLOCK_OR_EVENT')
  if kind==50 and (bb<0 or bb>ns or (a>=0 and bb+a>ns)):raise ValueError('GUARD_CLOCK_DOMAIN')
  previous[tid]=ns
  events.append(dict(index=index,mono_ns=ns,tid=tid,local_id=local,handle=handle,wire=wire,code=code,a=a,b=bb,source_ns=src,received_ns=recv,kind=NAMES[kind],service=service,flags=flags,guid=guid.hex() if flags&1 else None,scalar=scalar))
 if events[-1]['mono_ns']!=last:raise ValueError('LAST_EVENT')
 return dict(schema='rrm-matched-journal/v1',path=str(path),sha256=hashlib.sha256(raw).hexdigest(),run=run,pid=pid,start_ticks=ticks,clock_namespace=clock,start_ns=start,duration_ns=duration,sealed_ns=sealed,full_window=sealed>=start+duration,wall_offset_interval_ns=[wall-hi,wall-lo],count=count,events=events)

def correlate(native,server):
 if native['run']!=server['run'] or native['clock_namespace']!=server['clock_namespace'] or native['start_ns']!=server['start_ns']:raise ValueError('CLOCK_OR_RUN_MISMATCH')
 # Raw GUID alias equivalence must be witnessed across actual wire transactions.
 by=collections.defaultdict(list);unreturned_calls=0
 for role,j in [('client',native),('server',server)]:
  pending=collections.defaultdict(list);expanded=[]
  for event in j['events']:
   if event['kind']=='SEND_BEGIN':pending[(event['handle'],event['tid'])].append(event)
   if event['kind']=='SEND_END' and pending[(event['handle'],event['tid'])]:
    begin=pending[(event['handle'],event['tid'])].pop();expanded.append(dict(begin,wire=event['wire'],guid=event['guid'],inferred_key='same-thread call entry/return stack'))
   expanded.append(event)
  unreturned_calls+=sum(len(stack) for stack in pending.values())
  for e in expanded:
   if e['guid'] and e['wire']>0 and e['service']:
    by[(e['guid'],e['wire'],e['service'])].append(dict(e,role=role))
 out=[]
 for key,ev in sorted(by.items(),key=lambda kv:min(e['mono_ns'] for e in kv[1])):
  ix=collections.defaultdict(list)
  for e in ev:ix[e['kind']].append(e)
  # No nearest-time or sequence-only join. One actual dispatch per key required.
  if not ix['SEND_END']:continue
  if len(ix['SEND_END'])!=1:raise ValueError('DUPLICATE_TRANSACTION_KEY')
  for k in ('SERVER_TAKE','CALLBACK_BEGIN','CALLBACK_END','WAIT_BEGIN','WAIT_END','PROMISE_BEFORE','PROMISE_AFTER','REMOVE_PENDING'):
   if len(ix[k])>1:raise ValueError('DUPLICATE_PHASE_'+k)
  times={k:v[0]['mono_ns'] for k,v in ix.items() if v}
  if len(ix['RESPONSE_BEGIN'])!=len(ix['RESPONSE_END']):raise ValueError('INCOMPLETE_RESPONSE_SEND')
  for begin,end in zip(ix['RESPONSE_BEGIN'],ix['RESPONSE_END']):
   if begin['mono_ns']>end['mono_ns']:raise ValueError('RESPONSE_CALL_ORDER')
  for chain in [('SERVER_TAKE','CALLBACK_BEGIN','CALLBACK_END'),('CLIENT_TAKE','HANDLE_ENTER','PENDING_FOUND','PROMISE_BEFORE','PROMISE_AFTER'),('WAIT_BEGIN','WAIT_END','REMOVE_PENDING')]:
   pts=[times[k] for k in chain if k in times]
   if any(a>b for a,b in zip(pts,pts[1:])):raise ValueError('INCONSISTENT_CLOCK_ORDER')
  deadline=times.get('WAIT_BEGIN',0)+250_000_000 if 'WAIT_BEGIN' in times else None
  timeout=bool(ix['WAIT_END']) and ix['WAIT_END'][0]['code']==0
  mechanism='NO_TIMEOUT' if ix['WAIT_END'] and not timeout else 'INCOMPLETE_WINDOW'
  remove=ix['REMOVE_PENDING'][0]['code'] if ix['REMOVE_PENDING'] else None
  if timeout:
   mechanism='UNLOCALIZED_FUTURE_TIMEOUT'
   if ix['PENDING_FOUND'] and ix['PENDING_FOUND'][0]['code']==1 and remove==0 and 'PROMISE_AFTER' in times and 'PROMISE_BEFORE' in times and times['PENDING_FOUND']<=times['WAIT_END']<times['PROMISE_BEFORE']:
    mechanism='OBSERVED_PENDING_OWNERSHIP_FUTURE_COMPLETION_RACE'
   elif all(k in times for k in ('CALLBACK_BEGIN','CALLBACK_END')) and times['CALLBACK_END']-times['CALLBACK_BEGIN']>250_000_000 and times['CALLBACK_BEGIN']<times['WAIT_END']<times['CALLBACK_END'] and ('RESPONSE_BEGIN' not in times or times['RESPONSE_BEGIN']>times['WAIT_END']):mechanism='SERVER_CALLBACK_INTERVAL_EXCEEDS_WAIT_BUDGET'
   elif 'RESPONSE_END' in times and times['RESPONSE_END']<=deadline and 'CLIENT_TAKE' in times and times['CLIENT_TAKE']>deadline:mechanism='RESPONSE_DELIVERY_OR_CLIENT_TAKE_SCHEDULING'
   elif 'SERVER_TAKE' in times and times['SERVER_TAKE']>deadline:mechanism='REQUEST_DELIVERY_OR_SERVER_TAKE_SCHEDULING'
  lat={}
  for label,a,b in [('send_to_server_take','SEND_BEGIN','SERVER_TAKE'),('server_callback','CALLBACK_BEGIN','CALLBACK_END'),('server_send_call','RESPONSE_BEGIN','RESPONSE_END'),('response_to_client_take','RESPONSE_BEGIN','CLIENT_TAKE'),('post_take_to_promise','CLIENT_TAKE','PROMISE_AFTER'),('wait_observed','WAIT_BEGIN','WAIT_END')]:
   if a in times and b in times:lat[label+'_ns']=times[b]-times[a]
  required=['SEND_BEGIN','SEND_END','ASYNC_RETURN','WAIT_BEGIN','WAIT_END','SERVER_TAKE','CALLBACK_BEGIN']
  if ix['WAIT_END']:
   required+=['REMOVE_PENDING'] if timeout else ['CALLBACK_END','RESPONSE_BEGIN','RESPONSE_END','CLIENT_TAKE','HANDLE_ENTER','PENDING_FOUND','PROMISE_BEFORE','PROMISE_AFTER']
  missing=[phase for phase in required if phase not in times]
  out.append(dict(missing_phases=missing,guid=key[0],sequence=key[1],service=key[2],local_id=ix['ASYNC_RETURN'][0]['local_id'] if ix['ASYNC_RETURN'] else None,times=times,deadline_marker_ns=deadline,timeout=timeout,remove_result=remove,server_matched=bool(ix['SERVER_TAKE']),mechanism=mechanism,latencies=lat,late_unmatched=bool(ix['UNMATCHED_RESPONSE']),response_dispatch_count=len(ix['RESPONSE_END']),client_take_count=len(ix['CLIENT_TAKE']),event_order=[dict(role=e['role'],index=e['index'],kind=e['kind'],mono_ns=e['mono_ns']) for e in sorted(ev,key=lambda x:x['mono_ns'])]))
 if not out:raise ValueError('NO_CORRELATED_DISPATCHES')
 matched=sum(r['server_matched'] for r in out)
 if not matched:raise ValueError('GUID_MAPPING_UNVERIFIED')
 creations={e['local_id']:e for e in native['events'] if e['kind']=='CREATED'}
 dispatch_ids={e['local_id'] for e in native['events'] if e['kind']=='ASYNC_RETURN'}
 undispatched=[dict(local_id=k,creation_mono_ns=v['mono_ns'],service=v['code'],evidence='CREATION_OBSERVED_NO_ASYNC_RETURN; inspect source/status phases, not a server nonarrival claim') for k,v in creations.items() if k not in dispatch_ids]
 return dict(schema='rrm-matched-analysis/v1',unreturned_send_calls=unreturned_calls,creations_without_async_return=undispatched,matched_transactions=matched,total_dispatches=len(out),get_dispatches=sum(r['service']==1 for r in out),set_dispatches=sum(r['service']==2 for r in out),complete_native_attempts=sum(not r['missing_phases'] for r in out),partial_native_attempts=sum(bool(r['missing_phases']) for r in out),transactions=out,limits='take timestamps include executor selection; middleware source/receive stamps remain uninterpreted; promise fulfillment bracketed; no missing-event nonarrival claim')

if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('native',type=Path);p.add_argument('server',type=Path);p.add_argument('--allow-partial','--allow-early-offline',dest='allow_early_offline',action='store_true');p.add_argument('--output',type=Path,required=True);a=p.parse_args()
 n=read(a.native,a.allow_early_offline);s=read(a.server,a.allow_early_offline);
 if not any(e['kind']=='GUARD' for e in n['events']):raise ValueError('GUARD_HOOK_COVERAGE_UNVERIFIED')
 result=dict(native=n,server=s,analysis=correlate(n,s));encoded=json.dumps(result,indent=2)+'\n';
 if len(encoded.encode())>2*1024*1024:raise ValueError('OUTPUT_BOUND')
 with a.output.open('x') as f:f.write(encoded)
 print(json.dumps({k:v for k,v in result['analysis'].items() if k!='transactions'}))
