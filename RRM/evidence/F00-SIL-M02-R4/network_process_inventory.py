"""Scoped proc socket/route/process/config inspection; no socket connections or ROS."""
import hashlib
import json
import os
from pathlib import Path

OUT=Path(__file__).resolve().parent

def read(path,limit=65536):
    with Path(path).open('rb') as f:raw=f.read(limit+1)
    if len(raw)>limit:raise ValueError('READ_BOUND:'+str(path))
    return raw

containers=[json.loads(line) for line in (OUT/'containers.stdout.txt').read_text().splitlines()]
roles={c['Name'].strip('/'):c for c in containers}
selected={'robot':[66505,66506,66521,66522], 'isaac':[38162,67413], 'gcs':[65994,65995,66000]}
role_container={'robot':containers[0],'isaac':containers[1],'gcs':containers[2]}
allow={'ROS_DOMAIN_ID','ROBOT_NAME','ROS_DISTRO','RMW_IMPLEMENTATION','ROS_LOCALHOST_ONLY','SIM_IP','FCU_URL',
 'TGT_SYSTEM','FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE','AIRSTACK_STACK_DIR','AIRSTACK_STACK_ENTRY'}
processes=[];networks=[];configs=[]
for role,container in role_container.items():
    init=Path('/proc')/str(container['State']['Pid'])
    networks.append({'role':role,'netns':os.readlink(init/'ns/net'),
       'route':read(init/'net/route').decode(),'interfaces':read(init/'net/dev').decode(),
       'socket_tables':{name:read(init/'net'/name,32768).decode() for name in ('tcp','tcp6','udp','udp6')}})
    for pid in selected[role]:
        p=Path('/proc')/str(pid)
        argv=[s.decode(errors='replace') for s in read(p/'cmdline',16384).split(b'\0') if s]
        env={}
        for entry in read(p/'environ',32768).split(b'\0'):
            key,_,value=entry.partition(b'=')
            if key.decode(errors='replace') in allow:env[key.decode()]=value.decode(errors='replace')
        status={line.split(':',1)[0]:line.split(':',1)[1].strip() for line in read(p/'status').decode().splitlines() if ':' in line}
        fd=[];fd_count=0
        for entry in sorted((p/'fd').iterdir(),key=lambda x:int(x.name)):
            fd_count+=1
            if fd_count>4096:raise ValueError('FD_SCAN_BOUND')
            try:target=os.readlink(entry)
            except FileNotFoundError:continue
            if target.startswith('/dev/') or (target.startswith('socket:') and pid in (66505,67413,65994,66000)):
                fd.append({'fd':entry.name,'target':target})
        processes.append({'role':role,'pid':pid,'argv':argv,'exe':os.readlink(p/'exe'),
            'netns':os.readlink(p/'ns/net'),'selected_environment':env,
            'status':{k:status.get(k) for k in ('Uid','CapEff','NoNewPrivs','Seccomp')},'fd_scan_count':fd_count,'retained_device_and_selected_socket_descriptors':fd})
        paths=[]
        if '-c' in argv and 'ddsrouter' in argv[0]:paths.append(argv[argv.index('-c')+1])
        if '--config-path' in argv:paths.append(argv[argv.index('--config-path')+1])
        for n,value in enumerate(argv[:-1]):
            if value=='--params-file':paths.append(argv[n+1])
        for name in paths:
            file=p/'root'/name.lstrip('/')
            try:data=read(file,16384)
            except FileNotFoundError:
                configs.append({'pid':pid,'path':name,'read_status':'UNAVAILABLE_AT_REFERENCED_PATH; loaded configuration not inferred'})
                continue
            # Retain only reviewed launch/router parameter artifacts, never credential files.
            if not (name.startswith('/tmp/') or 'dds' in name):continue
            configs.append({'pid':pid,'path':name,'sha256':hashlib.sha256(data).hexdigest(),
                'text':data.decode(errors='replace')})
print(json.dumps({'processes':processes,'networks':networks,'configs':configs},separators=(',',':')))
