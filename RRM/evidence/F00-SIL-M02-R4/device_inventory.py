"""Read metadata only through designated container roots; never opens device nodes."""
import hashlib
import itertools
import json
import os
from pathlib import Path
import stat

OUT=Path(__file__).resolve().parent
containers=[json.loads(line) for line in (OUT/'containers.stdout.txt').read_text().splitlines()]

def bounded_text(path, limit=32768):
    with Path(path).open('rb') as f: data=f.read(limit+1)
    if len(data)>limit: raise ValueError('FILE_BOUND:'+str(path))
    return data.decode(errors='replace')

def entries(path, limit=512):
    try:
        with os.scandir(path) as scan: result=list(itertools.islice(scan,limit+1))
    except FileNotFoundError: return []
    if len(result)>limit:raise ValueError('DIRECTORY_BOUND:'+str(path))
    return sorted(result,key=lambda e:e.name)

result=[]
for c in containers:
    pid=c['State']['Pid'];proc=Path('/proc')/str(pid);root=proc/'root'
    identity=bounded_text(proc/'stat').rsplit(')',1)[1].split()[19]
    status={line.split(':',1)[0]:line.split(':',1)[1].strip() for line in bounded_text(proc/'status').splitlines() if ':' in line}
    devices=[]; special=[]
    for entry in entries(root/'dev'):
        st=entry.stat(follow_symlinks=False)
        if stat.S_ISCHR(st.st_mode) or stat.S_ISBLK(st.st_mode):
            devices.append({'path':'/dev/'+entry.name,'kind':'char' if stat.S_ISCHR(st.st_mode) else 'block',
                'major':os.major(st.st_rdev),'minor':os.minor(st.st_rdev),'mode':oct(stat.S_IMODE(st.st_mode)),
                'uid':st.st_uid,'gid':st.st_gid})
    for relative in ('dev/bus/usb','dev/serial/by-id','dev/serial/by-path','dev/v4l/by-id'):
        directory=root/relative
        item={'path':'/'+relative,'exists':directory.exists(),'entries':[]}
        for entry in entries(directory,64):
            st=entry.stat(follow_symlinks=False)
            record={'name':entry.name,'mode':oct(stat.S_IMODE(st.st_mode)),'symlink':entry.is_symlink()}
            if stat.S_ISCHR(st.st_mode):record['device']=[os.major(st.st_rdev),os.minor(st.st_rdev)]
            if entry.is_symlink():record['target']=os.readlink(entry.path)
            if entry.is_dir(follow_symlinks=False):
                record['children']=[{'name':e.name,'mode':oct(stat.S_IMODE(e.stat(follow_symlinks=False).st_mode)),
                    'rdev':e.stat(follow_symlinks=False).st_rdev} for e in entries(entry.path,64)]
            item['entries'].append(record)
        special.append(item)
    usb=[]
    for entry in entries(root/'sys/bus/usb/devices',64):
        attrs={}
        for name in ('idVendor','idProduct','bDeviceClass','manufacturer','product','authorized'):
            path=Path(entry.path)/name
            if path.is_file():attrs[name]=bounded_text(path,1024).strip()
        usb.append({'entry':entry.name,'attributes':attrs})
    mounts=[]; mount_count=0; mount_bytes=0
    with (proc/'mountinfo').open('rb') as mount_file:
        while True:
            raw=mount_file.readline(8193)
            if not raw:break
            mount_count+=1;mount_bytes+=len(raw)
            if len(raw)>8192 or mount_bytes>1048576:raise ValueError('STREAMED_MOUNT_BOUND')
            line=raw.decode(errors='replace').rstrip();dest=line.split()[4]
            if dest in ('/','/dev','/sys','/sys/fs/cgroup','/proc') or dest.startswith('/dev/'):
                mounts.append(line)
    if len(mounts)>128:raise ValueError('SELECTED_MOUNT_BOUND')
    caps=int(status['CapEff'],16)
    result.append({'container_id':c['Id'],'name':c['Name'],'init_pid':pid,
      'effective_status':{k:status.get(k) for k in ('Uid','Gid','CapEff','CapBnd','NoNewPrivs','Seccomp')},
      'capabilities':{name:bool(caps & (1<<bit)) for name,bit in [('SYS_ADMIN',21),('MKNOD',27),('NET_ADMIN',12),('NET_RAW',13)]},
      'device_nodes':devices,'special_directories':special,'usb_sysfs':usb,
      'net_interfaces':bounded_text(proc/'net/dev',8192),'cgroup':bounded_text(proc/'cgroup',4096),
      'selected_mountinfo':mounts,'mount_table_entries':mount_count,'mount_table_bytes':mount_bytes,'device_node_open_operations':0})
    assert bounded_text(proc/'stat').rsplit(')',1)[1].split()[19]==identity,'INIT_PID_CHANGED'
print(json.dumps(result,allow_nan=False))
