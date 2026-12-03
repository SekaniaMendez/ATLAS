"""Bounded ATLCAP01 reader matching core/storage/src/{CaptureCodec,BinaryIO}.

Every record CRC, event sequence, arrival time and completion footer is checked.
No recovery by silently skipping corrupt records is allowed.
"""
from pathlib import Path
import hashlib,struct,zlib
import numpy as np
POINT = np.dtype([('x','<f4'),('y','<f4'),('z','<f4'),('offset','<u4'),('reflectivity','u1'),('tag','u1')])
MAX_RECORD = 64 * 1024 * 1024

class CaptureReader:
    def __init__(self,path):
        path=Path(path);self.path=path/'events.atlas' if path.is_dir() else path
        self.stats={'events':0,'lidar_packets':0,'raw_points':0,'complete':False};self.sha256=None;self.metadata=None
    def records(self):
        h=hashlib.sha256();count=0;arrival=0;identity=None;last_time=None
        before=self.path.stat()
        with self.path.open('rb',buffering=1024*1024) as stream:
            def read(n):
                b=stream.read(n)
                if len(b)!=n:raise ValueError('Truncated RAW capture; completion is required')
                h.update(b);return b
            def record():
                length,crc=struct.unpack('<II',read(8))
                if not 0<length<=MAX_RECORD:raise ValueError('Invalid RAW record size')
                data=read(length)
                if zlib.crc32(data)!=crc:raise ValueError('RAW checksum mismatch')
                return data
            if read(8)!=b'ATLCAP01':raise ValueError('Unsupported RAW format')
            manifest=record()
            if len(manifest)<4 or struct.unpack_from('<I',manifest)[0]!=len(manifest)-4:raise ValueError('Invalid RAW manifest')
            self.metadata=manifest[4:].decode('utf-8')
            while True:
                data=record();kind=data[0]
                if kind==0:
                    if len(data)!=9 or struct.unpack_from('<Q',data,1)[0]!=count or stream.read(1):raise ValueError('Invalid RAW completion footer/trailing data')
                    break
                if kind not in (1,2,3,4,5) or len(data)<21:raise ValueError('Invalid RAW event')
                sequence,offset=struct.unpack_from('<QQ',data,1)
                if sequence!=count or offset<arrival:raise ValueError('RAW sequence/arrival order mismatch')
                count+=1;arrival=offset;self.stats['events']=count
                if kind!=1:continue
                if len(data)<43:raise ValueError('Truncated RAW lidar header')
                sensor,timestamp,clock=struct.unpack_from('<IQB',data,17)
                packet,frame,duration,n=struct.unpack_from('<IBII',data,30)
                if packet>65535 or len(data)!=43+n*18 or duration>1000000000 or clock not in (0,1,2):raise ValueError('Invalid RAW lidar frame')
                if identity is None:identity=(sensor,clock)
                if identity!=(sensor,clock):raise ValueError('Multiple sensors/clocks require an explicit calibration')
                if last_time is not None and timestamp<=last_time:raise ValueError('RAW sensor clock is not strictly increasing')
                last_time=timestamp
                pts=np.frombuffer(data,dtype=POINT,count=n,offset=43)
                if n and np.max(pts['offset'])>duration:raise ValueError('RAW point outside frame time')
                self.stats['lidar_packets']+=1;self.stats['raw_points']+=n
                yield timestamp,clock,pts
        after=self.path.stat()
        if (before.st_size,before.st_mtime_ns,before.st_ino)!=(after.st_size,after.st_mtime_ns,after.st_ino):raise ValueError('RAW changed while reading')
        self.stats.update(complete=True,sensor_id=identity[0] if identity else None,clock_source=identity[1] if identity else None)
        self.sha256=h.hexdigest()
    def batches(self,chunk_points=65536,min_range=.85,max_range=40.,clock=0,sector=None):
        xyz=[];times=[];reflectivity=[];size=0;self.stats.update(filtered_points=0,emitted_points=0)
        for stamp,source,p in self.records():
            if source!=clock:raise ValueError('Trajectory and RAW clock domains differ')
            v=np.column_stack([p['x'],p['y'],p['z']]).astype(np.float64)
            radius2=np.einsum('ni,ni->n',v,v);tag=p['tag']
            keep=np.isfinite(v).all(1)&(radius2>=min_range**2)&(radius2<=max_range**2)
            keep&=((tag&3)!=2)&(((tag>>2)&3)!=2)&(((tag>>4)&3)!=2)
            if sector is not None:keep&=sector(v)
            self.stats['filtered_points']+=int(len(p)-keep.sum())
            if not keep.any():continue
            xyz.append(v[keep]);times.append(np.asarray(stamp+p['offset'][keep].astype(np.int64),dtype=np.int64));reflectivity.append(p['reflectivity'][keep]);size+=int(keep.sum())
            if size>=chunk_points:
                self.stats['emitted_points']+=size
                yield np.concatenate(xyz),np.concatenate(times),np.concatenate(reflectivity)
                xyz=[];times=[];reflectivity=[];size=0
        if size:
            self.stats['emitted_points']+=size
            yield np.concatenate(xyz),np.concatenate(times),np.concatenate(reflectivity)
