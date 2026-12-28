"""Lossless NumPy replay. Keep memory bounded while recording long runs.

Small recordings retain schema 1. In schema 2 use chunks() to iterate over
ordered blocks; the image data and raw C structures have no pickle payload.
"""
from pathlib import Path
from zipfile import ZipFile,ZIP_DEFLATED
import os,json
import numpy as np

KEYS=('rgb','gray','labels','inputs','areas')
CHUNK=256
class Recorder:
    def __init__(self,path,stride):
        self.path=Path(path)
        self.temp=self.path.with_name(self.path.name+f'.{os.getpid()}.part')
        self.stride=stride;self.items=[];self.count=0;self.z=None
    def write(self,key,arr):
        with self.z.open(key+'.npy','w',force_zip64=True) as buf:
            np.save(buf,arr,allow_pickle=False)
    def append(self,rgb,gray,labels,sensors,area):
        if len(self.items)==CHUNK:self.flush()
        self.items.append((rgb,gray,labels,bytes(sensors),area))
    def flush(self,small=False):
        if not self.items:return
        if self.z is None:self.z=ZipFile(self.temp,'w',compression=ZIP_DEFLATED,compresslevel=3)
        prefix='' if small else f'part{self.count:05d}_'
        self.count+=1
        rgb,gray,labels,inputs,areas=zip(*self.items)
        for key,data in zip(KEYS[:3],(rgb,gray,labels)):
            self.write(prefix+key,np.stack(data))
        self.write(prefix+'inputs',np.frombuffer(b''.join(inputs),dtype=np.uint8).reshape(len(gray),-1))
        self.write(prefix+'areas',np.array(areas,dtype='<U24'))
        self.items.clear()
    def close(self,info=None):
        if self.z is None and not self.items:return
        small=not self.count
        self.flush(small)
        shape=[1,self.stride] if small else [2,self.stride,self.count]
        self.write('schema',np.array(shape,dtype=np.int32))
        if info is not None:
            self.write('import_info',np.array(json.dumps(info,ensure_ascii=False,allow_nan=False)))
        self.z.close();self.z=None
        os.replace(self.temp,self.path)
    def abort(self):
        if self.z is not None:self.z.close();self.z=None
        if self.temp.is_file():self.temp.unlink()

def import_info(path):
    with np.load(path,allow_pickle=False) as data:
        if 'import_info' not in data.files:return None
        info=json.loads(str(data['import_info'].item()))
        return info if isinstance(info,dict) else None

def chunks(path,report=False):
    with np.load(path,allow_pickle=False) as data:
        schema=data['schema']
        if schema.shape==(2,) and schema[0]==1:names=['']
        elif schema.shape==(3,) and schema[0]==2 and 0<schema[2]<100000:
            names=(f'part{i:05d}_' for i in range(schema[2]))
        else:raise ValueError('Unknown replay schema')
        if report and schema[1]!=1:print('Subsampled: temporal decisions are not equivalent to full-rate execution.')
        for name in names:
            yield tuple(data[name+key] for key in KEYS)

