"""C99 shared library adapter. Editable files stay outside generated models and reports."""
from pathlib import Path
import ctypes as C
import os, shutil, subprocess, time, sys, argparse, hashlib, re
import numpy as np
from engine import WIDTH,HEIGHT,Drive,HERE
SRC=HERE/'controller'
LAB=HERE.parent/'vision_lab'
BUILD=HERE/'build'
SUFFIX='.dll' if os.name=='nt' else '.dylib' if sys.platform=='darwin' else '.so'

class Inputs(C.Structure):
    _fields_=[(i,C.c_uint32) for i in ('frame_id','capture_us','now_us')]+[
       (i,C.c_float) for i in ('dt','left_mps','right_mps','gyro_x','gyro_y','gyro_z','accel_x','accel_y','accel_z','steer_rad')]+[
       ('beacon_valid',C.c_int32),('beacon_rad',C.c_float)]
class Vision(C.Structure):
    _fields_=[(i,C.c_int32) for i in ('valid','look_y','flags','threshold')]+[
       ('error_px',C.c_float),('confidence',C.c_float)]+[
       (i,C.c_int16*HEIGHT) for i in ('left','right','mid2')]
class Output(C.Structure):
    _fields_=[('speed_mps',C.c_float),('steer_rad',C.c_float),('stop',C.c_int32)]

def compile_c(source='user.c',extra=(),force=False,cc=None):
    files=[Path(source),*map(Path,extra)]
    files=[p.resolve() if p.is_file() else (SRC/p).resolve() for p in files]
    for p in files:
        if not p.is_file():raise FileNotFoundError(p)
    BUILD.mkdir(exist_ok=True)
    inc=[SRC,LAB]+[p.parent for p in files]
    sources=[SRC/'bridge.c',LAB/'vision.c',*files]
    headers=sorted(set(f for p in inc for f in p.glob('*.h')))
    key=hashlib.sha256(b'C99/O2 SC_DESKTOP=1')
    # The controlled variants include the pilot translation unit after defining
    # one parameter. Follow quoted local includes so edits always invalidate the cache.
    deps=set()
    def add_file(p):
        p=p.resolve()
        if p in deps:return
        deps.add(p)
        raw=p.read_bytes()
        key.update(str(p).encode());key.update(raw)
        for local in re.findall(rb'^\s*#\s*include\s*"([^"\r\n]+)"',raw,re.M):
            name=local.decode('utf-8',errors='replace')
            if Path(name).is_absolute():continue
            for base in (p.parent,*inc):
                path=base/name
                if path.is_file():
                    add_file(path);break
    for p in sources+headers:add_file(p)
    out=BUILD/('controller_'+key.hexdigest()[:12]+SUFFIX)
    if not force and out.is_file():return out
    compiler=cc or os.environ.get('CC') or shutil.which('gcc') or shutil.which('clang')
    if not compiler:raise RuntimeError("No C99 compiler found. Put gcc or clang on PATH.")
    def rel(f):
        try:return os.path.relpath(f,HERE)
        except ValueError:return str(f)
    opt=['-std=c99','-O2','-Wall','-Wextra','-Wpedantic','-DSC_DESKTOP=1']
    opt+=['-shared','-static-libgcc'] if os.name=='nt' else ['-fPIC','-shared']
    tmp=out.with_name('tmp_'+str(os.getpid())+SUFFIX)
    command=[compiler,*opt,*['-I'+rel(d) for d in dict.fromkeys(inc)],*map(rel,sources),'-lm','-o',rel(tmp)]
    subprocess.run(command,check=True,cwd=HERE)
    os.replace(tmp,out)
    return out

class Controller:
    def __init__(self,source='user.c',extra=(),lib=None):
        self.file=Path(lib).resolve() if lib else compile_c(source,extra)
        self.dll=C.CDLL(str(self.file))
        self.dll.sc_abi.argtypes=[C.c_int];self.dll.sc_abi.restype=C.c_int
        self.dll.sc_start.argtypes=[];self.dll.sc_start.restype=None
        sizes=[self.dll.sc_abi(i) for i in range(4)]
        if sizes!=[1,C.sizeof(Inputs),C.sizeof(Vision),C.sizeof(Output)]:
            raise ValueError('smartcar.h ABI mismatch: '+repr(sizes))
        self.dll.sc_step.argtypes=[C.c_void_p,C.c_void_p,C.POINTER(Inputs),C.POINTER(Vision),C.POINTER(Output)]
        self.dll.sc_step.restype=None
        # Optional diagnostics read after sc_step. No extra vehicle inputs.
        self.traces=[]
        for func,fields in (
         ('qjty_return_trace_v1',('imu_offset_dps','imu_yaw_rad','inertial_y_m','portal_spacing_m',
              'end_m','end_hits','return_dx_m','return_dy_m','pilot_mode')),
         ('qjty_grade_trace_v1',('nose_deg','slope_mode','far_valid','far_error_px')),
         ('qjty_home_trace_v1',('home_active','home_rows','home_y_m','home_angle_deg','home_near_m'))):
            debug=getattr(self.dll,func,None)
            if debug is not None:
                debug.argtypes=[C.POINTER(C.c_float),C.c_int]
                debug.restype=C.c_int
                self.traces.append((debug,fields))
        self.reset()
    def return_trace(self):
        out={}
        for debug,fields in self.traces:
            buf=(C.c_float*len(fields))()
            if debug(buf,len(buf))!=len(fields):raise ValueError('diagnostic ABI mismatch')
            out.update({key:round(value,6) for key,value in zip(fields,buf)})
        if 'far_valid' in out and not out['far_valid']:out['far_error_px']=None
        if 'home_rows' in out and not out['home_rows']:
            for k in ('home_y_m','home_angle_deg','home_near_m'):out[k]=None
        return out
    def reset(self):
        self.dll.sc_start()
    def step(self,gray,rgb,incoming):
        if not (gray.dtype==rgb.dtype==np.uint8 and gray.flags['C_CONTIGUOUS'] and rgb.flags['C_CONTIGUOUS'] and
                gray.shape==(HEIGHT,WIDTH) and rgb.shape==(HEIGHT,WIDTH,3)):
            raise ValueError('Expected contiguous 188x120 uint8 gray and RGB')
        v=Vision();d=Output()
        tick=time.perf_counter_ns()
        self.dll.sc_step(gray.ctypes.data,rgb.ctypes.data,C.byref(incoming),C.byref(v),C.byref(d))
        cost=(time.perf_counter_ns()-tick)/1000.
        if not 0<=v.look_y<HEIGHT:raise ValueError('look_y outside the frame')
        if not np.isfinite([v.error_px,v.confidence,d.speed_mps,d.steer_rad]).all():raise ValueError('Controller returned NaN/Inf')
        return v,Drive(d.speed_mps,d.steer_rad,bool(d.stop)),cost

def pack(fid,capture,now,dt,sensors):
    return Inputs(frame_id=fid,capture_us=round(capture*1e6),now_us=round(now*1e6),dt=dt,**sensors)
if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--source',default='user.c')
    parser.add_argument('--extra',action='append',default=[])
    parser.add_argument('--cc')
    args=parser.parse_args()
    print(compile_c(args.source,args.extra,True,args.cc))
