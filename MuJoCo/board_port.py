"""Desktop / ARM instruction tests of the C port. Neither build is flashable firmware."""
from pathlib import Path
import ctypes as C
import math, os, re, shutil, subprocess, sys, time
import numpy as np
from interface import Inputs, Vision, Output, Controller, SRC, LAB, HERE, BUILD, SUFFIX
from engine import Drive

OUT=BUILD/'transfer'
EMU_DIR=BUILD/'arm_python'
ENTRY='board_gray.c'
SPORT='race_gray.c'
FIELD='field_gray.c'
PCB='pcb_gray.c'
EXPLORE='explore_gray.c'
PACE='pace_gray.c'
class Cal(C.Structure):
    _fields_=[(n,C.c_float) for n in ('wheelbase_m','rear_track_m','left_rad','right_rad','wheel_limit_mps')]+[
        (n,C.c_uint32) for n in ('left_us','center_us','right_us')]
class Target(C.Structure):
    _fields_=[(n,C.c_float) for n in ('left_mps','right_mps','steer_rad')]+[
        (n,C.c_uint32) for n in ('servo_us','brake','limited')]
class Result(C.Structure):
    _fields_=[('vision',Vision),('request',Output),('target',Target),('fault',C.c_uint32)]
def test_cal():
    """Synthetic forward-kinematics fixture. Do not transfer the pulse limits to a real servo."""
    return Cal(.164,.162,.59,.59,1.2,1900,1500,1100)
def sources(name=ENTRY,extra=()):
    files=[SRC/'port'/'board.c',LAB/'vision.c']
    for p in [name,*extra]:
        p=Path(p)
        files.append((p if p.is_file() else SRC/p).resolve())
    for p in files:
        if not p.is_file():raise FileNotFoundError(p)
    files.extend([SRC/'port'/'speed_pid.c',SRC/'port'/'drive_voltage.c'])
    return files
def build(arm=False,name=ENTRY,extra=(),gray=None,defines=(),dest=None):
    cc=shutil.which('arm-none-eabi-gcc' if arm else 'gcc')
    if not cc:raise RuntimeError('需要在 PATH 中提供 '+('arm-none-eabi-gcc' if arm else 'gcc'))
    files=sources(name,extra)
    sport=files[2] in tuple((SRC/x).resolve() for x in (SPORT,FIELD,PCB,EXPLORE,PACE))
    if gray is None:gray=files[2]==(SRC/ENTRY).resolve() or sport
    opt=['-std=c99','-O2','-Wall','-Wextra','-Wpedantic','-ffp-contract=off','-fno-math-errno']
    if gray:opt.append('-DQJ_GRAY_ONLY=1')
    if sport:opt.append('-DQJ_SPORT_SIM=1')
    if any(not re.fullmatch(r'[A-Za-z0-9_]+=[-+.0-9ef]+',d) for d in defines):raise ValueError('Numeric -D only')
    opt+=['-D'+d for d in defines]
    dest=Path(dest or OUT)
    dest.mkdir(exist_ok=True,parents=True)
    if arm:
        opt+=['-mcpu=cortex-m7','-mthumb','-mfpu=fpv5-sp-d16','-mfloat-abi=hard','-fdata-sections','-ffunction-sections']
        roots=['qj_speed_step','qj_speed_init','qj_begin','qj_disarm','qj_expired','qj_mps','qj_rad_s']
        roots.append('qj_voltage')
        if files[2]==(SRC/ENTRY).resolve() or sport:roots+=['qj_line_probe']
        end=['-nostdlib','-T','controller/port/test_only.ld','-Wl,--gc-sections',
             *['-Wl,-u,'+s for s in roots],'-Wl,--start-group','-lm','-lc_nano','-lgcc','-Wl,--end-group']
        target=dest/'instruction_test.elf'
    else:
        opt+=['-shared','-static-libgcc','-Wl,--export-all-symbols'] if os.name=='nt' else ['-fPIC','-shared']
        end=['-lm']
        target=dest/('native_'+str(os.getpid())+'_'+str(time.time_ns())+SUFFIX)
    def rel(p):
        try:return os.path.relpath(p,HERE)
        except ValueError:return str(p)
    cmd=[cc,*opt,'-Icontroller','-I../vision_lab',*[rel(f) for f in files],*end,'-o',rel(target)]
    subprocess.run(cmd,cwd=HERE,check=True)
    if arm:
        subprocess.run(['arm-none-eabi-size',rel(target)],cwd=HERE,check=True)
    return target.resolve()
def clean_input(s):
    # No steering angle sensor assumed. No optional ideal beacon.
    raw=Inputs.from_buffer_copy(bytes(s))
    raw.beacon_valid=0;raw.beacon_rad=raw.steer_rad=0
    return raw
def check_frame(gray,rgb=None):
    if gray.dtype!=np.uint8 or gray.shape!=(120,188) or not gray.flags.c_contiguous:raise ValueError('Gray8 120 x 188 contiguous')
    if rgb is not None and (rgb.dtype!=np.uint8 or rgb.shape!=(120,188,3) or not rgb.flags.c_contiguous):
        raise ValueError('RGB888 120 x 188 x 3 contiguous')
class Port:
    def reset(self,cal=None):
        self.cal=cal or test_cal()
        self.last=Result()
        self.faults=[]
        rc=self.begin(self.cal)
        if rc:raise ValueError(f'Port calibration refused: {rc}')
    def step(self,g,rgb,s):
        check_frame(g,rgb)
        tic=time.perf_counter_ns()
        self.last=b=self.invoke(g,rgb,clean_input(s))
        if b.fault and not self.faults:self.faults.append((int(s.now_us),int(b.fault)))
        cost=(time.perf_counter_ns()-tic)/1000.
        return b.vision,Drive(b.request.speed_mps,b.request.steer_rad,bool(b.request.stop)),cost
    def return_trace(self):return {}
class NativePort(Port):
    def __init__(self,file=None,cal=None,gray=True):
        self.gray=gray;self.file=file or build()
        self.dll=lib=C.CDLL(str(self.file))
        lib.qj_begin.argtypes=[C.POINTER(Cal)];lib.qj_begin.restype=C.c_uint32
        lib.qj_step.argtypes=[C.c_void_p,C.c_void_p,C.POINTER(Inputs),C.POINTER(Result)]
        lib.qj_step.restype=C.c_uint32
        lib.qj_disarm.argtypes=[];lib.qj_disarm.restype=None
        lib.qj_mix.argtypes=[C.POINTER(Cal),C.POINTER(Output),C.POINTER(Target)]
        lib.qj_mix.restype=C.c_uint32
        if hasattr(lib,'qj_line_probe'):
            lib.qj_line_probe.argtypes=[C.c_void_p,C.POINTER(Vision)];lib.qj_line_probe.restype=None
        self.reset(cal)
    def begin(self,cal):return self.dll.qj_begin(C.byref(cal))
    def invoke(self,g,rgb,s):
        r=Result()
        rc=self.dll.qj_step(g.ctypes.data if g is not None else None,
                            None if self.gray or rgb is None else rgb.ctypes.data,C.byref(s),C.byref(r))
        if r.fault!=rc:raise RuntimeError('bad QJResult layout')
        return r
    def probe(self,g):
        check_frame(g)
        v=Vision()
        self.dll.qj_line_probe(g.ctypes.data,C.byref(v))
        return v

class ArmPort(Port):
    """Invoke an ordinary compiled Thumb function with r0..r3, LR, SP. No board peripherals."""
    ROM=0x08000000;RAM=0x20000000;MAIL=0x20040000
    RET=0x080fffc0;STACK=0x20080000
    def __init__(self,file=None,cal=None,gray=True):
        if str(EMU_DIR) not in sys.path:sys.path.insert(0,str(EMU_DIR))
        import unicorn as uc
        from unicorn import arm_const as reg
        from elftools.elf.elffile import ELFFile
        self.file=file or build(True)
        self.gray=gray;self.reg=reg
        self.machine=m=uc.Uc(uc.UC_ARCH_ARM,uc.UC_MODE_THUMB|uc.UC_MODE_MCLASS)
        m.ctl_set_cpu_model(reg.UC_CPU_ARM_CORTEX_M7)
        m.mem_map(self.ROM,0x100000,uc.UC_PROT_READ|uc.UC_PROT_EXEC)
        m.mem_map(self.RAM,0x40000,uc.UC_PROT_READ|uc.UC_PROT_WRITE)
        m.mem_map(self.MAIL,0x20000,uc.UC_PROT_READ|uc.UC_PROT_WRITE)
        m.mem_map(self.STACK-0x10000,0x10000,uc.UC_PROT_READ|uc.UC_PROT_WRITE)
        with self.file.open('rb') as fh:
            elf=ELFFile(fh)
            self.addr={s.name:int(s['st_value']) for s in elf.get_section_by_name('.symtab').iter_symbols()}
            self.sections={s.name:int(s['sh_size']) for s in elf.iter_sections() if s['sh_flags']&2}
            for seg in elf.iter_segments():
                if seg['p_type']=='PT_LOAD' and seg['p_filesz']:m.mem_write(seg['p_vaddr'],seg.data())
        m.reg_write(reg.UC_ARM_REG_C1_C0_2,0xf00000)
        m.reg_write(reg.UC_ARM_REG_FPEXC,0x40000000)
        self.g=self.MAIL;self.rgb=self.g+0x6000;self.io=self.MAIL+0x1c000;self.out=self.io+256
        self.reset(cal)
    def call(self,fn,*args):
        m=self.machine;r=self.reg
        for i,x in enumerate(args):m.reg_write(r.UC_ARM_REG_R0+i,x)
        m.reg_write(r.UC_ARM_REG_SP,self.STACK)
        m.reg_write(r.UC_ARM_REG_LR,self.RET+1)
        try:m.emu_start(self.addr[fn]|1,self.RET,timeout=2_000_000)
        except Exception as e:raise RuntimeError(f'{fn} failed at {m.reg_read(r.UC_ARM_REG_PC):#x}: {e}') from e
        if m.reg_read(r.UC_ARM_REG_PC)!=self.RET or m.reg_read(r.UC_ARM_REG_SP)!=self.STACK:
            raise RuntimeError(fn+' failed to return with balanced stack')
        return m.reg_read(r.UC_ARM_REG_R0)
    def begin(self,cal):
        self.machine.mem_write(self.io,bytes(cal))
        return self.call('qj_begin',self.io)
    def invoke(self,g,rgb,s):
        m=self.machine
        if g is not None:m.mem_write(self.g,g.tobytes())
        if not self.gray and rgb is not None:m.mem_write(self.rgb,rgb.tobytes())
        m.mem_write(self.io,bytes(s))
        rc=self.call('qj_step',self.g if g is not None else 0,0 if self.gray or rgb is None else self.rgb,self.io,self.out)
        out=Result.from_buffer_copy(m.mem_read(self.out,C.sizeof(Result)))
        if out.fault!=rc:raise RuntimeError('bad ARM QJResult layout')
        return out
    def probe(self,g):
        check_frame(g)
        self.machine.mem_write(self.g,g.tobytes())
        self.call('qj_line_probe',self.g,self.out)
        return Vision.from_buffer_copy(self.machine.mem_read(self.out,C.sizeof(Vision)))

