"""Configure a new run without modifying the reference or a previous result."""
from pathlib import Path
from math import isfinite
from power_board import load_board
from measure import write_json

def numbers(label,default,lo,hi):
    text=input(f'{label}  [{" ".join(f"{v:g}" for v in default)}]  ').strip()
    values=[float(x) for x in text.replace('，',' ').replace(',',' ').split()] if text else list(default)
    if len(values)==1 and len(default)==2:values=values*2
    if len(values)!=len(default) or any(not isfinite(v) or v<lo or v>hi for v in values):
        raise ValueError(f'{label}，此处的实验范围为 {lo:g} 到 {hi:g}')
    return values
def choose(folder,interactive):
    if interactive:
        cfg=load_board();cfg['label']='本次手动设置的 2S 参考电路'
        b=cfg['battery'];p=cfg['pcb'];h=cfg['harness']
        print('  回车沿用方括号里的参数。两组数可用空格隔开，只写一个数会同时应用到两项。')
        b['start_soc']=[x/100 for x in numbers('两节初始电量 %',[x*100 for x in b['start_soc']],6,100)]
        b['capacity_mah']=numbers('两节容量 mAh',b['capacity_mah'],400,20000)
        b['r0_mohm']=numbers('两节直流内阻 mΩ',b['r0_mohm'],1,65)
        h['connector_pair_mohm'],=numbers('连接器回路电阻 mΩ',[h['connector_pair_mohm']],.1,60)
        p['copper_um'],=numbers('铜厚 μm',[p['copper_um']],17,140)
        traces=[p['paths'][k] for k in ('main_pos','main_gnd')]
        widths=numbers('主正与主地铜箔宽 mm',[a['width_mm'] for a in traces],.5,30)
        for a,width in zip(traces,widths):a['width_mm']=width
        p['bulk_uf'],=numbers('主电容总容量 μF',[p['bulk_uf']],50,10000)
        p['bulk_esr_mohm'],=numbers('主电容 ESR mΩ',[p['bulk_esr_mohm']],.1,200)
        cfg['ambient_c'],=numbers('环境温度 °C',[cfg['ambient_c']],-10,60)
        folder=Path(folder);folder.mkdir(parents=True,exist_ok=True)
        file=folder/'input_circuit.json'
        if file.exists():raise FileExistsError(file)
        write_json(file,cfg)
    else:
        path=input('粘贴自己的 2S JSON 路径，回车返回  ').strip().strip('"')
        if not path:return None
        file=Path(path).expanduser().resolve()
    load_board(file)
    options=['--circuit',str(file)]
    from spice_check import binary
    try:binary()
    except FileNotFoundError:print('  未安装 ngspice，本次只做 2 ms 联合仿真。')
    else:
        if input('  追加开关纹波测试？回车运行，输入 N 跳过  ').strip().lower()!='n':options+=['--spice']
    return options

