"""Create an offline diagnostic page for one simulator run or C replay.
No server, network request or relative script loading is needed.
"""
import csv,json,argparse
from pathlib import Path
from panel import areas,modes,pilot_stage,PILOTS

UI=Path(__file__).resolve().parent/'ui'
COLUMNS=('now_us','frame_id','area','valid','confidence','error_px','target_px','residual_px',
         'age_ms','look','threshold','left','right','flags','request_mps','request_rad','request_stop',
         'command_mps','command_rad','speed_mps','steer_deg','lateral_mm','ref_dist_mm','pitch_deg',
         'left_mps','right_mps','yaw_rate','imu_offset_dps','inertial_y_m','portal_spacing_m',
         'end_m','end_hits','return_dx_m','return_dy_m','pilot_mode',
         'nose_deg','slope_mode','far_valid','far_error_px',
         'home_active','home_rows','home_y_m','home_angle_deg','home_near_m')
def report(directory,result=None,records=None):
    folder=Path(directory)
    if result is None:result=json.loads((folder/'summary.json').read_text('utf8'))
    replay=result.get('kind')=='replay_only'
    table='predictions.csv' if replay else 'telemetry.csv'
    if records is None:
        with (folder/table).open(encoding='utf-8-sig') as f:records=list(csv.DictReader(f))
    if not records:return
    def number(v,field):
        if v is None or v=='':return None
        if field=='area':return v
        return int(float(v)) if field in ('now_us','frame_id','flags','valid','request_stop','left','right','look','threshold') else round(float(v),5)
    # Cap the embedded file on very long captures. The CSV always has every sample.
    stride=max(1,(len(records)+49999)//50000)
    ids=list(range(0,len(records),stride))
    if ids[-1]!=len(records)-1:ids.append(len(records)-1)
    fields=[c for c in COLUMNS if c in records[0]]
    if 'home_active' in fields and not replay:fields.append('y_m')
    arrays={k:[number(records[i].get(k),k) for i in ids] for k in fields}
    # Keep embedded time monotonic across uint32 timer wraps. The original CSV
    # and the C inputs remain unmodified. Use the control sample's ID for snaps.
    timestamps={}
    if replay:
        prev=None;epoch=0
        for r in records:
            t=int(r['now_us'])
            if prev is not None and prev-t>2**31:epoch+=2**32
            if epoch:timestamps[(int(r['frame_id']),t)]=epoch+t
            prev=t
        if timestamps:
            arrays['now_us']=[timestamps.get((k,t),t) for k,t in zip(arrays['frame_id'],arrays['now_us'])]
    snaps=[]
    for stem in result.get('snapshots',[]):
        frame=folder/'frames'/stem
        if not frame.with_suffix('.json').is_file():continue
        row=json.loads(frame.with_suffix('.json').read_text('utf8'))
        time=timestamps.get((row['frame_id'],row['now_us']),row['now_us'])
        snaps.append([stem,time,areas.get(row['area'],row['area'])])
    data=dict(arr=arrays,summary=result,area=areas,mode=modes,snaps=snaps,table=table,stride=stride,
              stages={str(k):pilot_stage(k) for k in set(arrays['flags'])} if result.get('source') in PILOTS else {},
              has_marks=(folder/'marked.png').is_file(),has_labels=(folder/'labels.csv').is_file(),
              has_video=(folder/'drive.mp4').is_file() and result.get('run',{}).get('video',False),
              has_npz=(folder/'replay.npz').is_file() and (result.get('run',{}).get('save_every',0)>0 or
                         (result.get('imported') and result.get('data')=='replay.npz')))
    raw=json.dumps(data,ensure_ascii=False,allow_nan=False,separators=(',',':')).replace('<','\\u003c')
    template=(UI/'review.tpl').read_text('utf8')
    text=template.replace('/*THEME*/',(UI/'theme.css').read_text('utf8')).replace('/*CODE*/',(UI/'review.js').read_text('utf8'))
    (folder/'index.html').write_text(text.replace('/*DATA*/',raw),'utf8')
if __name__=='__main__':
    p=argparse.ArgumentParser(description='Generate offline views for existing results')
    p.add_argument('folders',type=Path,nargs='+')
    for f in p.parse_args().folders:
        report(f);print(f/'index.html')

