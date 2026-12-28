"""Render paired physical clearance tests. Run in the project environment."""
from dataclasses import replace
from PIL import Image,ImageDraw
import mujoco as mj
from engine import Vehicle,Drive
from track import HERE,config_for
from dimensions import measure_chassis
from panel import font
from measure import write_json

def test(height,pitch,fovy):
    cfg=replace(config_for('standard'),height=height,pitch=pitch,fovy=fovy)
    with Vehicle(config=cfg,gate_mm=270) as v:
        v.reset(s=-.55)
        shot=None
        for step in range(2300):
            v.advance(Drive(.21,0),1)
            if shot is None and (v.contacts or v.xy[0]>=-.096):
                cam=mj.MjvCamera();mj.mjv_defaultCamera(cam)
                cam.lookat[:]=(-.024,0,.162)
                cam.distance=.61;cam.azimuth=54;cam.elevation=-21
                shot=Image.fromarray(v.render(cam,864,638))
                shot_x=float(v.xy[0])
            if v.contacts:break
        pairs=[[v.m.geom(a).name,v.m.geom(b).name] for a,b in v.d.contact.geom
               if 'gate_bar' in (v.m.geom(a).name,v.m.geom(b).name)]
        spec=measure_chassis(v.m)
        assert spec['ok'] and shot is not None
        if height>.27:assert pairs and v.xy[0]<0
        else:assert not v.contacts and not v.missing_steps and v.xy[0]>.3
        return shot,dict(height_mm=round(1000*height),pitch=pitch,fovy=fovy,
                         chassis_mm=spec['neutral_lwh_mm'],picture_x_m=shot_x,
                         gate_contacts=pairs,steps=step+1,final_x_m=float(v.xy[0]),
                         missing_steps=v.missing_steps)

def main():
    out=HERE/'reports'/'media';out.mkdir(parents=True,exist_ok=True)
    im=Image.new('RGB',(1800,1020),'#F0F6F3');d=ImageDraw.Draw(im)
    ink='#0B342E';gray='#4A6660';warn='#AA4117';green='#036B52'
    def text(x,y,s,n,color=ink,b=False):
        d.text((x,y),s,font=font(n,b),anchor='lm',fill=color)
    text(30,48,'同一扇 270 mm 小门，改变相机支架高度',39,ink,True)
    text(30,104,'标准场入口 1    /    直行目标 0.21 m/s    /    后轴距门约 96 mm 时，从相同角度拍摄',27,gray)
    rows=[]
    for i,setup in enumerate(((.29,29,61),(.225,26,68))):
        x=26+884*i
        frame,r=test(*setup);rows.append(r)
        im.paste(frame,(x,146))
        text(x+4,841,'镜头中心 {} mm     整车高 {:.1f} mm'.format(r['height_mm'],r['chassis_mm'][2]),33,ink,True)
        text(x+4,902,'镜头与横梁接触，停止试验' if not i else '整车通过，三轮保持接地',31,warn if not i else green,True)
    text(30,973,'整车高度按静态几何测量。右侧俯角 26°，垂直视场 68°。两车都用后轮驱动，方向保持回正。',25,gray)
    im.save(out/'小门与相机高度.png')
    write_json(out/'gate_clearance.json',dict(aperture_mm=270,sill_mm=3,speed_mps=.21,runs=rows))
    print(rows)
if __name__=='__main__':main()

