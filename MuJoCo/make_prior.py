"""Export ONE surveyed course to C for an optional, map-assisted example.

Build time only. No current car position, run logs, actuator commands, target
image masks or simulator sensor values are put into the table.
"""
import numpy as np
from track import Track,Config,HERE,config_for
def write_course(t,dest):
    n=round(t.length/.025)
    step=t.length/n
    data=np.asarray([t.point(float(u)*step) for u in range(n)])
    mm=np.rint(data*1000).astype(int)
    body='\n'.join('    '+','.join('{%d,%d}'%(x,y) for x,y in mm[i:i+8])+',' for i in range(0,n,8))
    text='/* Pre-surveyed standard course only. (x,y) in mm, entry at [0]. */\n'
    text+=f'#define NPTS {n}\n#define GRID {step:.11f}f\n#define TOTAL {t.length:.10f}f\n'
    text+=f'#define PVC_END {t.road_length:.9f}f\n#define START_X {t.garage[0]:.5f}f\n'
    text+=f'#define STRIPE_X {t.stripe_x:.5f}f\n#define HALF_ROAD {t.width/2:.5f}f\n'
    text+='static const int16_t map_mm[NPTS][2] = {\n'+body+'\n};\n'
    dest.write_text(text,encoding='utf8')
if __name__=='__main__':
    write_course(Track(config_for('standard')),HERE/'controller/standard_map.h')

