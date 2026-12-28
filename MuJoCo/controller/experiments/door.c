/* 入口放有浅色立柱与低门槛时的训练版。没有门的练习优先用 terrain.c。
 * 输入仍然是图像、编码器和 IMU。没有读取门宽、信标方位、场地或车身坐标。 */
#define PV_DOOR 1
#include "terrain.c"

/* 蓝布之间的第一条亮带可能只是立柱。跳过很窄且未碰到图像边界的
 * 片段，再比较本车道和邻道。几何门限与原先的短断口判断保持一致。 */
static float behind_post(void)
{
    float sum=0,lo=10.f,hi=-10.f;
    int votes=0;
    for(int row=24;row<=33;row++){
        const uint8_t *line=pavement[row];
        int l,r;
        if(!scan_one_row(line,94,0,&l,&r))continue;
        float scale=metres[row],width=(r-l+1)*scale;
        if(width<.36f||width>.56f)continue;
        for(int s=-1;s<=1;s+=2){
            int k=s<0?l-1:r+1;
            for(int wait=0;wait<3;wait++){
                while(k>=0 && k<SC_W && !line[k])k+=s;
                int a,b;
                if(!scan_one_row(line,k,0,&a,&b) || a<2 || b>=SC_W-2)break;
                float span=(b-a+1)*scale;
                k=s<0?a-1:b+1;
                if(span<.10f)continue;
                float distance=.5f*(l+r-a-b)*scale;
                if(fabsf(span-width)<.070f && fabsf(distance)>.63f && fabsf(distance)<.99f){
                    sum+=distance;votes++;
                    lo=fminf(lo,distance);hi=fmaxf(hi,distance);
                }
                break;
            }
        }
    }
    return votes>=4 && hi-lo<.09f?sum/votes:0;
}

static void cross_sill(const SCInput *s,SCDrive *u)
{
    /* 在图像量出的入口附近限制轮速，避免过门槛时轮子跳离地面。
     * 通过入口白带之后自然恢复普通加速。仍然使用原来的停车保护。 */
    float dx=tr.pos.x-tr.entry_x;
    int at_mouth=tr.entry_n>=4 && fabsf(tr.pos.y)<.22f &&
                 cosf(p.yaw)>.92f && dx>-.56f && dx<.26f;
    if(p.mode!=START && p.mode!=REACQUIRE && !at_mouth)return;
    float limit=fmaxf(.21f,cal.command-1.40f*s->dt);
    if(u->speed_mps>limit){
        p.speed_target=z.last_cmd=u->speed_mps=limit;
    }
}
