/* 只在已知直道里重估车身相对中心线的位置。左右同时可见才更新。
 * 单边红砖占掉路宽的一部分，不能拿剩余宽度中点修正车辆。
 * 用多个横截面拟合地面直线，并给相机延迟作一阶补偿。 */
static void sport_localize(const SCInput *in,SCVision *v)
{
    if(p.mode!=TRACK_ROAD || !p.fresh || !z.visits || z.visits>=Z_PASSES)return;
    float ds=p.path-z.line_s;
    int after_stripe=ds>-.64f && ds<.33f;
    int near_brick=ds>2.39f && ds<5.90f;
    if(!after_stripe && !near_brick)return;
    float sx=0,sy=0,sxx=0,syy=0,sxy=0,lo=2.f,hi=0.f;
    int n=0;
    for(int row=PV_FIRST;row<=PV_LAST;row++){
        if(v->left[row]<0 || v->right[row]<0 || v->mid2[row]<0)continue;
        float x=forward_x[row];
        float width=(v->right[row]-v->left[row]+1)*metres[row];
        if(x<.305f || x>.77f || width<.426f || width>.498f)continue;
        float y=lateral_y(.5f*v->mid2[row],row);
        if(fabsf(y)>.092f)continue;
        sx+=x;sy+=y;sxx+=x*x;syy+=y*y;sxy+=x*y;n++;
        lo=fminf(lo,x);hi=fmaxf(hi,x);
    }
    if(n<9 || hi-lo<.092f)return;
    float den=sxx-sx*sx/n;
    if(den<.008f)return;
    float k=(sxy-sx*sy/n)/den,b=(sy-k*sx)/n;
    float mse=(syy-sy*sy/n-k*k*den)/n;
    if(fabsf(k)>.16f || fabsf(b)>.085f || mse>square_p(.0038f))return;
    float age=(uint32_t)(in->now_us-in->capture_us)*1.e-6f;
    float yaw=-atanf(k);
    float lateral=-b*cosf(yaw)+p.last_speed*age*sinf(yaw);
    yaw+=in->gyro_z*age;
    float g=after_stripe?.22f:.095f;
    tr.pos.y+=g*(lateral-tr.pos.y);
    p.yaw+=g*wrap_p(yaw-p.yaw);
    if(after_stripe)p.lock=p.yaw-wrap_p(p.yaw);
    v->flags|=1<<27;
}

