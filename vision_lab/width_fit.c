#include "width_fit.h"

static float mag(float x){return x<0?-x:x;}
static float median(float *v,int n)
{
    /* 帧外标定，数据不到 300 个。原地排序避免依赖标准库。 */
    for(int i=1;i<n;i++){
        int j=i;
        float x=v[i];
        while(j && v[j-1]>x){v[j]=v[j-1];--j;}
        v[j]=x;
    }
    return .5f*(v[(n-1)/2]+v[n/2]);
}

enum WidthStatus estimate_width(const uint8_t *g,WidthFit *f)
{
    enum { STEP=4, BINS=(BOTTOM-TOP)/STEP+1, PAIRS=BINS*(BINS-1)/2 };
    int width[H],mid[H];
    float pool[(int)PAIRS>(int)H?PAIRS:H];
    f->count=f->far_px=f->near_px=f->uncapped_near_px=0;
    f->mid_x2=f->drift_x2=f->median_error_mpx=0;
    f->first=f->last=-1;
    f->threshold=otsu(g,TOP,BOTTOM);
    if(f->threshold<0)return WF_LOW_CONTRAST;
    for(int y=TOP;y<=BOTTOM;++y){
        int l,r;
        width[y]=0;
        if(!scan_one_row(g+y*W,W/2,f->threshold,&l,&r))continue;
        if(l<=0 || r>=W-1 || r-l+1<10)continue;
        width[y]=r-l+1;
        mid[y]=l+r;
    }
    /* 每四行抽一行，取跨越至少 20 行的点对斜率中位数。
     * 宽度随行号近似线性，路沿被截断的行不参与拟合。 */
    int n=0;
    for(int a=TOP;a<=BOTTOM;a+=STEP)if(width[a])
        for(int b=a+20;b<=BOTTOM;b+=STEP)if(width[b])
            pool[n++]=(float)(width[b]-width[a])/(b-a);
    if(n<12)return WF_TOO_FEW;
    float slope=median(pool,n);
    n=0;
    for(int y=TOP;y<=BOTTOM;y++)if(width[y])pool[n++]=width[y]-slope*(y-TOP);
    float intercept=median(pool,n);
    float sx=0,sy=0,sxx=0,sxy=0,sm=0,sxm=0;
    for(int y=TOP;y<=BOTTOM;y++){
        if(!width[y])continue;
        float x=(float)(y-TOP);
        if(mag(width[y]-intercept-slope*x)>4.f){width[y]=0;continue;}
        if(f->first<0)f->first=y;
        f->last=y;
        sx+=x;sy+=width[y];sxx+=x*x;sxy+=x*width[y];sm+=mid[y];sxm+=x*mid[y];
        pool[f->count++]=(float)mid[y];
    }
    if(f->count<36 || f->last-f->first<48 || f->first>TOP+16 || f->last<BOTTOM-22)
        return WF_TOO_FEW;
    if(10*f->count<9*(f->last-f->first+1))return WF_BAD_FIT;
    n=f->count;
    f->mid_x2=(int)(median(pool,n)+.5f);
    float den=n*sxx-sx*sx;
    if(den<=0)return WF_BAD_FIT;
    /* 用通过检查的行重新做最小二乘。监看中线漂移，避免在歪放的车上做标定。 */
    slope=(n*sxy-sx*sy)/den;
    intercept=(sy-slope*sx)/n;
    float rate=(n*sxm-sx*sm)/den;
    f->drift_x2=(int)(mag(rate)*(f->last-f->first)+.5f);
    n=0;
    int crooked=0;
    for(int y=TOP;y<=BOTTOM;y++)if(width[y]){
        float residual=width[y]-(intercept+slope*(y-TOP));
        pool[n++]=mag(residual);
        if(mag(mid[y]-f->mid_x2)>6.f)crooked++;
    }
    f->median_error_mpx=(int)(1000.f*median(pool,n)+.5f);
    if(f->median_error_mpx>1100)return WF_BAD_FIT;
    if(f->drift_x2>8 || crooked*5>n || mag(f->mid_x2-(W-1))>18.f)return WF_OFF_CENTER;
    f->far_px=(int)(intercept+.5f);
    f->uncapped_near_px=(int)(intercept+slope*(BOTTOM-TOP)+.5f);
    f->near_px=f->uncapped_near_px>W?W:f->uncapped_near_px;
    if(slope<.18f || slope>3.f || f->far_px<12 || f->far_px>W-2 ||
       f->near_px<24 || f->uncapped_near_px>W+40)return WF_RANGE;
    return WF_OK;
}

