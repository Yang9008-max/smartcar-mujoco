/* 附加赛道衔接试验。只依赖本车已算出的状态。 */
#ifndef QJ_TRANSITION_H
#define QJ_TRANSITION_H
#include <math.h>
static inline int qj_side_visible(int stage,float nose,int rows,float near_x,
                                  float yaw_rate,int end_or_junction)
{
    /* 正常路面仍使用原有的四行和两帧判断。下坡回平的几帧更严格。
     * rows 来自近似宽度、单边偏移和外沿位置都通过检查的行。 */
    if(!stage)return 1;
    return stage==2 && fabsf(nose)<.035f && rows>=12 && near_x<.50f &&
           fabsf(yaw_rate)<.24f && !end_or_junction;
}
static inline float qj_approach_grade(float limit,float path,float cooldown_end)
{
    /* 刚从其它动作转回正常循迹时，进坡脚再留一档余量。 */
    return path<cooldown_end ? fminf(limit,.64f):limit;
}
#endif
