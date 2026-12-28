/* Host-only checks. Compile this file instead of example.c, never both. */
#include <assert.h>
#include "example.c"
static uint32_t mock_clock(void){return 10000;}
int main(void)
{
    QJCal cal={.164f,.162f,.59f,.59f,1.2f,1900,1500,1100};
    QJGains gains={.33f,2.5f,.0005f,.108f,.060f,.004f,.010f,.000096641f,.000096641f};
    QJMotorSpec m={.0315f,4.8f,.84f,.0068f,.44f,3.92f,.94f};
    static uint8_t gray[SC_W*SC_H];
    SCInput s={0};s.now_us=10000;s.capture_us=1000;s.dt=.01f;s.accel_z=9.81f;
    DriveState st;Command cmd;QJResult r;Actuation out;
    assert(!example_begin(&cal,&st,&cmd) && !cmd.valid);
    assert(!example_image(gray,&s,mock_clock,&cmd,&r));
    assert(cmd.valid && cmd.target.left_mps==0 && cmd.target.right_mps==0);
    assert(!example_tick(&st,&cmd,&gains,&m,11000,2000,0,0,7.5f,1,&out));
    assert(out.enable && !out.pwm.left_duty && !out.pwm.right_duty);
    assert(example_tick(&st,&cmd,&gains,&m,100001,2000,1,1,7.5f,1,&out)==QJ_WATCHDOG);
    assert(!out.enable && !out.pwm.left_duty && !out.pwm.right_duty);
    assert(example_tick(&st,&cmd,&gains,&m,11000,2000,1,1,7.5f,1,&out)==QJ_WATCHDOG);
    assert(!out.enable && !example_begin(&cal,&st,&cmd));
    assert(!example_image(gray,&s,mock_clock,&cmd,&r));
    assert(example_tick(&st,&cmd,&gains,&m,11000,2000,1,1,NAN,1,&out)==QJ_SENSOR);
    assert(!out.enable && !example_begin(&cal,&st,&cmd));
    assert(!example_image(gray,&s,mock_clock,&cmd,&r));
    assert(example_tick(&st,&cmd,&gains,&m,11000,0,1,1,7.5f,1,&out)==QJ_CLOCK && !out.enable);
    assert(!example_begin(&cal,&st,&cmd));
    assert(!example_image(gray,&s,mock_clock,&cmd,&r));
    assert(example_tick(&st,&cmd,&gains,&m,11000,2000,1,1,7.5f,0,&out)==QJ_SENSOR && !out.enable);
    assert(!example_begin(&cal,&st,&cmd));
    assert(example_image(NULL,&s,mock_clock,&cmd,&r)==QJ_CAMERA && !cmd.valid);
    assert(!qj_expired(120u,UINT32_MAX-20u));
    assert(qj_expired(90000u,UINT32_MAX-20u));
    assert(isnan(qj_mps(100,.01f,0)));
    SCDrive d={1.f,.35f,0};QJTarget t;
    assert(!qj_mix(&cal,&d,&t) && t.left_mps<t.right_mps && t.servo_us>cal.center_us);
    return 0;
}
