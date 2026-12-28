/* 综合试验。不传入地图或场景编号。
 * 编译组合为 home -> relock -> calibrated -> grade -> entry -> finish -> pilot。
 * 车库静止校零，直道陡坡使用近场双边，短断路重定位，长断路提前找入口。
 * 仍须对准入口发车。它只尝试两类断路的几何，任意赛道不保证可过。
 */
#define PV_WRAPPED_GRADE 1
#include "home.c"
