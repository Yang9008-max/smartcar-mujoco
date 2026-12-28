/* Stable ABI for Python ctypes. This is independent of the learner's functions. */
#include "cycle.h"
#include <stddef.h>
#include <string.h>
#if defined(_WIN32)
#define API __declspec(dllexport)
#else
#define API __attribute__((visibility("default")))
#endif

API int sc_abi(int key)
{
    switch(key){
        case 0:return SC_VERSION;
        case 1:return (int)sizeof(SCInput);
        case 2:return (int)sizeof(SCVision);
        case 3:return (int)sizeof(SCDrive);
        default:return -1;
    }
}
API void sc_start(void){sc_reset();}
API void sc_step(const uint8_t *g,const uint8_t *rgb,const SCInput *in,SCVision *v,SCDrive *d)
{
    qj_cycle(g,rgb,in,v,d);
}
