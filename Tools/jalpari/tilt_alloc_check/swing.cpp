#include "AP_MotorsTiltAlloc.h"
#include <cstdio>
int main() {
    for (int hold = 0; hold < 2; hold++) {
        AP_MotorsTiltAlloc a; AP_MotorsTiltAlloc::Config c; c.move_pods = !hold; a.configure(c);
        AP_MotorsTiltAlloc::Result out;
        const float level[6]={0,0,0,0,0,0}, hold6[6]={0,0,0,0,0,0};
        const float drive[6]={0, -1.0f*35.0f, 0,0,0,0};   // full lateral right
        for (int k=0;k<2400;k++) a.allocate(level,hold6,drive,0.0025f,out);   // 6 s
        float b[6][6]; a.B(a.pod_model(), b); float w[6]={0};
        for(int r=0;r<6;r++) for(int i=0;i<6;i++) w[r]+=b[r][i]*out.thrust[i];
        printf("%s: pods %+4.0f %+4.0f %+4.0f %+4.0f  sideways made %+5.1f of 35.0 N right (drive share %.2f, load %.2f)  other axes max %.2f\n",
               hold?"hold ON ":"hold OFF", out.tilt_cmd[0]*57.3f,out.tilt_cmd[1]*57.3f,out.tilt_cmd[2]*57.3f,out.tilt_cmd[3]*57.3f,
               -w[1], out.drive_scale, out.load,
               fmaxf(fmaxf(fabsf(w[0]),fabsf(w[2])),fmaxf(fmaxf(fabsf(w[3]),fabsf(w[4])),fabsf(w[5]))));
    }
}
