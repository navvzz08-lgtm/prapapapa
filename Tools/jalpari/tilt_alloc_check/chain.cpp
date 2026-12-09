// Sign-chain check: ArduSub command (NED, normalised) -> AP_Motors6DOF jalpari mapping -> AP_MotorsTiltAlloc
// -> thrusts -> SIM_Submarine jalpari factors (NED). Prints the simulated force/torque for each single command.
#include "AP_MotorsTiltAlloc.h"
#include <cstdio>
#include <cmath>
int main() {
    const float FX=66, FY=35, FZ=42, MX=9.6f, MY=9.5f, MZ=19.0f, R=0.25f;
    const char *names[6] = {"roll+ (right side down)","pitch+ (nose up)","yaw+ (turn right)","throttle+ (up)","forward+","lateral+ (right)"};
    for (int c = 0; c < 6; c++) {
        float roll=0,pitch=0,yaw=0,thr=0,fwd=0,lat=0;
        float *cmd[6]={&roll,&pitch,&yaw,&thr,&fwd,&lat}; *cmd[c]=0.4f;
        AP_MotorsTiltAlloc a; AP_MotorsTiltAlloc::Result out;
        // same mapping as AP_Motors6DOF::output_armed_stabilizing_jalpari_tilt()
        const float level[6]={0,0,0, roll*MX, -pitch*MY, 0};
        const float hold[6]={0,0, thr*FZ, 0,0, -yaw*MZ};
        const float drive[6]={fwd*FX, -lat*FY, 0,0,0,0};
        for (int k=0;k<1500;k++) a.allocate(level,hold,drive,0.0025f,out);   // 3.75 s at 400 Hz
        // SITL: servo PWM from tilt_cmd (1500 +- 400 us per 90 deg), factors from B at that angle
        float th[4]; for(int k=0;k<4;k++){ float pwm=1500+400*(out.tilt_cmd[k]*57.29578f/90.0f); th[k]=(pwm-1500)/400.0f*90.0f/57.29578f; }
        float b[6][6]; a.B(th,b);
        float lin[3]={0,0,0}, rot[3]={0,0,0};
        for(int i=0;i<6;i++){ float t=out.thrust[i];
            float f=b[0][i], l=-b[1][i], tz=b[2][i], ro=b[3][i]/R, pi=-b[4][i]/R, ya=-b[5][i]/R;
            lin[0]+=t*f; lin[1]+=t*l; lin[2]+=t*(-tz); rot[0]+=t*ro; rot[1]+=t*pi; rot[2]+=t*ya; }
        // report in "ArduSub command" terms: up = -z
        float got[6]={rot[0]*R,rot[1]*R,rot[2]*R,-lin[2],lin[0],lin[1]};
        printf("%-26s roll %+6.2f pitch %+6.2f yaw %+6.2f up %+6.1f fwd %+6.1f right %+6.1f | pods %+4.0f %+4.0f %+4.0f %+4.0f\n",
               names[c],got[0],got[1],got[2],got[3],got[4],got[5],
               out.tilt_cmd[0]*57.3f,out.tilt_cmd[1]*57.3f,out.tilt_cmd[2]*57.3f,out.tilt_cmd[3]*57.3f);
    }
}
