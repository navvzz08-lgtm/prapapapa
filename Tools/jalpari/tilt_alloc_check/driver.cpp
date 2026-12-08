// Reads: lead_gain cgx cgy cgz move_pods ; then lines "dt l0..l5 h0..h5 d0..d5" or "park dt"; prints thrust + tilt_cmd per step
#include "../../../libraries/AP_Motors/AP_MotorsTiltAlloc.h"
#include <stdio.h>
#include <string.h>
int main() {
    AP_MotorsTiltAlloc::Config c;
    int mp;
    if (scanf("%f %f %f %f %d", &c.lead_gain, &c.cg[0], &c.cg[1], &c.cg[2], &mp) != 5) return 1;
    c.move_pods = mp != 0;
    AP_MotorsTiltAlloc a; a.configure(c);
    char tag[16];
    while (scanf("%15s", tag) == 1) {
        AP_MotorsTiltAlloc::Result r; float th_used[4]; for (int i=0;i<4;i++) th_used[i]=a.pod_model()[i];
        if (strcmp(tag, "park") == 0) { float dt; if (scanf("%f", &dt) != 1) return 1; a.park(dt, r); }
        else {
            float l[6], h[6], d[6], dt;
            if (scanf("%f", &dt) != 1) return 1;
            for (int i = 0; i < 6; i++) if (scanf("%f", &l[i]) != 1) return 1;
            for (int i = 0; i < 6; i++) if (scanf("%f", &h[i]) != 1) return 1;
            for (int i = 0; i < 6; i++) if (scanf("%f", &d[i]) != 1) return 1;
            a.allocate(l, h, d, dt, r);
        }
        for (int i = 0; i < 6; i++) printf("%.9e ", (double)r.thrust[i]);
        for (int i = 0; i < 4; i++) printf("%.6f ", (double)r.tilt_cmd[i]);
        for (int i = 0; i < 4; i++) printf("%.9e ", (double)th_used[i]);
        printf("%.6f %.6f %.6f %.6f %.6f\n", (double)r.level_scale, (double)r.hold_scale, (double)r.drive_scale, (double)r.heave_scale, (double)r.current_48v);
    }
    return 0;
}
