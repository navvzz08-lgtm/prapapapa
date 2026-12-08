#include "../../../libraries/AP_Motors/AP_MotorsTiltAlloc.h"
#include <chrono>
#include <stdio.h>
int main() {
    AP_MotorsTiltAlloc a; AP_MotorsTiltAlloc::Result r;
    float z[6] = {}, l[6] = {0,0,0,5,-5,0}, h[6] = {0,0,-40,0,0,15}, d[6] = {60,30,0,0,0,0};
    double worst = 0, total = 0; int n = 0;
    for (int k = 0; k < 16000; k++) {
        auto t0 = std::chrono::steady_clock::now();
        if (k < 12000) a.allocate(l, h, d, 0.0025f, r); else a.allocate(z, z, z, 0.0025f, r);
        double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
        worst = us > worst ? us : worst; total += us; n++;
    }
    printf("400 Hz calls: mean %.1f us, worst %.1f us per allocate()\n", total / n, worst);
}
