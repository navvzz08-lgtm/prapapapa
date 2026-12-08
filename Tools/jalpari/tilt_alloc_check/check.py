"""Compare AP_MotorsTiltAlloc (C++, via ./driver) with the sim's Python allocator. See README.md.

"""
import os
import sys
import json
import subprocess
import math
DRIVER = os.environ.get('DRIVER', './driver')
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ref_geom import G14Geometry, VectoredAllocator, T200, G14, CG_FWD, CG_STOW

T = T200.from_params(json.load(open(G14)))

def run_py(steps, cg, lead_gain):
    a = VectoredAllocator(G14Geometry(cg), T, lead_gain=lead_gain)
    out = []
    for s in steps:
        if s[0] == 'park':
            r = a.park(s[1])
        else:
            _, dt, l, h, d = s
            r = a.allocate(h, d, a.tilt_model.copy(), dt, tau_level=l)
        out.append((list(r.pwm), np.array(r.tilt_cmd), r.thrust))
    return out

def run_cpp(steps, cg, lead_gain):
    lines = ["%g %g %g %g 1" % (lead_gain, *cg)]
    for s in steps:
        if s[0] == 'park':
            lines.append("park %g" % s[1])
        else:
            _, dt, l, h, d = s
            lines.append("step %g " % dt + " ".join("%.9g" % v for v in list(l) + list(h) + list(d)))
    res = subprocess.run([DRIVER], input="\n".join(lines) + "\n", capture_output=True, text=True, check=True)
    out = []
    for line in res.stdout.split("\n"):
        if not line.strip():
            continue
        v = [float(x) for x in line.split()]
        out.append((np.array(v[:6]), np.array(v[6:10]), v[10:]))
    return out

def compare(name, steps, cg=CG_FWD, lead_gain=0.0):
    py, cc = run_py(steps, cg, lead_gain), run_cpp(steps, cg, lead_gain)
    worst_pwm, worst_tilt, worst_step = 0, 0.0, -1
    for k, ((ppwm, ptilt, _), (cthr, ctilt, _)) in enumerate(zip(py, cc)):
        cpwm = [T.pwm(float(x)) for x in cthr]
        dp = max(abs(a - b) for a, b in zip(ppwm, cpwm))
        dt_ = float(np.max(np.abs(ptilt - ctilt)))
        if dp > worst_pwm or dt_ > worst_tilt:
            worst_step = k
        worst_pwm, worst_tilt = max(worst_pwm, dp), max(worst_tilt, dt_)
    print(f"{name:42s} steps {len(steps):4d}  worst PWM diff {worst_pwm:3d} us  worst pod diff {math.degrees(worst_tilt):6.3f} deg (step {worst_step})")
    return worst_pwm, worst_tilt

Z = [0.0] * 6
def w(fx=0, fy=0, fz=0, mx=0, my=0, mz=0):
    return [fx, fy, fz, mx, my, mz]

dt = 0.02
results = []
# 1. single steps, random wrenches, fresh allocator each (pods at home)
rng = np.random.default_rng(1)
worst = (0, 0.0)
for i in range(300):
    l = w(mx=rng.uniform(-8, 8), my=rng.uniform(-8, 8))
    h = w(fz=rng.uniform(-30, 30), mz=rng.uniform(-15, 15))
    d = w(fx=rng.uniform(-60, 60), fy=rng.uniform(-30, 30))
    py, cc = run_py([('s', dt, l, h, d)], CG_FWD, 0.0), run_cpp([('s', dt, l, h, d)], CG_FWD, 0.0)
    cpwm = [T.pwm(float(x)) for x in cc[0][0]]
    worst = (max(worst[0], max(abs(a - b) for a, b in zip(py[0][0], cpwm))), max(worst[1], float(np.max(np.abs(py[0][1] - cc[0][1])))))
print(f"{'300 random single steps (from home)':42s}             worst PWM diff {worst[0]:3d} us  worst pod diff {math.degrees(worst[1]):6.3f} deg")
results.append(worst)

# 2. a flight: hover, long full-forward push (pods re-aim), strafe, roll demand, everything, let go, quiet -> home, park
fl = []
fl += [('s', dt, w(), w(fz=5), w())] * 50
fl += [('s', dt, w(my=1.0), w(), w(fx=60))] * 200
fl += [('s', dt, w(), w(mz=2), w(fy=35))] * 150
fl += [('s', dt, w(mx=8), w(), w())] * 100
fl += [('s', dt, w(mx=5, my=-5), w(fz=-40, mz=15), w(fx=60, fy=30))] * 150
fl += [('s', dt, w(), w(), w())] * 300
fl += [('park', dt)] * 50
results.append(compare("flight, spin-up lead off (FC default)", fl))
results.append(compare("flight, spin-up lead on (Bala headless)", fl, lead_gain=1.0))
results.append(compare("flight, arms-stowed CG", fl, cg=CG_STOW))
