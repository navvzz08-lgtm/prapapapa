# Jalpari ArduSub (branch `jalpari-sub-4.7.3`)

ArduSub 4.7.3 for the CUAV 7-Nano, with the rev G.14 tilt frame: 4 tilting corner T200 pods + bow and stern
verticals, `FRAME_CONFIG = 8` (Jalpari tilt). Thrusts and pod angles come from Bala's sim allocator
(MATE27, `jalpari_sim/jalpari_sim/vectored/allocator.py`), ported to C++ in
`libraries/AP_Motors/AP_MotorsTiltAlloc.{h,cpp}` and checked against the Python in `tilt_alloc_check/`.
ArduSub's own holds (stabilize, depth, heading) make the wanted force and torque; the allocator turns it into 6
thrusts and 4 pod angles every loop.

**Never flown.** Bench with props off first.

## Outputs (ICD F-1)

| Output | What | SERVOn_FUNCTION |
|---|---|---|
| SERVO1-6 | ESCs: RF, RA, LF, LA corner pods, bow, stern (assumed order, check the harness) | 33-38, set by the frame |
| SERVO7, 8 | lights 1, 2 | 181, 182 |
| SERVO9-12 | tilt servos: RF, RA, LF, LA | 76, 47, 75, 46 |

Tilt servos: `SERVOn_TRIM` = pod flat, `SERVOn_MIN` / `MAX` = pod at -/+ `MOT_TLT_SRV_DEG`, `SERVOn_REVERSED`
flips a pod. + tips that pod's thrust up. Home pose: RF +35, RA -35, LF +35, LA -35 deg (`MOT_TLT_HOME`).
Starting values for the real vehicle: `jalpari_tilt.parm`.

## Pilot button

Give a joystick button `custom_1` (`BTNn_FUNCTION 91`) in QGC: it toggles **pods held at home**. The pods glide to
the home pose and stay there; the allocator still uses all 6 thrusters, it just stops re-aiming the pods (useful
for fine work, or if a tilt servo misbehaves). Same as `MOT_TLT_MOVE 0`, but without changing a parameter.
QGC shows "Pods held at home" / "Pods free".

## Telemetry in QGC

5 Hz NAMED_VALUE_FLOAT. QGC: **Analyze Tools > MAVLink Inspector > NAMED_VALUE_FLOAT**, tick a value to plot it.

| Name | Meaning |
|---|---|
| TLT1..TLT4 | pod angle now (allocator's servo model), deg, RF RA LF LA |
| TLTC1..TLTC4 | pod angle sent to the servo, deg |
| THR1..THR6 | thrust asked of RF RA LF LA bow stern, N |
| TLTLOAD | worst thruster load, 1 = a thruster at its limit |
| TLTCURR | estimated thruster current from the 48 V tether, A (`MOT_TLT_CURR` caps it) |
| TLTHOLD | 1 = pods held at home |

Onboard log (10 Hz, needs `LOG_BITMASK` motors bit): `JTLA` (pod angles, hold) and `JTLT` (thrusts, load,
current, and how much of the level / hold / drive demand fitted). Raw PWMs: `SERVO_OUTPUT_RAW` / `RCOU`.

## Simulator (SITL)

```bash
Tools/jalpari/run_sitl.sh          # builds SITL the first time; WIPE=1 resets params; GCS_IP=x.x.x.x for QGC elsewhere
```

or `Tools/autotest/sim_vehicle.py -v ArduSub -f jalpari`. QGC connects on UDP 14550.

The `jalpari` model rebuilds each thruster's push from the allocator's own geometry at the angle the tilt servos
are driven to, so the outputs, pods and holds can be checked end to end. Mass, drag and buoyancy are still
ArduSub's BlueROV2 numbers: it checks the logic, not how G.14 really flies. The team's Stonefish sim is for that.

## Build for the 7-Nano

On every push to a `jalpari-*` branch GitHub Actions builds `ardusub.apj` (workflow "Build Jalpari ArduSub
(CUAV-7-Nano)", artifact `ardusub-CUAV-7-Nano-jalpari`), and ArduPilot's own "test sub" builds SITL and runs the
Sub tests. Locally:

```bash
Tools/environment_install/install-prereqs-ubuntu.sh -y && . ~/.profile    # once
Tools/jalpari/build_fc.sh                                                   # -> build/CUAV-7-Nano/bin/ardusub.apj
```

Flash it from QGC (Vehicle Setup > Firmware > Advanced > custom firmware file), load `jalpari_tilt.parm`, reboot.

## First power-up (props off)

1. Motor test in QGC, one thruster at a time: check the order above and each spin direction (`MOT_n_DIRECTION`).
2. Disarmed, the pods sit at home: check each pod against TLT1..4 and set `SERVO9-12_TRIM/MIN/MAX/REVERSED`
   with a protractor.
3. Armed in MANUAL, one stick at a time: watch THR1..6 and the pods move the way the stick asks.
