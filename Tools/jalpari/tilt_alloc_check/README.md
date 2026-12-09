# Jalpari tilt allocator check

`libraries/AP_Motors/AP_MotorsTiltAlloc.{h,cpp}` is a C++ port of the vectored thrust allocator in the team sim
(MATE27 repo, branch `whydidkatttapakillbahubali`, `jalpari_sim/jalpari_sim/vectored/allocator.py`). These tools run
both on the same commands and compare the ESC pulses and pod angles.

## Run it (Ubuntu, any laptop)

```bash
cd Tools/jalpari/tilt_alloc_check
g++ -std=gnu++11 -O2 driver.cpp ../../../libraries/AP_Motors/AP_MotorsTiltAlloc.cpp -o driver -lm
JALPARI_SIM=~/MATE27-whydidkatttapakillbahubali/jalpari_sim \
JALPARI_CONTEXT=~/jalpari-2027-context \
python3 check.py
```

Needs `numpy`. `JALPARI_SIM` is the `jalpari_sim` folder of the sim branch; `JALPARI_CONTEXT` is a checkout of
`jalpari-2027-context` (for the rev G.14 geometry).

## Results on 8 Dec 2026

| Test | Worst ESC pulse difference | Worst pod angle difference |
| --- | --- | --- |
| 300 random single steps from home | 0 us | 0.000 deg |
| 1000-step flight, spin-up lead off | 1 us | 1.1 deg |
| Same flight, spin-up lead on | 1 us | 1.1 deg |
| Same flight, arms-stowed CG | 451 us | 8.2 deg |

The same C++ built in double precision matches the Python to 0 us / 0.001 deg on every test, so the logic is the
same. In single precision (what the FC runs) rounding can tip a borderline pod decision the other way, and the pods
then take a different, equally valid path. Every step where the demand fitted still made the asked-for force and
torque to within 0.005 N.

`bench400.cpp` times `allocate()` at 400 Hz: about 6 us per call on a laptop. Expect roughly 20-30x that on the
7-Nano's STM32H7. Check the real loop time on the board.

## Differences from the sim

* ArduSub's own holds (stabilize, depth hold) make the force/torque; the sim's `control.py` holds are not ported.
* No servo angle feedback on the real ROV: the pods are assumed to be where a servo model (rate `MOT_TLT_RATE`) says.
* Pod angle -> servo pulse goes through each output's own `SERVOn_TRIM` (pod flat), `SERVOn_MIN` / `SERVOn_MAX`
  (pulses at -/+ `MOT_TLT_SRV_DEG`) and `SERVOn_REVERSED`, so mirrored servos are calibrated per pod. The sim uses one
  fixed 636.6 us/rad for all four.
* Loop latency 0 (the FC closes the loop on board), so the sim's latency predictor is not needed.
* Spin-up lead off by default (the live sim runs with it off too).
* Pod updates run at the sim's 50 Hz, spread over the 400 Hz loop.
* Geometry is rev G.14; CG from the ICD (V-5), set by `MOT_TLT_CG_X/Y/Z`. The sim branch still uses rev G.9.
