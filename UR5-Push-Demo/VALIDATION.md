# Validation and changes

Source: supplied UR5_t-project ZIP, commit 5243ef50e92a1b5395e11b98aadee27a69ce9c88.

- Kept latest FinalPush no-rotation planner, analytical IK, body Jacobian, RR feedback loop, motion limits and approval prompts. Preserved original professor interface byte-for-byte.
- Fixed `demoConfig` overriding `ADAPTIVE` with `CONSERVATIVE`. Existing joint-only RR bounded-timed branch retained. Adaptive selection now rejects a first interval that exceeds its bounds instead of silently selecting it.
- Centralized home and geometry in pushConfig. Calibration commands only capture/save; prior files backed up locally. No prior contact or logs shipped. `returnHome` uses saved home and checks physical driver and sampled tip height.
- Removed obsolete Lab3 and duplicate project scripts, old measurements, backups and historical logs from the new copy only. Original repository untouched.
- Original IK experiment: 10/10 segments, 206.178 s, residual 10 mm, acceptance false. Original RR experiments in supplied ZIP did not complete all segments. The final optimized RR path needs physical testing.
- Static review only for this package: MATLAB and ROS hardware unavailable in this environment. PLAN and physical execution are required locally. No claim of hardware certification.

## Recorded-path regression check (Python, not MATLAB)

Replayed the adaptive selection conditions using the supplied IK result’s saved waypoint arrays. All tested Cartesian segments retained constant orientation and satisfied the configured adaptive bounds. The original planner and course interface are byte-identical to the supplied versions. No prior MAT calibration or experiment data is packaged.

| Saved path | Segment | Original targets | Adaptive targets |
|---|---|---:|---:|
| nominal | Lower to first contact | 52 | 26 |
| nominal | First push | 15 | 8 |
| nominal | Lift after first push | 52 | 26 |
| nominal | Translate above cube | 101 | 51 |
| nominal | Approach opposite contact without rotation | 26 | 13 |
| nominal | Lower to opposite contact | 52 | 26 |
| nominal | Return push | 16 | 8 |
| nominal | Final lift | 52 | 26 |
| returnPlan | Lift after first push | 52 | 26 |
| returnPlan | Translate above cube | 101 | 51 |
| returnPlan | Approach opposite contact without rotation | 26 | 13 |
| returnPlan | Lower to opposite contact | 52 | 26 |
| returnPlan | Return push | 16 | 8 |
| returnPlan | Final lift | 52 | 26 |
