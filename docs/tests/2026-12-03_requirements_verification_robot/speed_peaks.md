# Base speed peaks in the 3 Dec robot run (SR-3)

| | |
|---|---|
| **Question** | The run summary shows wheel-odometry peaks up to 0.108 m/s although every command was at most 0.100 m/s. Did the base drive faster than the SR-3 limit? |
| **Data** | The six rosbags of the run, `~/centaurus-session-logs/verify_real_2026-12-03_1004/robot/` on the lab laptop: `fr8_cancel`, `sr5_r7a` to `sr5_r7d`, `nfr2_soak` |
| **Topics** | `/r100_0135/platform/cmd_vel` (commands after `twist_mux`, 20 Hz) and `/r100_0135/platform/odom` (raw wheel odometry, 20 Hz) |
| **Method** | [`speed_peaks.py`](speed_peaks.py), read only; analysed 3 Dec 2026 (Hof, with Claude) |

## Result

| Bag | Drives | Highest command | Highest speed in the first 1 s | Highest speed after the first 1 s | Samples after 1 s above 0.102 | Highest 1-s speed from the pose |
|---|---|---|---|---|---|---|
| fr8_cancel | 20 | 0.1000 | 0.1068 | 0.1034 | 0.7 % | 0.1002 |
| sr5_r7a | 20 | 0.1000 | 0.1084 | 0.1031 | 0.6 % | 0.1003 |
| sr5_r7b | 20 | 0.1000 | 0.1084 | 0.1025 | 0.1 % | 0.1002 |
| sr5_r7c | 20 | 0.1000 | 0.1076 | 0.1020 | 0.1 % | 0.1002 |
| sr5_r7d | 20 | 0.1000 | 0.1067 | 0.1018 | 0.0 % | 0.1002 |
| nfr2_soak | 90 | 0.1000 | 0.1095 | 0.1031 | 0.3 % | 0.1003 |
| **All** | **190** | **0.1000** | **0.1095** | **0.1034** | **0.3 %** (none above 0.105) | **0.1003** |

All speeds in m/s. "After the first 1 s" covers 12,621 samples, up to the last non-zero command of each drive.

## Explanation

- The command steps from 0 to 0.100 m/s. The wheels follow 0.05–0.34 s later, overshoot to 0.102–0.110 m/s
  for one or two samples (about 0.1–0.2 s), and settle at 0.100 m/s within about 0.2 s. Example, R7a drive 1:
  0.032, 0.047, 0.104, 0.101, **0.108**, 0.098, 0.098, 0.099, 0.101, 0.100 m/s at 0.27–0.71 s after the first command.
- After the first second the measured speed stays at 0.100 ± 0.003 m/s: encoder noise around the command.
- The distance driven, taken from the odometry pose over any window of at least 1 s, never gives more than
  0.1003 m/s. The base did not drive faster than 0.1 m/s; the peaks are a short start overshoot of the wheel
  speed control and measurement noise.
- SR-3 asks the software to refuse commands above the limits. Commands never exceeded 0.100 m/s, so SR-3 stays met.
  The summary's 0.108 m/s did not include the soak, whose highest start sample was 0.1095 m/s.

## Side observation (SR-5)

After the first zero command at full speed, the raw odometry stays near 0.1 m/s for up to 0.35 s before it drops
(column "stop lag" of the script). This may explain most of the 0.41–0.59 s run-out in SR-5 R7a. The bags alone do
not show whether the delay lies in the drive or only in the odometry; not analysed further.

## Script output

```
fr8_cancel  drives  20 cmd_max 0.1000 | start max 0.0838-0.1068 | steady n 1051 max 0.1034 >0.102 0.7% >0.105 0 | best 1-s pose 0.1002 | start lag 0.25-0.33 s | stop lag 0.00-0.35 s
sr5_r7a     drives  20 cmd_max 0.1000 | start max 0.1029-0.1084 | steady n 1097 max 0.1031 >0.102 0.6% >0.105 0 | best 1-s pose 0.1003 | start lag 0.26-0.33 s | stop lag 0.00-0.32 s
sr5_r7b     drives  20 cmd_max 0.1000 | start max 0.1019-0.1084 | steady n 1295 max 0.1025 >0.102 0.1% >0.105 0 | best 1-s pose 0.1002 | start lag 0.08-0.31 s | stop lag 0.01-0.34 s
sr5_r7c     drives  20 cmd_max 0.1000 | start max 0.1024-0.1076 | steady n 1257 max 0.1020 >0.102 0.1% >0.105 0 | best 1-s pose 0.1002 | start lag 0.11-0.34 s | stop lag 0.00-0.35 s
sr5_r7d     drives  20 cmd_max 0.1000 | start max 0.1020-0.1067 | steady n 1078 max 0.1018 >0.102 0.0% >0.105 0 | best 1-s pose 0.1002 | start lag 0.06-0.25 s | stop lag 0.00-0.05 s
nfr2_soak   drives  90 cmd_max 0.1000 | start max 0.1015-0.1095 | steady n 6843 max 0.1031 >0.102 0.3% >0.105 0 | best 1-s pose 0.1003 | start lag 0.05-0.15 s | stop lag 0.00-0.05 s
ALL         drives 190 cmd_max 0.1000 | start max 0.0838-0.1095 | steady n 12621 max 0.1034 >0.102 0.3% >0.105 0 | best 1-s pose 0.1003 | start lag 0.05-0.34 s | stop lag 0.00-0.35 s
```
