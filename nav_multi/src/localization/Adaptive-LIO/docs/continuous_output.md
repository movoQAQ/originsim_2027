# Continuous IMU odometry output

This reconstruction starts from `ljb` 97a3b0e. It is a standalone frontend odometer; no pose graph or loop closure is required for this repair.

## Topics

- `/odom`: predicted pose/twist/covariance at a real processed IMU stamp, target50Hz sensor time; strict stamp monotonicity. Recovery can change pose; continuity does not mean a correction-free/smoothed trajectory.
- `/odom/lidar`: committed inner pose with pose covariance at measurement time. Twist is unset and must not be consumed as a measurement. Includes prediction-only committed frames following rejected registration; use `lio_quality` logs to distinguish accepted matches.
- `/odom/status`: reliable/transient-local JSON String, approximately 10 Hz with immediate health transitions. `state` is UNINITIALIZED, FRESH, DEGRADED or FAULT. Fields include `stamp` (last published odometry stamp), `correction_age_s`, `input_stale`, `tf_suppressed`, `history_miss` and `last_publish_sensor_interval_s`.

Correction age is sensor prediction time minus last accepted LiDAR correction time. By default, age above 0.5 s marks DEGRADED while valid IMU prediction keeps publishing. ESKF covariance propagates with model noise. No IMU consumed by the worker for more than 0.5 s marks stale input. Odometry publication requires real IMU samples. A confirmed input timestamp gap above 50 ms, nonfinite data, invalid propagation or application queue overflow latches FAULT after startup.

### LiDAR recovery in /odom/status

The JSON field `phase` refines `state`. This is local odometry health, not a
global localization claim. Only the output worker tracks this state. It never
changes registration thresholds, resets the estimator, or gates odometry/TF.

- INITIALIZING (UNINITIALIZED) waits for first publication. NORMAL means FRESH.
- OBS_DEGRADED (DEGRADED): a prediction-only posterior, degraded IMU, stale
  correction/input, or the existing TF cutoff. Prediction remains available
  under the existing timeout policy.
- SUSPECT (DEGRADED): three rejected applied updates or at least three times
  the correction or input timeout (1.5 s with the default settings).
- RECOVERING (DEGRADED): require two consecutive fresh applied corrections,
  three after SUSPECT. `recovery_confirmations` counts progress only during
  recovery. A skipped sequence restarts the count; a new rejection or stale
  input cancels recovery. Repeated polls and IMU predictions never count.
- FAULT remains latched. No pose graph or global re-anchoring is assumed.

The 2/3-frame thresholds are engineering defaults, not calibrated accuracy
bounds. See the distinction between local tracking and global recovery in
[Z-Localization section 3.2](https://github.com/T-DT-Algorithm/z-localization/blob/main/docs/design.md).

Reliable KEEP_LAST IMU input defaults to depth 2000 and uses a dedicated executor. Configure the subscription to match the publisher's QoS. The application queue holds up to 20000 samples and faults on overflow.

Worker consumes <=4 IMUs before checking a new posterior. Each sample is appended AND propagated immediately, then checked for sensor-time publication eligibility. A delayed posterior is applied at its actual measurement time and replayed across retained IMU intervals. A posterior earlier than the2s retained window is rejected and counted, without stopping healthy prediction or clamping its timestamp. Pending posteriors must preserve sequence, anchor-time and accepted-correction-time ordering.

## Startup and recovery

The bundled configurations give the node 10 s to publish its first fresh odometry. Set `common.startup_timeout_seconds` to the startup budget for the vehicle. The default 0.25 s IMU stability window must elapse on both the message clock and the steady receive clock. The node then needs a stationary IMU initialization and the first accepted LiDAR registration after map seeding. Use the first FRESH status together with observed `/odom` and TF as the navigation readiness check.

`run.launch.py` shares this deadline across the first process and at most one retry for a fault before odometry is published. `respawn:=false` disables the process retry. Faults after the first output exit without automatic restart, preserving the rule that a running navigation session has one odometry origin. The configured trace paths gain a `.retry` suffix on the retry.

The bundled configurations leave correction-age TF cutoff and LiDAR lock-loss exit disabled. If enabled, the TF cutoff stops odometry and dynamic TF together. The optional output fault timeout applies to correction age and steady-clock IMU silence.

After startup, the input gate can discard one timestamp outlier while waiting up to 50 ms for confirmation. The next accepted sample must still be continuous with the last accepted IMU. A repeated clock discontinuity or an expired confirmation window latches FAULT. Recovery preserves the existing filter, odometry origin and timestamps.

## Tracing and evaluation

Terminal IMU diagnostics report startup window reset, sample isolation, hard fault and recovery events. `last_raw_stamp` is the previous IMU callback's message stamp before quality filtering. `last_accepted_stamp` is the quality gate watermark before processing the current sample. `raw_dt_ms` and `accepted_dt_ms` are relative to those stamps, and `receive_dt_ms` measures time between callbacks on the monotonic clock. `consecutive_drops` counts consecutive samples rejected by the quality gate. Initial samples held back by the startup stability window are excluded. A recovery event retains the preceding drop count. The timeout record reports the original outlier and the last raw stamp seen by the callback.

`ADAPTIVE_LIO_OUTPUT_TRACE=/absolute/file.txt` enables buffered diagnostic trace. Columns: event, sensor_stamp, extra, steady_clock_seconds.

- C: IMU callback entry; I: processed IMU enqueue (extra queue length)
- U: posterior enqueue (extra last accepted LiDAR time)
- R/E: actual ready-posterior replay start/end (extra previous/new accepted time), including a posterior that initially waited for IMU coverage
- P/D: `/odom` publish call entry/return (extra correction age)

Output trace is opt-in and flushes on Stop; abrupt termination may lose the buffered tail. It adds locking/I/O overhead; use identical settings for comparisons where possible. A publication timestamp gap, publication wall gap and receiver wall gap answer different questions. A valid sensor-time sequence delivered in a burst is not a hard real-time guarantee.

`--trajectory_file /absolute/posterior.tum` exports fullprecision committed inner states. Evaluate this trajectory separately from `/odom`. APE requires ground truth, stated association tolerance, SE3 alignment without scale, and coverage. Do not infer accuracy improvement from uninterrupted publication.

The compatibility member `counters.timeout` counts stale publication attempts. Derive degraded duration from age and timestamps.

See `benchmark/rebuild` at repository root for reproducible configs, baseline observer patch, tests and measured results. No shadow replay filter is implemented; profiling and deployment deadlines determine whether that additional architecture is needed.
