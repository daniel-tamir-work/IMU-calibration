# AR Glasses IMU Calibration Pipeline

Automated calibration for the noisy / slightly-tilted IMU in the AR glasses. A robot arm
moves the glasses through a sequence of orientations separated by standstills, the IMU is
recorded over `adb`, and the [Mikov et al. in-situ method](../In-situ_Gyroscope_Calibration_Based_on_Accelerometer_Data.pdf)
estimates the corrections.

It glues together the three existing components in this repo:

| Component | Role |
|-----------|------|
| [`URSim`](../URSim_Linux-5.12.6.1102099) / a real UR controller | moves the glasses |
| [`IMURecorder`](../IMURecorder) | records IMU data from the glasses |
| [`imu-calib`](../imu-calib) | the calibration math |

## How it works

The calibration is **self-contained**: it uses gravity (from the accelerometer) as the
orientation reference and only needs the IMU to be taken through **many distinct static
orientations** with **clean rotations between them**. It therefore does *not* need to know
how the glasses are mounted on the robot — no hand-eye calibration. The arm's only job is
to produce good excitation:

- static poses → gravity points many directions → accelerometer scale / non-orthogonality / bias
- rotations between poses → gyro scale / non-orthogonality / bias + accel↔gyro misalignment

The standstills are detected automatically by `imu-calib` (gyro norm < 0.13 rad/s for ≥ 60
consecutive samples), so dwell times are kept generous (default 3 s — longer standstills
just give cleaner static averages for the accelerometer).

The defaults follow the imu_tk / Tedaldi recipe: a **25 s initial stillness hold** (to seed
bias estimates and the static-detection threshold) followed by **24 orientations with 3 s
standstills (~4.5 min total), resampled to 100 Hz**. That sits comfortably above the recipe's
9-pose observability minimum, and matches the `imu-calib` reference datasets (which are 100 Hz).
The recorder samples at ~200 Hz natively; the converter downsamples to the chosen `--rate`.

### Pure-rotation mode about the IMU (`--ik`)

`--ik` switches to a **pure-rotation** choreography: the IMU stays at a **fixed point in
space** (no translation) and only its **orientation** changes, through combinations of
roll/pitch/yaw. The fixed point is the **IMU's actual location**, set as the robot TCP via
`--tcp-offset` (the IMU's pose in the flange frame). The planner:

- sets the TCP to the IMU offset, takes the IMU's home pose, and holds its position fixed;
- generates ~29 orientation targets (single-axis, two-axis, and three-axis angle combos);
- solves IK seeded from home and keeps only orientations that are reachable, within joint
  safety limits, don't require a large joint jump, and keep the IMU point fixed to <1 mm.

```bash
# IMU is offset by x=3cm, y=-6cm, z=6cm from the flange, pure-rotation choreography:
python robot_motion.py --robot-ip 127.0.0.1 --ik
```

**Measure `--tcp-offset` on the real mount** — the default is `0.03,-0.06,0.06` (x=3cm, y=-6cm, z=6cm). 
If your mount is different, pass it via the command line. Format is `x,y,z` or `x,y,z,rx,ry,rz` (metres, radians).

The fixed joint-space choreography (no `--ik`) remains the default; it moves only joints and
never calls controller IK, so it can't hit IK/reachability failures, but it does translate
the IMU as it reorients.

### Pipeline stages (`run_pipeline.py`)

1. **Record** — `record_imu.py` runs the deployed `IMURecorder` binary on the glasses over
   `adb` in the background and captures the interleaved `accel,…` / `gyro,…` stream (~200 Hz).
2. **Move** — `robot_motion.py` powers on the robot (dashboard, port 29999), then drives the
   choreography with the `ur_rtde` library. `RTDEControlInterface.moveJ()` blocks until each
   pose is reached, so the run is naturally synchronous; `RTDEReceiveInterface` logs the joint
   trajectory and standstill windows to `robot_state.csv` for cross-checking the IMU.
3. **Convert** — `convert_log.py` resamples the two independently-timestamped streams onto a
   common uniform grid (linear interpolation) and writes the `ax ay az wx wy wz` format
   `imu-calib` expects.
4. **Calibrate** — `calibrate.py` reuses the `imu-calib` math (no blocking plot windows) and
   writes a JSON correction with ready-to-apply matrices.

## Setup

One-time: deploy the recorder binary to the glasses.

```bash
cd ../IMURecorder
export ANDROID_NDK_ROOT=/home/demo2/Android/Sdk/ndk/25.2.9519653
./build_deploy_run.sh <DEVICE_ID>   # builds + pushes to /data/local/tmp/imu_recorder
```

Python environment for the pipeline:

```bash
cd pipeline
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
```

### Starting the URSim simulator (native)

The bundled URSim 5.12 is launched via `start_ursim_native.sh`, which works around the
quirks of running it on Ubuntu 24.04:

- it requires **Java 8** (Temurin 8), not the system Java 17 (Polyscope's OSGi bundles use
  `javax.xml.bind` etc. that were removed after Java 8);
- **URControl** is a 32-bit binary needing the bundled xmlrpc/curl libs, which we extracted
  to `/home/demo2/ursim-5.12.6/extra-libs` and added to `LD_LIBRARY_PATH`;
- it must run from a **space-free path** (`/home/demo2/ursim-5.12.6`), because URSim's
  vendor scripts use unquoted paths and break on the space in "IMU calibration";
- the GUI needs **Java3D** (`libjava3d-jni`, providing `libj3dcore-ogl.so`).

```bash
./start_ursim_native.sh UR5      # launches Polyscope; leave the window open
```

Leave the Polyscope window open — closing it takes the dashboard server (29999) down. You
do *not* need to manually power on or enable Remote Control: the pipeline powers on and
releases brakes over the dashboard, and `ur_rtde` runs the motion in local mode.
(One-time system prep this required: `temurin-8-jdk`, `libc6:i386 lib32stdc++6 lib32gcc-s1`,
and `libjava3d-java libjava3d-jni libvecmath-java`.)

## Usage

```bash
source .venv/bin/activate

# Against URSim on this machine, glasses on the default adb device:
python run_pipeline.py --out-dir runs/run1 --plot

# Against a real UR controller and a specific glasses device:
python run_pipeline.py \
    --robot-ip 192.168.1.10 \
    --device-id c4d59cd1 --out-dir runs/run1 --plot

# Re-run only conversion + calibration on a previously captured raw log:
python run_pipeline.py --reprocess runs/run1/raw_imu.log --out-dir runs/run1 --plot
```

Each module is also runnable standalone:

```bash
python robot_motion.py --dry-run                       # preview poses + duration
python robot_motion.py --robot-ip 127.0.0.1            # run choreography only (via ur_rtde)
python robot_motion.py --robot-ip 127.0.0.1 --ik       # experimental IK-planned orientations
python record_imu.py --duration 30 --out raw.log       # just record
python convert_log.py --raw raw.log --out sync.log --rate 100
python calibrate.py --file sync.log --sampling_frequency 100 --out calibration.json --plot-dir plots
```

## Output: `calibration.json`

```json
{
  "model": "mikov_icins2020",
  "description": "a_cal = A_acc @ a_raw - bias_acc ; w_cal = A_gyr @ w_raw - bias_gyr",
  "accelerometer": { "A": [[...]], "bias": [...], "theta": [...] },
  "gyroscope":     { "A": [[...]], "bias": [...], "theta": [...] },
  "gyro_residual_deg2": { "before": ..., "after": ... }
}
```

Apply on-device (raw → calibrated):

```
a_cal = A_acc · a_raw − bias_acc
w_cal = A_gyr · w_raw − bias_gyr
```

`A_gyr` already folds in the accel↔gyro misalignment, so calibrated gyro readings are
expressed in the (corrected) accelerometer frame — that's the "tilt" fix. `gyro_residual_deg2`
is a quality check: it should drop by ~1–2 orders of magnitude (e.g. 12.9 → 0.28 on the
reference dataset).

## Tuning

Edit `MotionConfig` / `generate_poses` in `robot_motion.py`:

- `home_q` — safe home joint config for your cell. **Validate waypoints in URSim first** so
  the arm doesn't hit anything; the defaults are conservative UR5 values.
- `joint_vel` (0.9 rad/s) — must keep mid-move gyro rate well above the 0.13 rad/s standstill
  threshold; lower it for safety but not too far.
- `dwell_s` (3 s) — standstill per pose; needs > 0.6 s at 100 Hz (the 60-sample window).
  Longer is better for the accelerometer's static averaging; 3 s is comfortable.
- `initial_stillness_s` (25 s) — long static hold at the start (imu_tk recipe, ~15–30 s) used
  to seed bias estimates and the static-detection threshold; recorded as standstill window −1.
- pose list — more distinct orientations = better observability. The default is 24 poses
  (~4.5 min total incl. the initial hold); add more `w1_tilts`/`w3_spins`/`bs_variants` for a
  longer, higher-quality run (the recipe recommends up to 36–50).

If calibration warns about too few static poses, increase dwell or check that moves are
actually completing (watch the `[robot] pose N/M reached` log lines).

## Assumptions / notes

- Glasses are mounted **rigidly** to the tool flange (any fixed orientation is fine).
- `IMURecorder` emits accel in m/s² and gyro in rad/s — already the units `imu-calib` wants.
- Recorder runs at ~200 Hz; the default `--rate 100` downsamples to match the reference
  datasets and the hardcoded 60-sample standstill window. The converter reports the detected
  per-stream rate so you can sanity-check.
