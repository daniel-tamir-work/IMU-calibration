"""
End-to-end IMU calibration pipeline for the AR glasses.

Steps:
  1. Start recording the glasses' IMU over adb (background).
  2. Drive the UR arm through a choreography of orientations separated by standstills.
  3. Stop recording once the robot reports completion.
  4. Resample the interleaved log into the synchronized format imu-calib needs.
  5. Run the calibration and write a JSON correction (+ optional diagnostic plots).

Mount the glasses rigidly on the robot tool flange before running. The arm only needs
to produce clean rotations and standstills; the calibration is self-contained and does
not depend on the robot<->sensor frame.

Examples:
  # Against URSim on this machine, glasses on the default adb device:
  python3 run_pipeline.py --out-dir runs/run1 --plot

  # Against a real UR controller + a specific glasses device:
  python3 run_pipeline.py --robot-ip 192.168.1.10 \
      --device-id c4d59cd1 --out-dir runs/run1

  # Skip the robot/recording and just (re)process an existing raw log:
  python3 run_pipeline.py --reprocess runs/run1/raw_imu.log --out-dir runs/run1
"""

from __future__ import annotations

import argparse
import os
import sys
import time

import convert_log
from record_imu import ImuRecorder
from robot_motion import MotionConfig, run_motion


def main() -> int:
    parser = argparse.ArgumentParser(description="Run the full AR-glasses IMU calibration pipeline.")
    parser.add_argument("--robot-ip", default="127.0.0.1", help="UR controller / URSim IP.")
    parser.add_argument("--device-id", default=None, help="adb device id of the glasses (optional).")
    parser.add_argument("--rate", type=float, default=200.0,
                        help="Resample rate in Hz (recorder runs ~200 Hz; 200 preserves full resolution).")
    parser.add_argument("--dwell", type=float, default=3.0, help="Standstill seconds per pose.")
    parser.add_argument("--ik", action="store_true",
                        help="Pure-rotation choreography about the IMU point (TCP) via IK, with "
                             "reachability/safety checks, instead of the fixed joint-space poses.")
    parser.add_argument("--step", action="store_true",
                        help="Require user confirmation before executing each pose.")
    parser.add_argument("--tcp-offset", default="-0.05296,-0.04614,0.07384",
                        help="IMU pose in the flange frame as 'x,y,z[,rx,ry,rz]' (m, rad); "
                             "rotations happen about this point (used with --ik). "
                             "Default: -0.05296,-0.04614,0.07384 (x=-52.96mm, y=-46.14mm, z=73.84mm), "
                             "matching the Polyscope GUI TCP.")
    parser.add_argument("--out-dir", default="runs/latest", help="Directory for all outputs.")
    parser.add_argument("--reprocess", default=None,
                        help="Skip robot+recording; convert+calibrate this existing raw log.")
    parser.add_argument("--no-imu", action="store_true",
                        help="Skip IMU recording and calibration; only run the robot choreography.")
    args = parser.parse_args()

    os.makedirs(args.out_dir, exist_ok=True)
    raw_path = os.path.join(args.out_dir, "raw_imu.log")
    sync_path = os.path.join(args.out_dir, "imu_sync.log")
    robot_log = os.path.join(args.out_dir, "robot_state.csv")

    if args.reprocess:
        raw_path = args.reprocess
    else:
        # 1. Start the robot motion. It will move to Home, then pause.
        cfg = MotionConfig(robot_ip=args.robot_ip, dwell_s=args.dwell, use_ik=args.ik)
        
        # Parse the hardcoded/provided TCP offset
        vals = [float(v) for v in args.tcp_offset.split(",")]
        if len(vals) == 3:
            vals += [0.0, 0.0, 0.0]
        if len(vals) != 6:
            parser.error("--tcp-offset must have 3 or 6 comma-separated values")
        cfg.tcp_offset = vals
            
        # We pass the recorder to run_motion so it can start recording *after* the robot reaches Home
        recorder = None if args.no_imu else ImuRecorder(device_id=args.device_id, raw_path=raw_path)
        run_motion(cfg, state_log_path=robot_log, step=args.step, recorder=recorder)

        if args.no_imu:
            print("[pipeline] DONE. Choreography finished (IMU recording skipped).")
            return 0

        time.sleep(1.0)  # tail so the final standstill is fully captured
        n = recorder.stop()
        if n == 0:
            print("[pipeline] aborting: no IMU samples captured.")
            return 1

    print("[pipeline] converting raw log to synchronized format...")
    convert_log.convert(raw_path, sync_path, args.rate)

    print("[pipeline] launching original imu-calib interactive script...")
    import subprocess
    original_script = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "imu-calib", "calibrate_real_imu.py"))
    
    # We need to ensure matplotlib uses a GUI backend (QtAgg) so the plots actually show up
    # instead of throwing the "FigureCanvasAgg is non-interactive" warning.
    # We use TkAgg as the backend now that python3-tk is installed.
    env = os.environ.copy()
    env["MPLBACKEND"] = "TkAgg"
    
    subprocess.run([
        sys.executable, original_script,
        "--file", sync_path,
        "--sampling_frequency", str(int(args.rate))
    ], env=env)
    print(f"\n[pipeline] DONE. Original script finished.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
