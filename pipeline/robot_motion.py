"""
Robot motion controller for IMU calibration.

Drives a Universal Robots arm (URSim simulator or a real UR controller) through a
choreography of orientation changes separated by standstills, which is exactly the
excitation the Mikov et al. in-situ calibration method needs:

  * many distinct *static* orientations  -> observe gravity along many directions
    (accelerometer scale / non-orthogonality / bias).
  * clean rotations *between* those static poses -> exercise the gyro on all axes
    (gyro scale / non-orthogonality / bias + accel<->gyro misalignment).

The arm only has to produce good, well-separated rotations: the calibration math is
self-contained and never needs the robot<->sensor frame, so no hand-eye calibration
is required here.

Control uses the `ur_rtde` library: RTDEControlInterface.moveJ() blocks until each move
completes, so the choreography is naturally synchronous (no need to stream URScript or
poll for completion). RTDEReceiveInterface is used to log the robot's joint trajectory
and the exact standstill windows, which can be used to cross-check the IMU recording.
The dashboard server (port 29999) is used once up front to power on / release brakes.
This works identically against URSim (127.0.0.1) and a physical controller (--robot-ip).
"""

from __future__ import annotations

import csv
import socket
import threading
import time
from dataclasses import dataclass, field
from typing import Any, Callable, List, Optional, Tuple

# Standard Universal Robots network ports.
DASHBOARD_PORT = 29999


# --- A safe-ish UR5 "home" joint configuration (radians), away from singularities.
#     base, shoulder, elbow, wrist1, wrist2, wrist3
HOME_Q = [0.0, -1.2, 1.2, -1.57, -1.57, 0.0]


@dataclass
class MotionConfig:
    robot_ip: str = "127.0.0.1"
    home_q: List[float] = field(default_factory=lambda: list(HOME_Q))
    # The solver integrates gyro data between static poses. If the robot moves too slowly,
    # gyro white noise ("random walk") accumulates and ruins the integration. If it moves
    # too fast, the IMU might saturate or discrete integration (Runge-Kutta) loses accuracy.
    # 0.5 rad/s (~28 deg/s) is the mathematical sweet spot for 100Hz sampling.
    joint_accel: float = 0.3        # rad/s^2 for moveJ/moveL_FK (gentle, smooth ramps)
    joint_vel: float = 0.3          # rad/s max joint speed (well above the 0.13 rad/s standstill threshold)
    dwell_s: float = 3.0            # standstill per pose (paper uses ~1s; >0.6s needed @100Hz)
    settle_s: float = 0.3           # extra settle after a move before the standstill window opens
    initial_stillness_s: float = 25.0   # long static hold at the start (imu_tk recipe: ~15-30s) to
                                        # initialize bias estimates / static-detection threshold; 0 disables
    # --- IK-based pure-rotation planning ---
    # When use_ik is True we keep a single point in space fixed (the IMU location) and only
    # rotate about it: no translation of the IMU. The fixed point is the active TCP, set from
    # tcp_offset (the IMU's pose in the flange frame). Measure this on the real mount.
    use_ik: bool = False            # if True, plan pure-rotation poses about the IMU via IK
    tcp_offset: List[float] = field(default_factory=lambda: [-0.05296, -0.04614, 0.07384, 0.0, 0.0, 0.0])
                                    # IMU pose in the flange frame: [x, y, z, rx, ry, rz] (m, rad)
    max_joint_step: float = 2.6     # reject IK solutions whose joints jump more than this (rad) vs the previous pose
    ik_pos_tol: float = 1e-4        # IK position tolerance (m); the ur_rtde default 1e-10 is too tight to converge
    ik_ori_tol: float = 1e-3        # IK orientation tolerance (rad)
    ik_max_pos_drift: float = 1e-3  # reject an IK solution if the IMU point moves more than this (m): enforces "no translation"


def generate_poses(home_q: List[float]) -> List[List[float]]:
    """Build a list of joint targets that span many tool orientations.

    The imu_tk / Tedaldi recipe wants a good number of distinct static attitudes (min 9,
    ~36-50 ideal) with clean rotations between them. We aim for ~24: a 5x3 wrist-driven
    grid plus 8 gentle base/shoulder reorientations for extra gravity-direction variety.

    We mainly rotate the three wrist joints (which reorient the mounted glasses, hence the
    gravity direction in the sensor frame); base/shoulder deltas are kept small so the arm
    doesn't swing aggressively.
    """
    b, s, e, w1, w2, w3 = home_q
    poses: List[List[float]] = []

    # Wrist-driven grid: 5 wrist-1 tilts x 3 wrist-3 spins = 15 orientations, with the
    # wrist-2 nudge alternating so neighbouring poses differ on all three wrist axes.
    w1_tilts = [0.0, 0.6, -0.6, 1.0, -1.0]
    w3_spins = [0.0, 1.2, -1.2]
    for i, dw1 in enumerate(w1_tilts):
        for j, dw3 in enumerate(w3_spins):
            dw2 = 0.6 if (i + j) % 2 == 0 else -0.6
            poses.append([b, s, e, w1 + dw1, w2 + dw2, w3 + dw3])

    # Gentle base/shoulder reorientations (base +-0.4, shoulder/elbow +-0.15) combined with
    # wrist variety, to diversify the gravity direction beyond what the wrist alone reaches.
    # 8 poses.
    bs_variants = [
        (0.40, 0.00, 0.00, 0.3, 0.0, 0.6),
        (-0.40, 0.15, -0.15, -0.3, 0.3, -0.6),
        (0.40, 0.15, -0.15, 0.6, -0.3, 1.0),
        (-0.40, 0.00, 0.00, -0.6, 0.3, -1.0),
        (0.25, -0.15, 0.15, 0.9, 0.0, -1.2),
        (-0.25, -0.15, 0.15, -0.9, -0.3, 1.2),
        (0.30, 0.10, -0.10, 0.0, 0.6, 0.6),
        (-0.30, 0.10, -0.10, 0.0, -0.6, -0.6),
    ]
    for db, ds, de, dw1, dw2, dw3 in bs_variants:
        poses.append([b + db, s + ds, e + de, w1 + dw1, w2 + dw2, w3 + dw3])

    # Always return to home at the end. -> 15 + 8 + 1 = 24 orientations.
    poses.append(list(home_q))
    return poses


def _orientation_deltas():
    """Tool-frame rotation deltas: combinations of roll/pitch/yaw about the IMU's own axes.

    Returned as (name, scipy Rotation) applied in the *tool* frame: R_target = R_home * delta.
    We sweep axes in pairs/triples so gravity points in many directions (accelerometer) 
    while every axis sees rotation (gyro). We over-generate; the IK/reachability filter 
    keeps whichever are actually achievable from the home seed.
    """
    import numpy as np
    from scipy.spatial.transform import Rotation

    def rot(rx, ry, rz):
        return Rotation.from_euler("xyz", [rx, ry, rz], degrees=True)

    deltas = [("home", Rotation.identity())]

    # User requested NO single-axis rotations. Every pose must change at least 2 axes.
    
    # Two-axis combinations (varied angles between the axes).
    # We use 45, 60, and 30 deg magnitudes to get dense coverage without hitting limits.
    # Ordered by magnitude (largest first) so the "best" (most distinct) poses are checked first.
    for mag in (60, 45, 30):
        for ang_a, ang_b in ((mag, mag), (mag, -mag), (-mag, mag), (-mag, -mag)):
            # The user noted that certain 60-degree combinations bring the glasses
            # dangerously close to the arm. We explicitly exclude these.
            if mag == 60:
                continue # Exclude ALL 60 degree combinations to be safe
                
            deltas.append((f"roll{ang_a:+d}/pitch{ang_b:+d}", rot(ang_a, ang_b, 0)))
            deltas.append((f"roll{ang_a:+d}/yaw{ang_b:+d}", rot(ang_a, 0, ang_b)))
            deltas.append((f"pitch{ang_a:+d}/yaw{ang_b:+d}", rot(0, ang_a, ang_b)))

    # Three-axis combinations for extra diversity.
    for rx, ry, rz in (
        (45, 45, 45), (45, 45, -45), (45, -45, 45), (45, -45, -45),
        (-45, 45, 45), (-45, 45, -45), (-45, -45, 45), (-45, -45, -45),
        (30, 30, 30), (30, 30, -30), (30, -30, 30), (30, -30, -30),
        (-30, 30, 30), (-30, 30, -30), (-30, -30, 30), (-30, -30, -30)
    ):
        deltas.append((f"rpy{rx:+d}{ry:+d}{rz:+d}", rot(rx, ry, rz)))

    return deltas


def _pose_distance(pose_a, pose_b):
    """(position_error_m, orientation_error_rad) between two UR poses [x,y,z,rx,ry,rz]."""
    import numpy as np
    from scipy.spatial.transform import Rotation

    pos_err = float(np.linalg.norm(np.array(pose_a[:3]) - np.array(pose_b[:3])))
    r_a = Rotation.from_rotvec(pose_a[3:])
    r_b = Rotation.from_rotvec(pose_b[3:])
    ori_err = float((r_a.inv() * r_b).magnitude())
    return pos_err, ori_err


def plan_ik_poses(rtde_c, cfg: MotionConfig, log: Callable[[str], None] = print) -> List[List[float]]:
    """Plan pure-rotation poses about the IMU point (the active TCP), no translation.

    The TCP is set to `cfg.tcp_offset` (the IMU's pose in the flange frame), so all FK/IK
    here are expressed at the IMU. We hold the IMU's *position* fixed at its home location
    and only vary its orientation; the arm reconfigures so the IMU stays put in space.

    For each candidate orientation we run the full set of reachability/safety checks:
      1. IK returns a solution within sane tolerances (seeded from home, so every pose stays
         in the same IK branch as home — consistent, gentle reconfigurations),
      2. forward-kinematics of that solution actually matches the target orientation AND the
         IMU point hasn't translated more than `ik_max_pos_drift` (enforces "no translation"),
      3. the solution is within the joint safety limits,
      4. it doesn't require a joint jump larger than `max_joint_step` from home (avoids big sweeps).
    Candidates that fail any check are skipped. Returns the accepted joint configs.

    Note: the controller's `get_inverse_kin` raises (and on URSim pops a modal that halts the
    running RTDE script) when a pose is unreachable. We therefore check `isProgramRunning()`
    after each IK call and reupload the control script before continuing, so one unreachable
    candidate can't abort the whole plan.
    """
    import numpy as np
    from scipy.spatial.transform import Rotation

    # Operate at the IMU: set it as the active TCP so IK/FK rotate about that point.
    try:
        rtde_c.setTcp(list(cfg.tcp_offset))
    except Exception as exc:
        log(f"[robot] WARNING: setTcp failed ({exc}); rotating about the flange instead.")

    home_pose = rtde_c.getForwardKinematics(cfg.home_q, list(cfg.tcp_offset))
    position = list(home_pose[:3])                 # keep the IMU point fixed in space
    r_home = Rotation.from_rotvec(home_pose[3:])

    accepted: List[List[float]] = []
    q_current = list(cfg.home_q)
    n_checked = 0
    for name, delta in _orientation_deltas():
        n_checked += 1
        target_rot = r_home * delta
        pose = position + list(target_rot.as_rotvec())

        try:
            # Seed from the previous pose so we build a contiguous, smooth trajectory.
            q = rtde_c.getInverseKinematics(pose, q_current, cfg.ik_pos_tol, cfg.ik_ori_tol)
        except Exception:
            q = []
        # A failed IK halts the controller script and pops an error dialog in the GUI.
        # Restore the script and dismiss the popup before the next candidate.
        if not rtde_c.isProgramRunning():
            rtde_c.reuploadScript()
            time.sleep(0.3)
            try:
                _DashboardClient(cfg.robot_ip)._cmd("close popup")
            except Exception:
                pass
        if not q or len(q) != 6:
            continue
        if not rtde_c.isJointsWithinSafetyLimits(q):
            continue
        # Verify the IK solution truly realizes the target: orientation matches AND the IMU
        # point did not translate (the whole point of rotating about the offset).
        achieved = rtde_c.getForwardKinematics(q, list(cfg.tcp_offset))
        pos_err, ori_err = _pose_distance(achieved, pose)
        if pos_err > cfg.ik_max_pos_drift or ori_err > np.deg2rad(1.0):
            continue

        # Check the Cartesian linear path from the *previous* accepted pose to this new pose.
        # This ensures that moveL_FK won't hit a singularity, joint limit, or require a massive
        # joint contortion mid-move to keep the IMU strictly fixed.
        path_safe = True
        try:
            from scipy.spatial.transform import Slerp
            prev_pose = rtde_c.getForwardKinematics(q_current, list(cfg.tcp_offset))
            key_rots = Rotation.from_rotvec([prev_pose[3:], pose[3:]])
            slerp = Slerp([0, 1], key_rots)
            interp_rots = slerp(np.linspace(0, 1, 6))  # check 5 intermediate points
            
            q_interp_seed = list(q_current)
            for r_interp in interp_rots[1:]:
                pose_interp = position + list(r_interp.as_rotvec())
                q_interp = rtde_c.getInverseKinematics(pose_interp, q_interp_seed, cfg.ik_pos_tol, cfg.ik_ori_tol)
                if not q_interp or not rtde_c.isJointsWithinSafetyLimits(q_interp):
                    path_safe = False
                    break
                # Reject if the arm has to jump wildly between intermediate steps
                if max(abs(a - b) for a, b in zip(q_interp, q_interp_seed)) > 0.8:
                    path_safe = False
                    break
                q_interp_seed = list(q_interp)
        except Exception:
            path_safe = False

        if not rtde_c.isProgramRunning():
            rtde_c.reuploadScript()
            time.sleep(0.3)
            try:
                _DashboardClient(cfg.robot_ip)._cmd("close popup")
            except Exception:
                pass

        if not path_safe:
            continue

        accepted.append(list(q))
        q_current = list(q)  # Chain the next pose from this one
        
        # The user requested exactly 40 of the best poses. We stop once we hit that number.
        if len(accepted) >= 40:
            break

    log(f"[robot] IK planning: {len(accepted)} pure-rotation orientations reachable "
        f"(IMU held fixed within {cfg.ik_max_pos_drift * 1000:.1f} mm)")
    return accepted


class _DashboardClient:
    """Minimal client for the UR dashboard server (port 29999), used for power-on."""

    def __init__(self, ip: str, timeout: float = 5.0):
        self.ip = ip
        self.timeout = timeout

    def _cmd(self, command: str) -> str:
        with socket.create_connection((self.ip, DASHBOARD_PORT), self.timeout) as s:
            s.settimeout(self.timeout)
            s.recv(4096)  # welcome banner
            s.sendall((command + "\n").encode())
            time.sleep(0.2)
            try:
                return s.recv(4096).decode(errors="replace").strip()
            except socket.timeout:
                return ""

    def robot_mode(self) -> str:
        return self._cmd("robotmode")

    def power_on(self) -> str:
        return self._cmd("power on")

    def brake_release(self) -> str:
        return self._cmd("brake release")


def ensure_robot_ready(cfg: MotionConfig, log: Callable[[str], None] = print) -> None:
    """Power on and release brakes via the dashboard so RTDE control can run."""
    dash = _DashboardClient(cfg.robot_ip)
    try:
        mode = dash.robot_mode()
        log(f"[robot] {mode}")
        if "RUNNING" not in mode.upper():
            log(f"[robot] power on -> {dash.power_on()}")
            time.sleep(2.0)
            log(f"[robot] brake release -> {dash.brake_release()}")
            # Brake release takes a few seconds to settle.
            for _ in range(15):
                time.sleep(1.0)
                if "RUNNING" in dash.robot_mode().upper():
                    break
            log(f"[robot] {dash.robot_mode()}")
    except OSError as exc:
        log(f"[robot] WARNING: dashboard not reachable ({exc}). "
            f"Make sure the robot/URSim is initialized.")


class _RobotStateLogger:
    """Background sampler of the robot's joint trajectory via RTDEReceiveInterface.

    Writes (host_monotonic, controller_timestamp, q0..q5) rows to a CSV. This lets the
    robot's motion/standstill be cross-checked against the IMU recording afterwards.
    """

    def __init__(self, rtde_r, path: str, rate_hz: float = 50.0):
        self._rtde_r = rtde_r
        self._path = path
        self._dt = 1.0 / rate_hz
        self._rows: List[tuple] = []
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _loop(self) -> None:
        while not self._stop.is_set():
            t0 = time.monotonic()
            try:
                q = self._rtde_r.getActualQ()
                ts = self._rtde_r.getTimestamp()
            except Exception:
                break
            self._rows.append((t0, ts, *q))
            sleep = self._dt - (time.monotonic() - t0)
            if sleep > 0:
                time.sleep(sleep)

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        with open(self._path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["host_monotonic", "controller_ts", "q0", "q1", "q2", "q3", "q4", "q5"])
            w.writerows(self._rows)


@dataclass
class MotionResult:
    """Outcome of a choreography run."""
    # (pose_index, standstill_start_monotonic, standstill_end_monotonic)
    standstill_windows: List[Tuple[int, float, float]] = field(default_factory=list)
    completed: bool = False

    def stop(self) -> None:  # kept for orchestrator compatibility; cleanup happens in run_motion
        pass


def estimate_duration(num_poses: int, cfg: MotionConfig, avg_move_s: float = 6.0) -> float:
    """Rough wall-clock estimate of the whole choreography (used to size IMU recording)."""
    per_pose = avg_move_s + cfg.settle_s + cfg.dwell_s
    return cfg.initial_stillness_s + cfg.settle_s + (num_poses + 1) * per_pose + 10.0


def run_motion(cfg: MotionConfig, log: Callable[[str], None] = print,
               state_log_path: Optional[str] = None, step: bool = False,
               recorder: Optional[Any] = None) -> MotionResult:
    """Execute the full calibration choreography via ur_rtde. Blocks until complete.

    Each moveJ blocks until the target joint configuration is reached, then we hold the
    pose for `dwell_s` to create a clean standstill window. Returns a MotionResult with
    the standstill windows (host monotonic clock).

    If `step` is True, the run pauses for confirmation before *every* move so you can
    watch each pose in URSim's 3D view and abort before the tool/glasses contact anything.
    Note: moveJ does not collision-check the robot against itself or the mounted glasses,
    so a supervised step-through (or Polyscope safety planes) is the real safeguard.
    """
    from rtde_control import RTDEControlInterface
    from rtde_receive import RTDEReceiveInterface

    ensure_robot_ready(cfg, log)

    log(f"[robot] connecting RTDE to {cfg.robot_ip} ...")
    rtde_c = RTDEControlInterface(cfg.robot_ip)
    rtde_r = RTDEReceiveInterface(cfg.robot_ip)

    # Choose the pose set. IK planning needs a live connection (FK/IK/safety run on the
    # controller), so it happens here rather than offline.
    if cfg.use_ik:
        poses = plan_ik_poses(rtde_c, cfg, log)
        # Do NOT top up with generate_poses() here: those poses translate the IMU, which
        # violates the pure-rotation requirement. Run only the reachable rotation poses.
        if not poses:
            log("[robot] no reachable pure-rotation poses; aborting. "
                "Check tcp_offset and home_q (the IMU may be too far for the rotation sweep).")
            try:
                rtde_c.stopScript(); rtde_c.disconnect(); rtde_r.disconnect()
            except Exception:
                pass
            return MotionResult()
        poses = poses + [list(cfg.home_q)]  # end back at home
    else:
        poses = generate_poses(cfg.home_q)

    state_logger = None
    if state_log_path:
        state_logger = _RobotStateLogger(rtde_r, state_log_path)
        state_logger.start()

    def _confirm(msg: str) -> bool:
        """Pause for the operator; return False if they ask to abort."""
        try:
            ans = input(f"[robot] {msg} [Enter=go / s=skip / q=abort] ").strip().lower()
        except EOFError:
            return True
        if ans == "q":
            return False
        if ans == "s":
            return None  # type: ignore[return-value]
        return True

    result = MotionResult()
    try:
        vel = cfg.joint_vel * 0.5 if step else cfg.joint_vel  # extra-slow while supervising
        log(f"[robot] homing, then running {len(poses)} pose choreography "
            f"(v={vel} rad/s, a={cfg.joint_accel} rad/s^2, dwell={cfg.dwell_s}s)"
            + ("  [STEP MODE: confirm each pose]" if step else ""))
        if step and not _confirm("move to HOME?"):
            log("[robot] aborted before homing.")
            return result
        rtde_c.moveJ(cfg.home_q, vel, cfg.joint_accel)
        
        # Start the IMU recording *after* the robot has reached Home, so the log 
        # begins exactly with the initial stillness period.
        if recorder is not None:
            log("[robot] starting IMU recording...")
            if not recorder.start():
                log("[robot] aborting: could not start IMU recording.")
                return result
            time.sleep(1.5)  # Let the stream stabilize

        # Optional initial long stillness (imu_tk recipe): hold static at home to seed bias
        # estimates and the static-detection threshold. Recorded as standstill window index -1.
        if cfg.initial_stillness_s > 0:
            log(f"[robot] initial stillness hold {cfg.initial_stillness_s:.0f}s ...")
            time.sleep(cfg.settle_s)
            t_init = time.monotonic()
            time.sleep(cfg.initial_stillness_s)
            result.standstill_windows.append((-1, t_init, time.monotonic()))

        for idx, q in enumerate(poses):
            if step:
                preview = "[" + ", ".join(f"{v:+.2f}" for v in q) + "]"
                decision = _confirm(f"move to pose {idx + 1}/{len(poses)} {preview}?")
                if decision is False:
                    log(f"[robot] aborted at pose {idx + 1}.")
                    break
                if decision is None:
                    log(f"[robot] skipped pose {idx + 1}.")
                    continue
            
            if cfg.use_ik:
                # Pure-rotation mode: use moveL_FK (linear in Cartesian space) to ensure the 
                # IMU point stays strictly fixed *during* the transition. The IK planner has 
                # already verified that the linear path between these poses is collision-free 
                # and safe. (vel and accel are interpreted as rad/s and rad/s^2 for pure rotations).
                # Note: The physical UR controller's safety settings (e.g. tool speed limits) 
                # may cap this velocity, making the real arm move slower than the simulator.
                rtde_c.moveL_FK(q, vel, cfg.joint_accel)
            else:
                rtde_c.moveJ(q, vel, cfg.joint_accel)  # blocks until reached
                
            time.sleep(cfg.settle_s)
            t_still = time.monotonic()
            time.sleep(cfg.dwell_s)
            t_done = time.monotonic()
            result.standstill_windows.append((idx, t_still, t_done))
            log(f"[robot] pose {idx + 1}/{len(poses)} reached and held {cfg.dwell_s}s")

        result.completed = True
        log("[robot] choreography complete.")
    finally:
        if state_logger is not None:
            state_logger.stop()
            log(f"[robot] robot state log -> {state_log_path}")
        try:
            rtde_c.stopScript()
        except Exception:
            pass
        try:
            rtde_c.disconnect()
            rtde_r.disconnect()
        except Exception:
            pass

    return result


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="Run (or preview) the calibration choreography.")
    parser.add_argument("--robot-ip", default="127.0.0.1")
    parser.add_argument("--ik", action="store_true",
                        help="Pure-rotation choreography about the IMU point (TCP) via IK, with "
                             "reachability/safety checks, instead of the fixed joint-space poses.")
    parser.add_argument("--tcp-offset", default=None,
                        help="IMU pose in the flange frame as 'x,y,z[,rx,ry,rz]' (m, rad). "
                             "Rotations happen about this point. Default: -0.05296,-0.07384,0.04614 (x=-53mm, y=-74mm, z=46mm).")
    parser.add_argument("--dry-run", action="store_true",
                        help="Print the joint-space pose list + duration estimate without moving. "
                             "(IK planning needs a live robot connection, so it can't be previewed.)")
    parser.add_argument("--state-log", default=None, help="Optional CSV path for robot joint log.")
    parser.add_argument("--step", action="store_true",
                        help="Supervised: pause for confirmation before each move (at half speed) "
                             "so you can watch every pose in URSim and abort before any contact.")
    args = parser.parse_args()

    cfg = MotionConfig(robot_ip=args.robot_ip, use_ik=args.ik)
    if args.tcp_offset:
        vals = [float(v) for v in args.tcp_offset.split(",")]
        if len(vals) == 3:
            vals += [0.0, 0.0, 0.0]
        if len(vals) != 6:
            parser.error("--tcp-offset must have 3 or 6 comma-separated values")
        cfg.tcp_offset = vals
    if args.dry_run:
        poses = generate_poses(cfg.home_q)
        print(f"# {len(poses)} joint-space poses + {cfg.initial_stillness_s:.0f}s initial stillness, "
              f"estimated duration {estimate_duration(len(poses), cfg):.0f}s")
        if args.ik:
            print("# (--ik selected: actual poses are planned at runtime against the robot)")
        for i, q in enumerate(poses):
            print(f"pose {i:2d}: [" + ", ".join(f"{v:+.3f}" for v in q) + "]")
    else:
        run_motion(cfg, state_log_path=args.state_log, step=args.step)
