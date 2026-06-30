"""
IMU recording wrapper.

Runs the already-deployed IMURecorder binary on the AR glasses over `adb` and captures
its stdout (interleaved `gyro,ts,x,y,z` / `accel,ts,x,y,z` lines at ~200 Hz) into a raw
log file. Recording runs in a background thread so the orchestrator can drive the robot
at the same time, and is stopped cleanly once the motion finishes.

This expects the binary to already exist on the device at /data/local/tmp/imu_recorder
(deploy it once with IMURecorder/build_deploy_run.sh). We do not rebuild here so the
recorder can be started/stopped quickly and repeatedly.
"""

from __future__ import annotations

import subprocess
import threading
import time
from typing import Callable, List, Optional

def _get_default_device() -> Optional[str]:
    """Return the single connected adb device ID, or None if 0 or >1 devices are connected."""
    try:
        out = subprocess.check_output(["adb", "devices"], text=True)
        lines = [line.strip() for line in out.splitlines() if line.strip()]
        # The first line is usually "List of devices attached"
        devices = []
        for line in lines[1:]:
            parts = line.split()
            if len(parts) >= 2 and parts[1] == "device":
                devices.append(parts[0])
        if len(devices) == 1:
            return devices[0]
    except Exception:
        pass
    return None

DEVICE_BINARY = "/data/local/tmp/imu_recorder"


class ImuRecorder:
    def __init__(self, device_id: Optional[str] = None, raw_path: str = "raw_imu.log",
                 binary_path: str = DEVICE_BINARY, log: Callable[[str], None] = print):
        self.device_id = device_id or _get_default_device()
        self.raw_path = raw_path
        self.binary_path = binary_path
        self.log = log
        self._proc: Optional[subprocess.Popen] = None
        self._reader: Optional[threading.Thread] = None
        self._lines: List[str] = []
        self._stop = threading.Event()
        self.start_monotonic: Optional[float] = None

    def _adb(self, *args: str) -> List[str]:
        cmd = ["adb"]
        if self.device_id:
            cmd += ["-s", self.device_id]
        return cmd + list(args)

    def check_device(self) -> bool:
        try:
            out = subprocess.run(self._adb("shell", "test", "-f", self.binary_path),
                                 capture_output=True, timeout=10)
            if out.returncode != 0:
                self.log(f"[imu] ERROR: binary not found on device at {self.binary_path}. "
                         f"Deploy it first (IMURecorder/build_deploy_run.sh).")
                return False
            return True
        except (subprocess.SubprocessError, FileNotFoundError) as exc:
            self.log(f"[imu] ERROR: adb not available or device not connected ({exc}).")
            return False

    def start(self) -> bool:
        if not self.check_device():
            return False
        self.log(f"[imu] starting recorder on device, writing {self.raw_path}")
        # -tt for an interactive-ish shell so killing adb also stops the remote process.
        self._proc = subprocess.Popen(
            self._adb("shell", self.binary_path),
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, bufsize=1,
        )
        self.start_monotonic = time.monotonic()
        self._reader = threading.Thread(target=self._read_loop, daemon=True)
        self._reader.start()
        return True

    def _read_loop(self) -> None:
        assert self._proc is not None and self._proc.stdout is not None
        for line in self._proc.stdout:
            if self._stop.is_set():
                break
            line = line.strip()
            if line.startswith("accel,") or line.startswith("gyro,"):
                self._lines.append(line)

    def stop(self) -> int:
        self._stop.set()
        if self._proc is not None:
            try:
                self._proc.terminate()
                self._proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self._proc.kill()
        if self._reader is not None:
            self._reader.join(timeout=3.0)
        # Also make sure the remote process is gone (adb shell can leave it running).
        try:
            subprocess.run(self._adb("shell", "pkill", "-f", self.binary_path),
                           capture_output=True, timeout=10)
        except (subprocess.SubprocessError, FileNotFoundError):
            pass

        with open(self.raw_path, "w") as f:
            f.write("\n".join(self._lines) + ("\n" if self._lines else ""))
        self.log(f"[imu] captured {len(self._lines)} samples -> {self.raw_path}")
        return len(self._lines)

    @property
    def num_samples(self) -> int:
        return len(self._lines)


def record_for_duration(duration_s: float, device_id: Optional[str] = None,
                        raw_path: str = "raw_imu.log",
                        log: Callable[[str], None] = print) -> int:
    """Standalone helper: record for a fixed duration (used when running without the robot)."""
    rec = ImuRecorder(device_id=device_id, raw_path=raw_path, log=log)
    if not rec.start():
        return 0
    try:
        time.sleep(duration_s)
    finally:
        return rec.stop()


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="Record IMU data from the glasses over adb.")
    parser.add_argument("--duration", type=float, default=30.0, help="Seconds to record.")
    parser.add_argument("--device-id", default=None, help="adb device id (optional).")
    parser.add_argument("--out", default="raw_imu.log", help="Output raw log path.")
    args = parser.parse_args()

    n = record_for_duration(args.duration, args.device_id, args.out)
    print(f"Recorded {n} samples.")
