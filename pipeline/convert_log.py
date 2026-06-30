"""
Convert the IMURecorder raw log into the format imu-calib expects.

IMURecorder emits two interleaved, independently-timestamped streams:

    accel,<timestamp_ns>,<ax>,<ay>,<az>      (m/s^2)
    gyro,<timestamp_ns>,<wx>,<wy>,<wz>       (rad/s)

imu-calib instead wants one synchronized sample per row, space separated:

    ax ay az wx wy wz

and assumes a single uniform sampling frequency. Since accel and gyro arrive on
separate clocks with jitter, we resample both onto a common uniform time grid using
linear interpolation, then write the 6-column file. The chosen grid rate is what you
must pass to imu-calib as --sampling_frequency.

Units already match imu-calib (accel m/s^2 with |a|~9.8 at rest, gyro rad/s), so no
unit conversion is needed.
"""

from __future__ import annotations

import argparse
from typing import Tuple

import numpy as np


def parse_raw_log(path: str) -> Tuple[np.ndarray, np.ndarray]:
    """Parse the interleaved log into (accel, gyro) arrays of shape (N, 4): [t_s, x, y, z]."""
    accel_rows = []
    gyro_rows = []
    with open(path, "r") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            parts = line.split(",")
            if len(parts) != 5:
                continue
            kind = parts[0]
            try:
                t = float(parts[1])
                x, y, z = float(parts[2]), float(parts[3]), float(parts[4])
            except ValueError:
                continue
            if kind == "accel":
                accel_rows.append((t, x, y, z))
            elif kind == "gyro":
                gyro_rows.append((t, x, y, z))

    accel = np.array(accel_rows, dtype=float)
    gyro = np.array(gyro_rows, dtype=float)
    if accel.size == 0 or gyro.size == 0:
        raise ValueError(f"No usable accel/gyro samples found in {path} "
                         f"(accel={len(accel_rows)}, gyro={len(gyro_rows)}).")

    # Android sensor timestamps are in nanoseconds; convert to seconds.
    accel[:, 0] *= 1e-9
    gyro[:, 0] *= 1e-9
    return accel, gyro


def _sort_unique(stream: np.ndarray) -> np.ndarray:
    order = np.argsort(stream[:, 0])
    stream = stream[order]
    # Drop duplicate timestamps (interp requires strictly increasing x).
    _, keep = np.unique(stream[:, 0], return_index=True)
    return stream[np.sort(keep)]


def resample(accel: np.ndarray, gyro: np.ndarray, rate_hz: float) -> np.ndarray:
    """Resample both streams onto a common uniform grid. Returns (M, 6): ax ay az wx wy wz."""
    accel = _sort_unique(accel)
    gyro = _sort_unique(gyro)

    t_start = max(accel[0, 0], gyro[0, 0])
    t_end = min(accel[-1, 0], gyro[-1, 0])
    if t_end <= t_start:
        raise ValueError("Accel and gyro streams do not overlap in time.")

    dt = 1.0 / rate_hz
    grid = np.arange(t_start, t_end, dt)

    out = np.zeros((len(grid), 6))
    for i in range(3):
        out[:, i] = np.interp(grid, accel[:, 0], accel[:, i + 1])      # ax, ay, az
        out[:, i + 3] = np.interp(grid, gyro[:, 0], gyro[:, i + 1])    # wx, wy, wz
    return out


def detected_rate(stream: np.ndarray) -> float:
    diffs = np.diff(np.sort(stream[:, 0]))
    diffs = diffs[diffs > 0]
    if diffs.size == 0:
        return float("nan")
    return 1.0 / np.median(diffs)


def convert(raw_path: str, out_path: str, rate_hz: float, log=print) -> Tuple[int, float]:
    accel, gyro = parse_raw_log(raw_path)
    log(f"[convert] accel samples: {len(accel)} (~{detected_rate(accel):.1f} Hz), "
        f"gyro samples: {len(gyro)} (~{detected_rate(gyro):.1f} Hz)")
    data = resample(accel, gyro, rate_hz)
    np.savetxt(out_path, data, fmt="%.6f", delimiter=" ")
    log(f"[convert] wrote {len(data)} synchronized rows @ {rate_hz:.0f} Hz -> {out_path}")
    return len(data), rate_hz


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Convert IMURecorder log to imu-calib format.")
    parser.add_argument("--raw", required=True, help="Raw interleaved log (from IMURecorder).")
    parser.add_argument("--out", required=True, help="Output synchronized log path.")
    parser.add_argument("--rate", type=float, default=200.0,
                        help="Uniform resample rate in Hz (pass this to imu-calib).")
    args = parser.parse_args()
    convert(args.raw, args.out, args.rate)
