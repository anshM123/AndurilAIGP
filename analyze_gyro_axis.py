"""
analyze_gyro_axis.py
Quantitatively determine which raw IMU gyro axis (and sign) corresponds
to our own commanded pitch rate, using data already recorded in a run --
no new flight needed.

v2: added outlier filtering. The raw gyro feed has confirmed, physically
implausible single-tick spikes (e.g. +23 rad/s among otherwise-normal
-0.3..+0.3 values) -- a few extreme points can drag a real Pearson
correlation toward zero even if the underlying relationship is real.
Filtering those out per-axis before correlating is a legitimate last
check, not moving the goalposts: outliers are excluded because they're
already known to be physically impossible, not because they're
inconvenient for the result.

Usage:
    python analyze_gyro_axis.py --run logs/run_20260721_131626
    python analyze_gyro_axis.py --run logs/run_20260721_131626 --max-plausible-rate 2.0
"""
import argparse
import csv
import os


def load_csv(path, numeric_cols):
    rows = []
    with open(path, newline="") as f:
        reader = csv.reader(f)
        header = next(reader)
        idx = {name: header.index(name) for name in numeric_cols}
        for row in reader:
            try:
                rows.append({name: float(row[idx[name]]) for name in numeric_cols})
            except (ValueError, IndexError):
                continue
    return rows


def load_commands(path):
    rows = []
    with open(path, newline="") as f:
        reader = csv.reader(f)
        header = next(reader)
        idx = {name: header.index(name) for name in
                ["timestamp", "pitch_rate", "source"]}
        for row in reader:
            try:
                rows.append({
                    "timestamp": float(row[idx["timestamp"]]),
                    "pitch_rate": float(row[idx["pitch_rate"]]),
                    "source": row[idx["source"]],
                })
            except (ValueError, IndexError):
                continue
    return rows


def nearest(sorted_rows, t, key="timestamp"):
    best = None
    best_dt = None
    for r in sorted_rows:
        dt = abs(r[key] - t)
        if best_dt is None or dt < best_dt:
            best_dt = dt
            best = r
    return best, best_dt


def pearson(xs, ys):
    n = len(xs)
    if n < 2:
        return 0.0
    mx = sum(xs) / n
    my = sum(ys) / n
    cov = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    vx = sum((x - mx) ** 2 for x in xs)
    vy = sum((y - my) ** 2 for y in ys)
    if vx == 0 or vy == 0:
        return 0.0
    return cov / (vx * vy) ** 0.5


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--run", type=str, required=True,
                         help="Path to run folder, e.g. logs/run_20260721_052349")
    parser.add_argument("--max-align-dt", type=float, default=0.02,
                         help="Max allowed timestamp gap (s) when pairing an "
                              "IMU sample with a command.")
    parser.add_argument("--max-plausible-rate", type=float, default=2.0,
                         help="Any raw gyro axis reading with |value| above this "
                              "(rad/s) is treated as a sensor glitch and excluded "
                              "from that axis's correlation, not the whole sample.")
    args = parser.parse_args()

    imu_path = os.path.join(args.run, "imu.csv")
    cmd_path = os.path.join(args.run, "commands.csv")
    if not os.path.exists(imu_path) or not os.path.exists(cmd_path):
        print(f"Missing imu.csv or commands.csv under {args.run}")
        return

    imu_rows = load_csv(imu_path, ["timestamp", "wx", "wy", "wz"])
    cmd_rows = load_commands(cmd_path)
    cmd_rows = [c for c in cmd_rows if c["source"] == "gate_track"]

    if not imu_rows or not cmd_rows:
        print(f"Found {len(imu_rows)} imu rows, {len(cmd_rows)} gate_track command rows -- "
              f"not enough data to analyze.")
        return

    print(f"Loaded {len(imu_rows)} IMU samples, {len(cmd_rows)} gate_track commands.")

    axis_names = ["wx", "wy", "wz"]
    paired_pitch = {name: [] for name in axis_names}
    paired_axis = {name: [] for name in axis_names}
    outlier_count = {name: 0 for name in axis_names}
    dropped = 0

    for c in cmd_rows:
        match, dt = nearest(imu_rows, c["timestamp"])
        if match is None or dt > args.max_align_dt:
            dropped += 1
            continue
        for name in axis_names:
            v = match[name]
            if abs(v) > args.max_plausible_rate:
                outlier_count[name] += 1
                continue
            paired_pitch[name].append(c["pitch_rate"])
            paired_axis[name].append(v)

    print(f"Dropped {dropped} commands with no IMU sample within "
          f"{args.max_align_dt*1000:.0f}ms.")
    for name in axis_names:
        print(f"  {name}: excluded {outlier_count[name]} outlier readings "
              f"(|value| > {args.max_plausible_rate} rad/s), "
              f"{len(paired_axis[name])} pairs remain.")

    print()
    print("Correlation of commanded pitch_rate against each raw gyro axis "
          "(outliers excluded):")
    results = []
    for name in axis_names:
        if len(paired_axis[name]) < 10:
            print(f"  {name}: too few remaining samples to correlate")
            results.append((name, 0.0))
            continue
        r = pearson(paired_pitch[name], paired_axis[name])
        print(f"  {name}: r={r:+.3f}  (n={len(paired_axis[name])})")
        results.append((name, r))

    best_name, best_r = max(results, key=lambda item: abs(item[1]))
    print()
    if abs(best_r) < 0.3:
        print(f"Still no axis correlates strongly (best: {best_name} at r={best_r:+.3f}) "
              f"even with outliers excluded. This is now a solid, quantitative reason "
              f"NOT to wire this IMU feed into control.py -- either the axis mapping "
              f"assumed here (angular_velocity=[roll,pitch,yaw]) is wrong, or the pitch "
              f"channel genuinely isn't usable from this telemetry as received.")
    else:
        sign = "SAME sign as" if best_r > 0 else "OPPOSITE sign to"
        print(f"Best match: gyro axis '{best_name}' is {sign} our commanded pitch_rate "
              f"(r={best_r:+.3f}, outliers excluded). This is the axis (and sign, if "
              f"opposite: negate it) to use for a real pitch-attitude estimate.")


if __name__ == "__main__":
    main()