#!/usr/bin/env python3
"""Plot measured CSV data, never substitute invented values for missing measurements."""
import argparse
import csv
import math
from pathlib import Path
import statistics

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('csv_file', type=Path)
    p.add_argument('--out-dir', type=Path, required=True)
    p.add_argument('--start', type=float, help='Start of selected process window, logger-relative seconds')
    p.add_argument('--end', type=float, help='End of selected process window, logger-relative seconds')
    p.add_argument('--target-mm-s', type=float, help='Process target; requires explicit start and end')
    args = p.parse_args()
    if any(v is not None and not math.isfinite(v) for v in (args.start, args.end, args.target_mm_s)):
        p.error('All numeric arguments must be finite')
    if args.start is not None and args.end is not None and args.start >= args.end:
        p.error('start must precede end')
    if args.target_mm_s is not None and (args.start is None or args.end is None or args.target_mm_s < 0):
        p.error('Target comparison requires a manually verified process window (--start and --end) and nonnegative target')
    with args.csv_file.open(newline='') as f:
        rows = list(csv.DictReader(f))
    if not rows:
        p.error('CSV has no measured data')
    if 'time_s' not in rows[0] or 'tcp_speed_m_s' not in rows[0]:
        p.error('Use experiment_logger measured CSV, not tracker planned-cost CSV')
    def number(row, key):
        try:
            v = float(row[key])
            return v if math.isfinite(v) else math.nan
        except (KeyError, ValueError, TypeError):
            return math.nan
    rows = [r for r in rows if math.isfinite(number(r, 'time_s')) and
            (args.start is None or number(r, 'time_s') >= args.start) and
            (args.end is None or number(r, 'time_s') <= args.end)]
    if not rows:
        p.error('No samples in selected time window')
    t = [number(r, 'time_s') for r in rows]
    if any(b <= a for a, b in zip(t, t[1:])):
        p.error('CSV timestamps are not strictly increasing')
    args.out_dir.mkdir(parents=True, exist_ok=True)
    def plot(name, label, series, target=None):
        fig, ax = plt.subplots(figsize=(9, 4.5))
        for key, title, scale in series:
            ax.plot(t, [number(r, key) * scale for r in rows], label=title)
        if target is not None:
            ax.axhline(target, linestyle='--', label='Specified process target')
        ax.set(xlabel='Elapsed simulation time (s)', ylabel=label, title=name.replace('_', ' ').title())
        ax.grid(alpha=0.25)
        if len(series) > 1 or target is not None:
            ax.legend()
        fig.tight_layout()
        fig.savefig(args.out_dir / (name + '.png'), dpi=160)
        plt.close(fig)
    plot('tcp_speed', 'Speed (mm/s)', [('tcp_speed_m_s', 'Measured-state FK/Jacobian', 1000)], args.target_mm_s)
    plot('joint_velocity', 'Joint velocity (rad/s)', [(f'fr3_joint{i}_rad_s', f'J{i}', 1) for i in range(1, 8)])
    plot('joint_acceleration', 'Estimated acceleration (rad/s²)', [(f'fr3_joint{i}_rad_s2', f'J{i}', 1) for i in range(1, 8)])
    plot('minimum_singular_value', 'Scaled minimum singular value', [('min_sigma', 'Sigma min', 1)])
    plot('condition_number', 'Condition number (finite samples)', [('condition_number', 'Condition number', 1)])
    plot('joint_margin', 'Minimum margin (rad)', [('min_joint_margin_rad', 'Joint margin', 1)])
    plot('path_distance', 'Geometric path distance (mm)', [('path_distance_m', 'Path distance', 1000)])
    plot('orientation_error', 'Nominal orientation error (rad)', [('nominal_orientation_error_rad', 'Orientation error', 1)])
    def finite(key, scale=1):
        return [number(r, key) * scale for r in rows if math.isfinite(number(r, key))]
    def report(key, scale=1):
        vals = finite(key, scale)
        return (f'n={len(vals)}/{len(rows)}, mean={statistics.fmean(vals):.8g}, '
                f'min={min(vals):.8g}, max={max(vals):.8g}') if vals else 'unavailable'
    lines = [f'Source: {args.csv_file}', f'Window: {t[0]:.6f} to {t[-1]:.6f} s, {len(t)} samples',
             'Statistics are sample-based, not time-weighted. Whole-trial data may include approach and idle.',
             f'TCP speed (mm/s): {report("tcp_speed_m_s", 1000)}',
             f'Minimum scaled sigma: {report("min_sigma")}',
             f'Condition number (finite): {report("condition_number")}',
             f'Infinite condition samples: {sum(str(r.get("condition_number", "")).lower() in ("inf", "+inf", "infinity", "+infinity") for r in rows)}',
             f'Joint margin (rad): {report("min_joint_margin_rad")}',
             f'Geometric path distance (mm): {report("path_distance_m", 1000)}',
             f'Nominal orientation error (rad): {report("nominal_orientation_error_rad")}',
             'Velocity sources: ' + ', '.join(f'{k}={sum(r.get("velocity_source") == k for r in rows)}' for k in ('reported','finite_difference','missing'))]
    for i in range(1, 8):
        v = finite(f'fr3_joint{i}_rad_s')
        lines.append(f'J{i} max absolute velocity (rad/s): {max(map(abs, v)):.8g}' if v else f'J{i} max velocity: unavailable')
    speed = finite('tcp_speed_m_s', 1000)
    if args.target_mm_s is not None and speed:
        rmse = math.sqrt(statistics.fmean((v - args.target_mm_s)**2 for v in speed))
        lines.append(f'Selected-window speed RMSE vs {args.target_mm_s:g} mm/s: {rmse:.8g} mm/s')
    summary = '\n'.join(lines) + '\n'
    (args.out_dir / 'summary.txt').write_text(summary, encoding='utf-8')
    print(summary)
    print(f'Plots: {args.out_dir}')


if __name__ == '__main__':
    main()
