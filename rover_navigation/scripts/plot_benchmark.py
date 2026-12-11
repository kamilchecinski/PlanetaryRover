#!/usr/bin/env python3
"""Generate a portfolio-ready A/B comparison figure from run_mission.py telemetry CSVs."""

import argparse
import csv
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.patches as patches
import matplotlib.pyplot as plt


def load_csv(path: str) -> dict:
    cols = {k: [] for k in ['sim_time_s', 'x', 'y', 'z', 'roll_deg', 'pitch_deg']}
    with open(path, newline='', encoding='utf-8') as f:
        for row in csv.DictReader(f):
            for k in cols:
                cols[k].append(float(row[k]))
    return cols


def draw_arena(ax) -> None:
    """Draw planetary_terrain.sdf geometry in world XY coordinates."""
    # Elevated plateau: center (13.5, 0.0), size 7.0 x 12.0 -> x=[10.0, 17.0], y=[-6.0, 6.0]
    ax.add_patch(patches.Rectangle(
        (10.0, -6.0), 7.0, 12.0,
        facecolor='#e8dfc8', edgecolor='#8c7d5b', linewidth=1.2, zorder=1,
        label='Elevated Plateau (z = 1.2 m)',
    ))
    # Safe 10 deg ramp: x=[3.19, 10.0], y=[2.2, 5.8]
    ax.add_patch(patches.Rectangle(
        (3.19, 2.2), 6.81, 3.6,
        facecolor='#b7e4c7', edgecolor='#2d6a4f', linewidth=1.2, zorder=2,
        label='Safe Ramp (10°)',
    ))
    # Hazard 28 deg ridge: x=[7.62, 10.0], y=[-3.3, 0.3]
    ax.add_patch(patches.Rectangle(
        (7.62, -3.3), 2.38, 3.6,
        facecolor='#f8ad9d', edgecolor='#c1121f', linewidth=1.2, hatch='///', zorder=2,
        label='Hazard Ridge (28°, Lethal)',
    ))

    # Boulders from planetary_terrain.sdf
    boulders = [
        (8.5, 1.25, 0.45),
        (4.0, -5.0, 0.55),
        (1.5, 5.5, 0.50),
        (13.0, 2.2, 0.50),
        (14.5, -2.5, 0.55),
        (-4.5, 1.0, 0.60),
    ]
    for i, (bx, by, br) in enumerate(boulders):
        ax.add_patch(patches.Circle(
            (bx, by), br, facecolor='#6c757d', edgecolor='#343a40', zorder=3,
            label='Boulders' if i == 0 else None,
        ))

    # Start & mission waypoints
    ax.scatter([0.0], [0.0], c='#212529', s=70, marker='s', zorder=6, label='Start (0, 0)')
    ax.scatter(
        [12.5, 14.2], [0.0, -0.2],
        c='#ffb703', edgecolors='#000000', s=150, marker='*', zorder=7,
        label='Mission Waypoints (WP1, WP2)',
    )
    ax.annotate('WP1', (12.5, 0.0), textcoords='offset points', xytext=(-14, 10), fontsize=8, fontweight='bold')
    ax.annotate('WP2', (14.2, -0.2), textcoords='offset points', xytext=(6, -12), fontsize=8, fontweight='bold')


def main() -> None:
    parser = argparse.ArgumentParser(description='Plot A/B Nav2 benchmark telemetry.')
    parser.add_argument('--slope-csv', required=True, help='Telemetry CSV for SlopeLayer run.')
    parser.add_argument('--baseline-csv', required=True, help='Telemetry CSV for Baseline run.')
    parser.add_argument(
        '--output',
        default=os.path.expanduser('~/rover_ws/src/planetary_rover/docs/benchmark_comparison.png'),
        help='Output PNG file path.',
    )
    args = parser.parse_args()

    slope = load_csv(args.slope_csv)
    base = load_csv(args.baseline_csv)

    os.makedirs(os.path.dirname(args.output), exist_ok=True)

    fig = plt.figure(figsize=(14, 6.2), dpi=180)
    gs = fig.add_gridspec(2, 2, width_ratios=[1.35, 1.0], hspace=0.32, wspace=0.24)

    # Left: Top-down XY Trajectory
    ax_xy = fig.add_subplot(gs[:, 0])
    draw_arena(ax_xy)
    ax_xy.plot(
        base['x'], base['y'],
        color='#d62828', linestyle='--', linewidth=2.0, zorder=4,
        label='Baseline ObstacleLayer (TIMEOUT, 0/2)',
    )
    ax_xy.plot(
        slope['x'], slope['y'],
        color='#0077b6', linewidth=2.4, zorder=5,
        label='Custom C++ SlopeLayer (SUCCEEDED, 2/2)',
    )
    ax_xy.set_title('Autonomous Trajectory over Planetary Terrain Arena', fontsize=11, fontweight='bold')
    ax_xy.set_xlabel('World X (m)')
    ax_xy.set_ylabel('World Y (m)')
    ax_xy.set_xlim(-2.5, 17.5)
    ax_xy.set_ylim(-7.5, 7.2)
    ax_xy.set_aspect('equal', adjustable='box')
    ax_xy.grid(True, linestyle=':', alpha=0.5)
    ax_xy.legend(loc='upper center', bbox_to_anchor=(0.5, -0.14), fontsize=7.5, framealpha=0.95, ncol=2)

    # Top-Right: Elevation Z(t)
    ax_z = fig.add_subplot(gs[0, 1])
    ax_z.plot(slope['sim_time_s'], slope['z'], color='#0077b6', linewidth=2.0, label='SlopeLayer')
    ax_z.plot(base['sim_time_s'], base['z'], color='#d62828', linestyle='--', linewidth=1.8, label='Baseline')
    ax_z.axhline(1.2, color='#8c7d5b', linestyle=':', linewidth=1.2, label='Plateau Height (1.2 m)')
    ax_z.set_title('Elevation Profile (z)', fontsize=10, fontweight='bold')
    ax_z.set_ylabel('Elevation z (m)')
    ax_z.set_ylim(-0.1, 1.45)
    ax_z.grid(True, linestyle=':', alpha=0.5)
    ax_z.legend(loc='upper left', fontsize=8)

    # Bottom-Right: Absolute Pitch |pitch|(t)
    ax_p = fig.add_subplot(gs[1, 1], sharex=ax_z)
    ax_p.plot(
        slope['sim_time_s'], [abs(p) for p in slope['pitch_deg']],
        color='#0077b6', linewidth=2.0, label='SlopeLayer |Pitch|',
    )
    ax_p.plot(
        base['sim_time_s'], [abs(p) for p in base['pitch_deg']],
        color='#d62828', linestyle='--', linewidth=1.8, label='Baseline |Pitch|',
    )
    ax_p.axhline(10.0, color='#2d6a4f', linestyle=':', linewidth=1.2, label='Safe Ramp Incline (10°)')
    ax_p.axhline(20.0, color='#c1121f', linestyle='-.', linewidth=1.1, label='Traversability Limit (20°)')
    ax_p.set_title('Chassis Pitch Magnitude |θ|', fontsize=10, fontweight='bold')
    ax_p.set_xlabel('Simulation Time (s)')
    ax_p.set_ylabel('|Pitch| (deg)')
    ax_p.set_ylim(-1.0, 23.0)
    ax_p.grid(True, linestyle=':', alpha=0.5)
    ax_p.legend(loc='upper right', fontsize=8)

    fig.suptitle(
        'Planetary Rover Nav2 A/B Benchmark: Custom C++ SlopeLayer vs. Standard ObstacleLayer',
        fontsize=12.5, fontweight='bold', y=0.98,
    )
    fig.savefig(args.output, bbox_inches='tight')
    print(f'Saved benchmark figure to: {args.output}')


if __name__ == '__main__':
    main()