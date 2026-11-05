#!/usr/bin/env python3
"""Render the native adaptive-lie CSVs; never substitutes plots for assertions."""
import argparse
import csv
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

JOINTS = [f'{leg}_{part}_joint' for leg in ('FL', 'FR', 'RL', 'RR') for part in ('hip', 'thigh', 'calf')]


def read(path):
    with path.open() as stream:
        rows = [row for row in csv.DictReader(stream) if 9.5 <= float(row['time']) <= 17]
    def col(key):
        return np.array([float(row[key]) for row in rows])
    return rows, col


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--results', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    summary = json.loads((args.results / 'summary.json').read_text())
    plt.rcParams.update({'font.size': 10, 'axes.grid': True, 'grid.alpha': .2})
    fig, axes = plt.subplots(3, 2, figsize=(13, 10), sharex=True, constrained_layout=True)
    series = [('legacy-rl', 'Legacy RL', '#b45309'), ('idle-d4', 'Adaptive RL', '#2563eb'),
              ('stand-d4', 'Adaptive stand', '#059669'), ('axis0-s1-p0-d4', 'Adaptive walk', '#9333ea')]
    for name, label, color in series:
        rows, col = read(args.results / (name + '.csv'))
        t = col('time') - 10
        axes[0, 0].plot(t, col('base_height') * 100, label=label, color=color)
        axes[0, 1].plot(t, col('tilt_deg'), color=color)
        axes[1, 0].plot(t, np.max(np.abs([col(j + '_joint_tau') if j + '_joint_tau' in rows[0] else col(j + '_tau') for j in JOINTS]), axis=0), color=color)
        axes[1, 1].plot(t, col('limit_violation'), color=color)
        axes[2, 0].plot(t, sum(col(leg + '_contact') for leg in ('FL', 'FR', 'RL', 'RR')), color=color, alpha=.7)
        if name == 'idle-d4':
            phases = ['idle', 'braking', 'stabilizing', 'descending', 'settling', 'unloading', 'completed']
            axes[2, 1].step(t, [phases.index(row['lie_phase']) for row in rows], where='post', color=color)
            axes[2, 1].set_yticks(range(len(phases)), phases)
    for axis, title in zip(axes.flat, ['Base height (cm)', 'Body tilt (deg)', 'Peak joint torque (Nm)',
                                       'Actual joint-limit violation (rad)', 'Feet in contact', 'Adaptive RL phase']):
        axis.set_title(title)
        axis.axvline(0, color='#475569', linestyle=':', linewidth=1)
    axes[1, 1].axhline(.01, color='#dc2626', linestyle='--', linewidth=1)
    axes[2, 0].set_ylim(0, 4.2)
    axes[0, 0].legend(loc='upper right', fontsize=9)
    for axis in axes[-1]:
        axis.set_xlabel('Seconds after B')
    fig.suptitle(f'D2 adaptive lie-down | {summary["passed"]}/{summary["qualified"]} dynamics cases | 20 ms delay examples')
    fig.savefig(args.output / 'adaptive-lie-comparison-20261010.png', dpi=150)
    fig.savefig(args.output / 'adaptive-lie-comparison-20261010.svg')
    plt.close(fig)
    rows, col = read(args.results / 'idle-d4.csv')
    passive = next(float(row['time']) - 10 for row in rows if row['state'] == 'Passive')
    fig, axes = plt.subplots(4, 3, figsize=(13, 11), sharex=True, constrained_layout=True)
    for axis, joint in zip(axes.flat, JOINTS):
        axis.plot(col('time') - 10, col(joint + '_q'), label='Measured', color='#2563eb')
        # The immediate issued target makes the takeover and kinematic limits visible.
        axis.plot(col('time') - 10, col(joint + '_command_q'), label='Command', color='#b45309', linestyle='--')
        axis.set_title(joint.replace('_joint', ''))
        axis.set_ylabel('rad')
        axis.axvspan(passive, 7, color='#94a3b8', alpha=.12)
    axes[0, 0].legend()
    for axis in axes[-1]:
        axis.set_xlabel('Seconds after B')
    fig.suptitle('All 12 joints | Adaptive idle RL | gray: Passive, Kp=0 (position target ignored)')
    fig.savefig(args.output / 'adaptive-lie-joints-20261010.png', dpi=150)
    plt.close(fig)
    (args.output / 'adaptive-lie-validation-20261010.json').write_text(json.dumps(summary, indent=2) + '\n')


if __name__ == '__main__':
    main()
