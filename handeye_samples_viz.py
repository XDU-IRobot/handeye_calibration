#!/usr/bin/env python3
"""Visualize hand-eye calibration samples."""

from __future__ import annotations

import argparse
import json
import pathlib
from dataclasses import dataclass
from typing import List

import matplotlib.pyplot as plt
import numpy as np
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401 - required for 3D projection


@dataclass
class Sample:
    robot_translation: np.ndarray
    robot_quaternion: np.ndarray
    target_translation: np.ndarray
    target_quaternion: np.ndarray

    @staticmethod
    def from_dict(data: dict) -> 'Sample':
        robot = data['robot']
        target = data['target']
        return Sample(
            robot_translation=np.array(robot['translation'], dtype=float),
            robot_quaternion=np.array(robot['rotation'], dtype=float),
            target_translation=np.array(target['translation'], dtype=float),
            target_quaternion=np.array(target['rotation'], dtype=float),
        )


def load_samples(path: pathlib.Path) -> List[Sample]:
    with path.open('r', encoding='utf-8') as infile:
        raw = json.load(infile)
    if not raw:
        raise ValueError('No samples found in input file')
    return [Sample.from_dict(sample) for sample in raw]


def plot_translations(ax: plt.Axes, samples: List[Sample], attr: str, title: str) -> None:
    translations = np.array([getattr(sample, attr) for sample in samples])
    ax.plot(translations[:, 0], translations[:, 1], 'o-', label='XY footprint')
    ax.set_xlabel('X [m]')
    ax.set_ylabel('Y [m]')
    ax.set_title(title)
    ax.axis('equal')


def plot_hist(ax: plt.Axes, samples: List[Sample], attr: str, axis_idx: int, title: str) -> None:
    values = np.array([getattr(sample, attr)[axis_idx] for sample in samples])
    ax.hist(values, bins=max(5, len(values) // 2))
    ax.set_title(title)
    ax.set_xlabel('Value')
    ax.set_ylabel('Count')


def quaternion_to_euler_deg(quat: np.ndarray) -> np.ndarray:
    x, y, z, w = quat
    sinr_cosp = 2 * (w * x + y * z)
    cosr_cosp = 1 - 2 * (x * x + y * y)
    roll = np.arctan2(sinr_cosp, cosr_cosp)

    sinp = 2 * (w * y - z * x)
    sinp = np.clip(sinp, -1.0, 1.0)
    pitch = np.arcsin(sinp)

    siny_cosp = 2 * (w * z + x * y)
    cosy_cosp = 1 - 2 * (y * y + z * z)
    yaw = np.arctan2(siny_cosp, cosy_cosp)

    return np.degrees(np.array([roll, pitch, yaw]))


def main() -> None:
    parser = argparse.ArgumentParser(description='Visualize hand-eye samples.')
    parser.add_argument(
        '--input', '-i',
        type=pathlib.Path,
        default=pathlib.Path('handeye_samples.json'),
        help='JSON file produced by handeye_sampler.py',
    )
    parser.add_argument(
        '--show', action='store_true', help='Show plots interactively (default: True)'
    )
    parser.add_argument(
        '--output', '-o', type=pathlib.Path, default=None, help='Optional path to save figure'
    )
    args = parser.parse_args()

    samples = load_samples(args.input)

    fig, axes = plt.subplots(2, 2, figsize=(10, 8))
    plot_translations(axes[0, 0], samples, 'robot_translation', 'Robot footprint (XY)')
    plot_translations(axes[0, 1], samples, 'target_translation', 'Target footprint (XY)')
    plot_hist(axes[1, 0], samples, 'robot_translation', 2, 'Robot Z distribution')
    plot_hist(axes[1, 1], samples, 'target_translation', 2, 'Target Z distribution')
    fig.suptitle('Hand-eye Sample Visualization')
    fig.tight_layout()

    robot_trans = np.array([sample.robot_translation for sample in samples])
    target_trans = np.array([sample.target_translation for sample in samples])

    fig3d = plt.figure(figsize=(12, 5))
    ax_robot = fig3d.add_subplot(121, projection='3d')
    ax_target = fig3d.add_subplot(122, projection='3d')

    ax_robot.plot(robot_trans[:, 0], robot_trans[:, 1], robot_trans[:, 2], 'o-', label='robot')
    ax_robot.set_title('Robot trajectory (XYZ)')
    ax_robot.set_xlabel('X [m]')
    ax_robot.set_ylabel('Y [m]')
    ax_robot.set_zlabel('Z [m]')
    ax_robot.legend()

    ax_target.plot(target_trans[:, 0], target_trans[:, 1], target_trans[:, 2], 'o-', color='tab:orange', label='target')
    ax_target.set_title('Target trajectory (XYZ)')
    ax_target.set_xlabel('X [m]')
    ax_target.set_ylabel('Y [m]')
    ax_target.set_zlabel('Z [m]')
    ax_target.legend()

    robot_euler = np.array([quaternion_to_euler_deg(sample.robot_quaternion) for sample in samples])
    target_euler = np.array([quaternion_to_euler_deg(sample.target_quaternion) for sample in samples])
    indices = np.arange(1, len(samples) + 1)

    fig_euler, (ax_robot_euler, ax_target_euler) = plt.subplots(2, 1, figsize=(10, 8), sharex=True)
    ax_robot_euler.plot(indices, robot_euler[:, 0], label='roll')
    ax_robot_euler.plot(indices, robot_euler[:, 1], label='pitch')
    ax_robot_euler.plot(indices, robot_euler[:, 2], label='yaw')
    ax_robot_euler.set_ylabel('Angle [deg]')
    ax_robot_euler.set_title('Robot orientation vs sample index')
    ax_robot_euler.legend(loc='upper right')

    ax_target_euler.plot(indices, target_euler[:, 0], label='roll')
    ax_target_euler.plot(indices, target_euler[:, 1], label='pitch')
    ax_target_euler.plot(indices, target_euler[:, 2], label='yaw')
    ax_target_euler.set_xlabel('Sample index')
    ax_target_euler.set_ylabel('Angle [deg]')
    ax_target_euler.set_title('Target orientation vs sample index')
    ax_target_euler.legend(loc='upper right')
    fig_euler.tight_layout()

    if args.output:
        fig.savefig(args.output, dpi=200)
        print(f'Saved figure to {args.output}')

    if args.show or not args.output:
        plt.show()


if __name__ == '__main__':
    main()
