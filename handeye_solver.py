#!/usr/bin/env python3
"""Solve eye-in-hand hand-eye calibration from recorded samples."""

from __future__ import annotations

import argparse
import json
import math
import pathlib
from dataclasses import dataclass
from typing import Iterable, List, Tuple

import numpy as np

try:
    import cv2
except ImportError as exc:  # pragma: no cover
    raise RuntimeError('OpenCV (cv2) is required for hand-eye solving.') from exc


@dataclass
class Transform:
    translation: np.ndarray
    rotation: np.ndarray

    @staticmethod
    def from_dict(data: dict) -> 'Transform':
        t = np.asarray(data['translation'], dtype=float).reshape(3,)
        q = np.asarray(data['rotation'], dtype=float).reshape(4,)
        return Transform(t, quaternion_to_matrix(q))


def quaternion_to_matrix(q: np.ndarray) -> np.ndarray:
    x, y, z, w = q
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm == 0:
        raise ValueError('Zero-length quaternion encountered')
    x /= norm
    y /= norm
    z /= norm
    w /= norm
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )

def load_samples(path: pathlib.Path) -> Tuple[List[Transform], List[Transform]]:
    with path.open('r', encoding='utf-8') as infile:
        samples = json.load(infile)

    robot_list: List[Transform] = []
    target_list: List[Transform] = []
    for idx, sample in enumerate(samples):
        try:
            robot_list.append(Transform.from_dict(sample['robot']))
            target_list.append(Transform.from_dict(sample['target']))
        except KeyError as exc:
            raise ValueError(f'Missing key {exc} in sample #{idx}') from exc

    if len(robot_list) < 3:
        raise ValueError('Need at least 3 samples for hand-eye calibration')

    return robot_list, target_list


def to_cv_format(transforms: Iterable[Transform]) -> Tuple[List[np.ndarray], List[np.ndarray]]:
    rotations: List[np.ndarray] = []
    translations: List[np.ndarray] = []
    for tf in transforms:
        rotations.append(tf.rotation)
        translations.append(tf.translation.reshape(3, 1))
    return rotations, translations


def solve_handeye(
    robot: List[Transform],
    target: List[Transform],
    method: int,
) -> Tuple[np.ndarray, np.ndarray]:
    r_gripper2base, t_gripper2base = to_cv_format(robot)
    r_target2cam, t_target2cam = to_cv_format(target)

    R, t = cv2.calibrateHandEye(
        r_gripper2base,
        t_gripper2base,
        r_target2cam,
        t_target2cam,
        method=method,
    )
    return R, t.reshape(3,)


def matrix_to_quaternion(R: np.ndarray) -> np.ndarray:
    return np.array(cv2.RQDecomp3x3(R)[1])  # type: ignore[no-untyped-call]


def rotation_matrix_to_quaternion(R: np.ndarray) -> np.ndarray:
    q = np.empty(4)
    trace = np.trace(R)
    if trace > 0:
        s = math.sqrt(trace + 1.0) * 2
        q[3] = 0.25 * s
        q[0] = (R[2, 1] - R[1, 2]) / s
        q[1] = (R[0, 2] - R[2, 0]) / s
        q[2] = (R[1, 0] - R[0, 1]) / s
    else:
        i = np.argmax(np.diag(R))
        if i == 0:
            s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
            q[3] = (R[2, 1] - R[1, 2]) / s
            q[0] = 0.25 * s
            q[1] = (R[0, 1] + R[1, 0]) / s
            q[2] = (R[0, 2] + R[2, 0]) / s
        elif i == 1:
            s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
            q[3] = (R[0, 2] - R[2, 0]) / s
            q[0] = (R[0, 1] + R[1, 0]) / s
            q[1] = 0.25 * s
            q[2] = (R[1, 2] + R[2, 1]) / s
        else:
            s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
            q[3] = (R[1, 0] - R[0, 1]) / s
            q[0] = (R[0, 2] + R[2, 0]) / s
            q[1] = (R[1, 2] + R[2, 1]) / s
            q[2] = 0.25 * s
    return q / np.linalg.norm(q)


def format_transform(R: np.ndarray, t: np.ndarray) -> str:
    q = rotation_matrix_to_quaternion(R)
    return (
        f"Translation (m): [{t[0]:+.6f}, {t[1]:+.6f}, {t[2]:+.6f}]\n"
        f"Quaternion (x y z w): [{q[0]:+.6f}, {q[1]:+.6f}, {q[2]:+.6f}, {q[3]:+.6f}]"
    )


METHOD_MAP = {
    'tsai': cv2.CALIB_HAND_EYE_TSAI,
    'park': cv2.CALIB_HAND_EYE_PARK,
    'horaud': cv2.CALIB_HAND_EYE_HORAUD,
    'andreff': cv2.CALIB_HAND_EYE_ANDREFF,
}


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description='Solve eye-in-hand hand-eye calibration.')
    parser.add_argument(
        '--input', '-i',
        type=pathlib.Path,
        default=pathlib.Path('handeye_samples.json'),
        help='JSON file produced by handeye_sampler.py',
    )
    parser.add_argument(
        '--method', '-m',
        choices=METHOD_MAP.keys(),
        default='tsai',
        help='Calibration algorithm to use',
    )
    parser.add_argument(
        '--save-yaml',
        type=pathlib.Path,
        default=None,
        help='Optional output YAML file for effector->camera transform',
    )
    return parser.parse_args()


def save_yaml(path: pathlib.Path, R: np.ndarray, t: np.ndarray) -> None:
    q = rotation_matrix_to_quaternion(R)
    data = {
        'translation': {'x': float(t[0]), 'y': float(t[1]), 'z': float(t[2])},
        'rotation': {'x': float(q[0]), 'y': float(q[1]), 'z': float(q[2]), 'w': float(q[3])},
        'rotation_matrix': R.tolist(),
    }
    path.write_text(json.dumps(data, indent=2), encoding='utf-8')


def main() -> None:
    args = parse_args()
    robot, target = load_samples(args.input)
    method = METHOD_MAP[args.method]
    R, t = solve_handeye(robot, target, method)
    print('=== Hand-eye calibration result (effector -> camera) ===')
    print(format_transform(R, t))
    print('Rotation matrix:')
    np.set_printoptions(precision=6, suppress=True)
    print(R)

    if args.save_yaml:
        save_yaml(args.save_yaml, R, t)
        print(f'Saved transform to {args.save_yaml}')


if __name__ == '__main__':
    main()
