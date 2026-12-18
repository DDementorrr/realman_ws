#!/usr/bin/env python3
"""对照迁移前关节路径表达式与核心及兼容入口。"""

import math
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src' / 'inspection_core'))
sys.path.insert(0, str(ROOT / 'src' / 'inspection_pkg'))

from inspection_core.joint_paths import (
    dense_joint_path,
    ordered_joint_positions,
    turning_points as core_turning_points,
)
from inspection_core.viewpoints import meets_view_standoff as core_meets_view_standoff
from inspection_pkg.inspection_safety import (
    NAMES,
    STEP,
    dense_path,
    meets_view_standoff,
    ordered,
    turning_points,
)


def legacy_ordered(names, positions):
    """保留迁移前按 RM65 顺序整理反馈的实现作为参考。"""
    if len(names) != len(positions) or len(set(names)) != len(names):
        raise ValueError('Invalid joint names/positions')
    joints = np.array([dict(zip(names, positions))[name] for name in NAMES], dtype=float)
    if joints.shape != (6,) or not np.isfinite(joints).all():
        raise ValueError('Six finite arm joints required')
    return joints


def legacy_dense_path(start, points, max_step=STEP):
    """保留迁移前以最大单关节变化决定插值段数的实现。"""
    start = legacy_ordered(NAMES, start)
    path = [start.copy()]
    for point in points:
        goal = legacy_ordered(NAMES, point)
        count = max(1, math.ceil(float(np.max(abs(goal - start))) / max_step))
        path.extend(np.linspace(start, goal, count + 1)[1:])
        start = goal
    return path


def legacy_turning_points(start, points, tolerance=1e-8):
    """保留迁移前只压缩同向共线采样点的表达式。"""
    path = [legacy_ordered(NAMES, start)]
    for point in points:
        joints = legacy_ordered(NAMES, point)
        if np.max(abs(joints - path[-1])) <= tolerance:
            continue
        path.append(joints)
        while len(path) >= 3:
            first, middle, last = path[-3:]
            direction = last - first
            length_squared = float(direction @ direction)
            if length_squared <= tolerance * tolerance:
                break
            fraction = float((middle - first) @ direction / length_squared)
            error = np.max(abs(middle - (first + fraction * direction)))
            if not 0 <= fraction <= 1 or error > tolerance:
                break
            path.pop(-2)
    return path


def compare_paths(reference, actual):
    """逐项比较返回容器、顺序、NumPy dtype 和数值。"""
    assert type(actual) is type(reference)
    assert len(actual) == len(reference)
    for expected, found in zip(reference, actual):
        assert type(found) is type(expected)
        assert found.dtype == expected.dtype
        np.testing.assert_array_equal(found, expected)


def compare_exception(reference, actual, expected_type):
    """确认旧实现和新入口对坏输入抛出相同异常类型。"""
    for function in (reference, actual):
        try:
            function()
        except Exception as exc:
            assert type(exc) is expected_type, type(exc)
        else:
            raise AssertionError(f'expected {expected_type.__name__}')


def main():
    """覆盖关节次序、输入边界、压缩规则、距离边界和路径加密。"""
    names = list(reversed(NAMES)) + ['gripper']
    positions = list(range(6, 0, -1)) + [0.25]
    expected = legacy_ordered(names, positions)
    for found in (ordered(names, positions),
                  ordered_joint_positions(names, positions, NAMES)):
        assert found.dtype == expected.dtype
        np.testing.assert_array_equal(found, expected)

    generic_order = ('shoulder', 'elbow')
    generic_positions = ordered_joint_positions(
        ['elbow', 'shoulder'], [0.2, 0.1], generic_order)
    np.testing.assert_array_equal(generic_positions, [0.1, 0.2])
    assert len(dense_joint_path([0.0, 0.0], [[STEP, 0.0]],
                                generic_order, STEP)) == 2
    generic_turns = core_turning_points(
        [0.0, 0.0], [[STEP, 0.0]], generic_order)
    assert len(generic_turns) == 2
    np.testing.assert_array_equal(generic_turns[-1], [STEP, 0.0])

    invalid_names = [
        (NAMES[:-1], [0.0] * 5, KeyError),
        (NAMES + ['joint1'], [0.0] * 7, ValueError),
        (NAMES, [0.0] * 5 + [float('inf')], ValueError),
        (NAMES[:-1] + ['gripper'], [0.0] * 6, KeyError),
    ]
    for input_names, input_positions, error_type in invalid_names:
        compare_exception(
            lambda: legacy_ordered(input_names, input_positions),
            lambda: ordered(input_names, input_positions), error_type)

    start = np.zeros(6)
    goals = [np.array([0.5 * STEP, 0.0, 0, 0, 0, 0]),
             np.array([STEP, -2 * STEP, 0.0, 0.0, 0.0, 0.0]),
             -np.array([STEP, -2 * STEP, 0.0, 0.0, 0.0, 0.0])]
    for max_step in (STEP, np.nextafter(STEP, 0.0), np.nextafter(STEP, np.inf)):
        reference = legacy_dense_path(start, goals, max_step)
        compare_paths(reference, dense_path(start, goals, max_step))
        compare_paths(reference, dense_joint_path(start, goals, NAMES, max_step))
        steps = np.max(np.abs(np.diff(np.asarray(reference), axis=0)), axis=1)
        assert np.all(steps <= max_step + 1e-12)
    compare_paths(legacy_dense_path(start, goals), dense_path(start, goals))
    compare_paths(legacy_dense_path(start, []), dense_path(start, []))
    nonfinite_goal = np.array([0.0, 0.0, np.nan, 0.0, 0.0, 0.0])
    compare_exception(lambda: legacy_dense_path(start, [nonfinite_goal]),
                      lambda: dense_path(start, [nonfinite_goal]), ValueError)

    endpoint = np.array([1.0, -2.0, 3.0, 0.0, 0.5, -1.0])
    collinear = np.linspace(start, endpoint, 300)
    detour = [start, endpoint, endpoint + [0, 1, 0, 0, 0, 0], endpoint]
    reverse = [start, endpoint, start]
    tolerance = 0.01
    on_tolerance = [start, np.array([1.0, tolerance, 0, 0, 0, 0]),
                    np.array([2.0, 0.0, 0, 0, 0, 0])]
    above_tolerance = [start, np.array([1.0, tolerance + 1e-6, 0, 0, 0, 0]),
                       np.array([2.0, 0.0, 0, 0, 0, 0])]
    for points in ([], collinear, detour, reverse, on_tolerance, above_tolerance):
        reference = legacy_turning_points(start, points, tolerance)
        compare_paths(reference, turning_points(start, points, tolerance))
        compare_paths(reference, core_turning_points(start, points, NAMES, tolerance))
    assert len(turning_points(start, collinear, tolerance)) == 2
    assert len(turning_points(start, reverse, tolerance)) == 3
    assert len(turning_points(start, on_tolerance, tolerance)) == 2
    assert len(turning_points(start, above_tolerance, tolerance)) == 3
    compare_paths(legacy_turning_points(start, []), turning_points(start, []))
    compare_exception(lambda: legacy_turning_points(start, [nonfinite_goal]),
                      lambda: turning_points(start, [nonfinite_goal]), ValueError)

    for distance, tilt, minimum in ((0.39, 0.0, 0.4), (0.4, 30.0, 0.4),
                                    (0.4 - 1e-9, 60.0, 0.4),
                                    (0.4 - 1.01e-9, 0.0, 0.4)):
        expected_standoff = float(distance) >= float(minimum) - 1e-9
        assert meets_view_standoff(distance, tilt, minimum) == expected_standoff
        assert core_meets_view_standoff(distance, minimum, 1e-9) == expected_standoff

    print('PASS: legacy joint ordering/path differential and standoff boundary checks')


if __name__ == '__main__':
    main()
