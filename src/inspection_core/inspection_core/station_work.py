"""环境无关的站间移动请求、反馈和交接条件。

模块只校验任务契约，不发送 ROS/DDS 命令。时间值必须来自调用方提供的同一时钟，
反馈时效和到站容差也由所选 backend/profile 显式提供。
"""
from dataclasses import dataclass
from math import isfinite
from numbers import Real


@dataclass(frozen=True)
class StationMove:
    """单次站间移动请求。路径点为 x/y [m]、yaw [rad]、竖直位置 [m]。"""

    station: int
    # 请求坐标系中的 x/y [m]、yaw [rad]、竖直位置 [m]，不是机体系速度。
    path: tuple[tuple[float, float, float, float], ...]
    frame: str = 'world'


@dataclass(frozen=True)
class StationFeedback:
    """backend 最近一次收到的底盘位姿与停稳状态。"""

    pose: tuple[float, float, float, float]
    # 与 transfer 的 clock 使用相同时间基准，不能混用 ROS time 和 wall time。
    received_s: float
    settled: bool
    mode: str


@dataclass(frozen=True)
class StationResult:
    """动作结果状态；只有 arrived 且反馈通过复核才允许上层继续。"""

    state: str
    feedback: StationFeedback | None = None
    detail: str = ''


def _is_finite_real(value):
    try:
        return isinstance(value, Real) and not isinstance(value, bool) and isfinite(value)
    except OverflowError:
        return False


def is_finite_four_vector(values):
    try:
        return len(values) == 4 and all(_is_finite_real(value) for value in values[:4])
    except (TypeError, KeyError):
        return False


def transfer(request, backend, *, transport_ready, clock, timeout, cancelled=lambda: False,
             freshness_s, tolerances):
    """检查移动请求并确认 backend 报告了新鲜、停稳且到位的反馈。

    ``tolerances`` 依次对应 x、y、yaw、竖直位置，必须提供四个有限、非负值。
    移动开始后，取消、超时、反馈过期或位置不符都会调用 ``backend.stop()``。
    """
    if (not isinstance(request, StationMove) or request.frame != 'world'
            or not isinstance(request.path, (tuple, list)) or not request.path
            or not all(is_finite_four_vector(point) for point in request.path)):
        return StationResult('invalid_request')
    if (not is_finite_four_vector(tolerances) or any(tol < 0 for tol in tolerances)
            or not _is_finite_real(timeout) or timeout < 0
            or not _is_finite_real(freshness_s) or freshness_s < 0):
        return StationResult('invalid_request', detail='invalid_transfer_limits')
    if not transport_ready:
        return StationResult('arm_not_stowed')
    if cancelled():
        return StationResult('cancelled')
    # backend.travel 接收绝对截止时刻，因而与此处必须共用一个单调时钟。
    start = clock()
    if not _is_finite_real(start):
        return StationResult('invalid_request', detail='invalid_transfer_deadline')
    deadline = float(start) + float(timeout)
    if not _is_finite_real(deadline):
        return StationResult('invalid_request', detail='invalid_transfer_deadline')
    result = backend.travel(request, deadline, cancelled)
    if result.state != 'arrived':
        if result.state in ('cancelled', 'timeout', 'stale_feedback', 'not_at_station'):
            backend.stop()
        return result
    feedback = result.feedback
    if cancelled():
        backend.stop()
        return StationResult('cancelled')
    now = clock()
    if not _is_finite_real(now) or not start <= now <= deadline:
        backend.stop()
        return StationResult('timeout')
    if not isinstance(feedback, StationFeedback) or not _is_finite_real(feedback.received_s):
        backend.stop()
        return StationResult('stale_feedback')
    age = float(now) - float(feedback.received_s)
    if not 0 <= age <= freshness_s:
        backend.stop()
        return StationResult('stale_feedback', feedback)
    if (feedback.settled is not True or not is_finite_four_vector(feedback.pose)
            or any(abs(float(actual) - float(target)) > tol for actual, target, tol in
                   zip(feedback.pose, request.path[-1], tolerances))):
        backend.stop()
        return StationResult('not_at_station', feedback)
    return result
