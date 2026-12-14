"""移动巡检的世界系到站契约；不含驱动、DDS 或厂商速度指令。"""
from dataclasses import dataclass
from math import isfinite


@dataclass(frozen=True)
class StationMove:
    station: int
    # 世界系 x/y [m]、yaw [rad]、仿真甲板绝对高度 [m]；不是机体系速度。
    path: tuple[tuple[float, float, float, float], ...]
    frame: str = 'world'


@dataclass(frozen=True)
class StationFeedback:
    pose: tuple[float, float, float, float]
    received_s: float
    settled: bool
    mode: str


@dataclass(frozen=True)
class StationResult:
    state: str
    feedback: StationFeedback | None = None
    detail: str = ''


def transfer(request, backend, *, transport_ready, clock, timeout, cancelled=lambda: False,
             freshness_s=.5, tolerances=(.006, .006, .012, .006)):
    """只有实测新鲜、目标到达且停稳，才允许下游复测。"""
    if (request.frame != 'world' or not request.path
            or any(len(point) != 4 or not all(map(isfinite, point)) for point in request.path)):
        return StationResult('invalid_request')
    if not transport_ready:
        return StationResult('arm_not_stowed')
    if cancelled():
        return StationResult('cancelled')
    start = clock()
    result = backend.travel(request, start + timeout, cancelled)
    if result.state != 'arrived':
        if result.state in ('cancelled', 'timeout', 'stale_feedback', 'not_at_station'):
            backend.stop()
        return result
    feedback = result.feedback
    was_cancelled = cancelled()
    if was_cancelled or clock() > start + timeout:
        backend.stop()
        return StationResult('cancelled' if was_cancelled else 'timeout')
    if (feedback is None or not isfinite(feedback.received_s)
            or feedback.received_s > clock() or clock() - feedback.received_s > freshness_s):
        backend.stop()
        return StationResult('stale_feedback', feedback)
    if (not feedback.settled or len(feedback.pose) != 4 or
            any(not isfinite(a) or abs(a-b) > tol for a,b,tol in zip(feedback.pose, request.path[-1], tolerances))):
        backend.stop()
        return StationResult('not_at_station', feedback)
    return result


class UnsupportedA2W:
    """没有本机型号/固件、世界定位及停稳证据时不发送任何命令。"""
    def travel(self, request, deadline, cancelled):
        return StationResult('unsupported', detail='A2-W Pro firmware, world localization and deck-height mapping unverified')

    def stop(self):
        return StationResult('unsupported', detail='A2-W Pro stop semantics unverified')
