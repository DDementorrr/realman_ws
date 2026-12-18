"""Gazebo 多站巡检的底盘 backend 适配。"""

import time

import numpy as np

from inspection_core.station_work import StationFeedback, StationResult
from simulation_profile import SIM_ARRIVAL_TOLERANCES, SIM_FEEDBACK_FRESHNESS_S


class GazeboStationBackend:
    """把共用站间请求接入现有 Gazebo 底盘 action 与反馈。"""

    def __init__(self, inspection):
        self.inspection = inspection

    def travel(self, request, deadline, cancelled):
        """发送仿真底盘路径，并等待动作和新鲜位置反馈满足交接条件。"""
        app = self.inspection
        path = np.asarray(request.path)
        try:
            app.drive(path[:, :3], float(path[-1, 3]), deadline=deadline, cancelled=cancelled)
            # 占地复核会暂时占用单线程回调，不能把它之前的反馈当成本次到站状态。
            stamp_before = app.base_stamp

            def fresh_base_feedback():
                source_age = app.node.get_clock().now().nanoseconds / 1e9 - app.base_stamp
                return app.base_stamp > stamp_before and -.05 <= source_age <= .30

            app.until(lambda: cancelled() or fresh_base_feedback(),
                      min(2., max(0., deadline-time.monotonic())))
            if cancelled():
                return StationResult('cancelled')
        except RuntimeError as exc:
            if cancelled():
                return StationResult('cancelled', detail=str(exc))
            if time.monotonic() > deadline:
                return StationResult('timeout', detail=str(exc))
            return StationResult('not_at_station', detail=str(exc))
        # drive 已核对 action、停稳窗口、实测位置和运输碰撞。
        return StationResult(
            'arrived',
            StationFeedback(tuple(app.base), app.base_received_wall, True, 'gazebo'))

    def stop(self):
        """报告无新增运动；在途 action 由 drive 的取消分支停止。"""
        return StationResult('stopped')
