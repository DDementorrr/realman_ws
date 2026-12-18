"""保留旧导入路径，并放置尚未接入通用契约的 A2-W 占位 backend。"""
from inspection_core.station_work import (
    StationFeedback,
    StationMove,
    StationResult,
    transfer,
)


class UnsupportedA2W:
    """当前 A2-W 能力未声明时的空实现，不发送控制命令。"""

    def travel(self, request, deadline, cancelled):
        return StationResult(
            "unsupported",
            detail="A2-W Pro firmware, world localization and deck-height mapping unverified",
        )

    def stop(self):
        return StationResult("unsupported", detail="A2-W Pro stop semantics unverified")


__all__ = ["StationFeedback", "StationMove", "StationResult", "UnsupportedA2W", "transfer"]
