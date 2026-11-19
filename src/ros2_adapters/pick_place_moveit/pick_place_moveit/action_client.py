"""Serialize Humble action request registration with response dispatch."""

import threading

from rclpy.action import ActionClient


class SerializedActionClient(ActionClient):
    """Prevent fast replies overtaking pending-request registration in Humble.

    Execution runs in a worker while rclpy spins in other threads. Humble sends
    requests before registering their sequence numbers, so a response can be
    discarded as unexpected. Lock only request/response bookkeeping; feedback
    callbacks remain outside the lock and may freely await other work.
    """

    def __init__(self, *args, **kwargs):
        self._request_lock = threading.RLock()
        super().__init__(*args, **kwargs)

    def send_goal_async(self, *args, **kwargs):
        with self._request_lock:
            return super().send_goal_async(*args, **kwargs)

    def _get_result_async(self, *args, **kwargs):
        with self._request_lock:
            return super()._get_result_async(*args, **kwargs)

    def _cancel_goal_async(self, *args, **kwargs):
        with self._request_lock:
            return super()._cancel_goal_async(*args, **kwargs)

    async def execute(self, taken_data):
        responses = {k: v for k, v in taken_data.items() if k in ('goal', 'cancel', 'result')}
        with self._request_lock:
            # The response branches of ActionClient.execute contain no awaits.
            await super().execute(responses)
        await super().execute({k: v for k, v in taken_data.items() if k not in responses})
