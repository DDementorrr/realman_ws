#!/usr/bin/env python3
"""Legacy simulation wiring checks, separate from shared backend acceptance."""
import ast
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]

class SimExecutionWiringTest(unittest.TestCase):
    def test_ros_execution_node_routes_segments_cancel_and_reset_through_latch(self):
        source_path = ROOT / "src/ros2_adapters/pick_place_sim/scripts/execute_pick_place.py"
        tree = ast.parse(source_path.read_text(encoding="utf-8"))
        node_class = next(
            item for item in tree.body
            if isinstance(item, ast.ClassDef) and item.name == "PickPlaceExecution")
        methods = {
            item.name: item for item in node_class.body
            if isinstance(item, (ast.FunctionDef, ast.AsyncFunctionDef))
        }
        execute = methods["execute_segment"]
        calls = [
            node for node in ast.walk(execute)
            if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
        ]
        self.assertTrue(any(call.func.attr == "start" and
                            isinstance(call.func.value, ast.Attribute) and
                            call.func.value.attr == "coordinator" for call in calls))
        self.assertTrue(any(call.func.attr == "tick" and
                            isinstance(call.func.value, ast.Attribute) and
                            call.func.value.attr == "coordinator" for call in calls))
        self.assertIn("BLOCKED", ast.unparse(execute))
        self.assertIn("FAILED", ast.unparse(execute))
        self.assertIn("/pick_place/cancel", ast.unparse(methods["__init__"]))
        self.assertIn("coordinator.cancel", ast.unparse(methods["cancel_execution"]))
        self.assertIn("pre_dispatch_check", ast.unparse(execute))
        self.assertIn("execution_fault", ast.unparse(methods["trigger"]))
        self.assertIn("execution_fault", ast.unparse(methods["reset"]))
        self.assertIn("ExecutionFaultLatch", source_path.read_text(encoding="utf-8"))
        self.assertIn("fault_latch.latch", ast.unparse(methods["latch_execution_fault"]))
        self.assertNotIn("fault_latch.clear", source_path.read_text(encoding="utf-8"))
        self.assertNotIn("send_goal_async", source_path.read_text(encoding="utf-8"))


if __name__ == "__main__":
    unittest.main(verbosity=2)
