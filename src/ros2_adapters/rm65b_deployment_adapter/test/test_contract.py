import unittest

from rm65b_deployment_adapter.contract import (
    ARM_LIMITS, ARM_NAMES, GRIPPER_JOINT, command_for_q, decode_position,
    q_for_travel, validate_arm,
)


class DeploymentContractTest(unittest.TestCase):
    def test_arm_is_six_joint_radians_with_hardware_limits(self):
        self.assertEqual(ARM_NAMES, [f'joint{i}' for i in range(1, 7)])
        self.assertTrue(validate_arm(ARM_LIMITS))
        self.assertFalse(validate_arm(ARM_LIMITS, dof=5))
        self.assertFalse(validate_arm(ARM_LIMITS[:-1]))
        self.assertFalse(validate_arm([0, 0, 0, 0, 0, float('nan')]))

    def test_ctag_position_command_register_encoding(self):
        self.assertEqual(decode_position([0, 0, 0, 0]), 0)
        self.assertEqual(decode_position([0, 3, 0, 232]), 1000)
        for value in ([0, 4, 0, 1], [1, 0, 0, 0], [0, 0, 1, 0], [0, 0, 0]):
            with self.assertRaises(ValueError):
                decode_position(value)

    def test_feedback_travel_and_simulation_joint_mapping(self):
        self.assertEqual(GRIPPER_JOINT, 'ctag2f120_R2')
        self.assertEqual(command_for_q(0), 0)
        self.assertEqual(command_for_q(.7), 1000)
        self.assertAlmostEqual(q_for_travel(11979), .7)
        with self.assertRaises(ValueError):
            q_for_travel(11980)


if __name__ == '__main__':
    unittest.main()
