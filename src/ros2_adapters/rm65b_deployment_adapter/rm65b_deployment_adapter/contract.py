"""Units and register encoding shared by isolated simulation and hardware adapter.

The q/opening conversion is a CAD simulation approximation. It is not a measured
CTAG2F120D linkage calibration, nor a force calibration.
"""
import math
ARM_NAMES = [f'joint{i}' for i in range(1, 7)]
ARM_LIMITS = [3.1, 2.268, 2.355, 3.1, 2.233, 6.28]
GRIPPER_JOINT = 'ctag2f120_R2'
Q_MAX = 0.7
FULL_MM = 119.79


def validate_arm(joints, dof=6):
    return (dof == 6 and len(joints) == 6 and
            all(math.isfinite(x) and abs(x) <= limit for x, limit in zip(joints, ARM_LIMITS)))


def decode_position(data):
    if len(data) != 4 or any(not isinstance(v, int) or v < 0 or v > 255 for v in data):
        raise ValueError('CTAG position requires four bytes [0,hi,0,lo]')
    if data[0] or data[2]:
        raise ValueError('CTAG position high register bytes must be zero')
    p = (data[1] << 8) | data[3]
    if p > 1000:
        raise ValueError('CTAG command range is 0..1000')
    return p


def command_for_q(q):
    if not math.isfinite(q) or not 0 <= q <= Q_MAX:
        raise ValueError('CTAG CAD q must be in 0..0.7 rad')
    return round(q / Q_MAX * 1000)


def q_for_travel(travel):
    if not math.isfinite(travel) or not 0 <= travel <= 11979:
        raise ValueError('invalid measured travel')
    return travel / 11979 * Q_MAX
