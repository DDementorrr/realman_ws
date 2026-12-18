"""从 URDF 推导必要可达条件，减少明显无效的逆运动学请求。

这是代数筛选优化，不是碰撞或安全判据，也不证明目标可达。
模型几何和关节限位由原始 URDF 保持不变。
"""
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation


class ReachBounds:
    """由 RM65 的串联 URDF 计算末端和腕部的必要外接球边界。"""

    def __init__(self, text):
        xml = ET.fromstring(text)
        joints = [xml.find(f"joint[@name='joint{i}']") for i in range(1, 7)]
        for index, joint in enumerate(joints):
            expected_parent = 'base_link' if index == 0 else f'Link{index}'
            expected_child = f'Link{index + 1}'
            is_expected_joint = (
                joint is not None
                and joint.get('type') == 'revolute'
                and joint.find('parent').get('link') == expected_parent
                and joint.find('child').get('link') == expected_child
            )
            if not is_expected_joint:
                raise ValueError(
                    'Reach bound requires the actual base_link -> Link6 serial chain'
                )

        # 关节旋转不改变各段长度。各段原点平移长度之和给出保守必要边界。
        origins = [
            np.fromstring(joint.find('origin').get('xyz', '0 0 0'), sep=' ')
            for joint in joints
        ]
        self.center = origins[0]
        self.radius = sum(np.linalg.norm(offset) for offset in origins[1:])
        self.wrist_radius = sum(np.linalg.norm(offset) for offset in origins[1:-1])

        # 将末关节偏移分解为沿转轴和垂直转轴的两部分，用于反推腕心范围。
        last_origin = joints[-1].find('origin')
        origin_rpy = np.fromstring(last_origin.get('rpy', '0 0 0'), sep=' ')
        last_offset = Rotation.from_euler('xyz', origin_rpy).as_matrix().T @ origins[-1]
        axis = np.fromstring(joints[-1].find('axis').get('xyz'), sep=' ')
        axis /= np.linalg.norm(axis)
        self.axis = axis
        self.axial = float(last_offset @ axis)
        self.lateral = float(np.linalg.norm(last_offset - self.axial * axis))

    def excluded(self, transform, position_tolerance=0.001,
                 angle_tolerance=np.deg2rad(0.5)):
        """判断目标是否超出必要边界；返回 True 只表示可跳过 IK 查询。"""
        # 位置项是必要条件。未被排除的目标仍可能不可达或与环境碰撞。
        target_position = transform[:3, 3]
        if np.linalg.norm(target_position - self.center) > self.radius + position_tolerance + 1e-9:
            return True

        # 从末端位姿按末轴偏移估计腕心，并给方向误差留出几何裕量。
        wrist_position = target_position - transform[:3, :3] @ self.axis * self.axial
        margin = (
            self.lateral
            + position_tolerance
            + 2 * abs(self.axial) * np.sin(angle_tolerance / 2)
        )
        return bool(
            np.linalg.norm(wrist_position - self.center)
            > self.wrist_radius + margin + 1e-9
        )
