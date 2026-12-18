"""Gazebo 多站流程的平面底盘、碰撞图、视线和 RM4D 几何。"""
from heapq import heappop, heappush
from itertools import product

import numpy as np
from inspection_core.costs import path_cost
from simulation_profile import STATION_SEARCH
from inspection_core.mobile_geometry import (planar_base_transform as base_tf,
                                             rotation_2d as rot,
                                             wrap_angle as angle)
from inspection_core.rm4d_candidates import forward_hits, inverse_xy


# 以下尺寸和采样步长属于当前仿真底盘模型，不作为通用核心或实机标定值。
LIMIT = 3.2
FOOTPRINT = np.array([.75, .45])
NAV_MARGIN = STATION_SEARCH['navigation_margin_m']


def corners(marker):
    """生成边长 5 cm 的方形标记四角，供图像视线和遮挡检查。"""
    offsets = np.array(list(product([-.025, .025], repeat=2)))
    return marker[:3, 3] + offsets @ marker[:3, :2].T


class CollisionMap:
    """仿真用二维底盘占地和机械臂运输包络碰撞图。"""

    def __init__(self, boxes, height, transport_spheres=()):
        self.boxes = [(box, np.asarray(box['center']), np.asarray(box['size'])/2, rot(box['yaw']))
                      for box in boxes]
        self.height = height
        self.spheres = transport_spheres

    def occupied(self, site, height=None):
        height = self.height if height is None else float(height)
        basis = rot(site[2])
        half = FOOTPRINT/2 + NAV_MARGIN
        if np.any(np.abs(site[:2]) > LIMIT):
            return 'joint_bounds'
        for box, center, extent, axes in self.boxes:
            offset = site[:2] - center[:2]
            # 两个旋转矩形分别沿自身坐标轴做分离轴检测。
            relative = np.abs(basis.T @ axes)
            if (center[2]-extent[2] <= height and center[2]+extent[2] >= 0 and
                    np.all(np.abs(offset @ basis) <= half + relative @ extent[:2]) and
                    np.all(np.abs(offset @ axes) <= extent[:2] + relative.T @ half)):
                return 'footprint:' + box['name']
            for local, radius in self.spheres:
                world = np.r_[site[:2] + basis @ local[:2], height + local[2]]
                relative = np.r_[(world-center)[:2] @ axes, world[2]-center[2]]
                if np.linalg.norm(np.maximum(np.abs(relative)-extent, 0.)) <= radius + NAV_MARGIN:
                    return 'transport_arm:' + box['name']
        return None

    def segment_free(self, start, goal):
        delta = goal-start
        travel = np.linalg.norm(delta[:2]) + .75*abs(delta[2])
        if len(delta) > 3:
            travel += abs(delta[3])
        def free(fraction):
            point = start+fraction*delta
            return not self.occupied(point[:3], point[3] if len(point) > 3 else None)
        # 按最多约 3.5 cm 的平移采样，并把偏航折算为采样密度。
        return all(free(fraction)
                   for fraction in np.linspace(0., 1., int(np.ceil(travel/.035))+2))

    def path(self, start, goal):
        if self.occupied(start) or self.occupied(goal):
            return None
        if self.segment_free(start, goal):
            return np.array([start, goal])
        pivot = np.r_[goal[:2], start[2]]
        if not self.segment_free(pivot, goal):
            pivot = np.r_[start[:2], goal[2]]
            if not self.segment_free(start, pivot):
                return None
            translation = self.translation(pivot, goal)
            return None if translation is None else np.vstack([start, translation])
        translation = self.translation(start, pivot)
        return None if translation is None else np.vstack([translation, goal])

    def translation(self, start, goal):
        if self.segment_free(start, goal):
            return np.array([start, goal])
        # 直线受阻时用 18 cm 网格做 A*，返回后再做线段简化和细采样复核。
        grid = .18
        offsets = [offset for offset in product((-1, 0, 1), repeat=2) if any(offset)]
        queue = [(0., 0., (0, 0))]
        parents = {(0, 0): None}
        costs = {(0, 0): 0.}

        def point(key):
            return start + np.r_[np.array(key)*grid, 0.]

        while queue:
            _, cost, key = heappop(queue)
            if cost > costs[key]:
                continue
            current = point(key)
            if np.linalg.norm(current[:2]-goal[:2]) < .6 and self.segment_free(current, goal):
                path = [goal, current]
                while parents[key] is not None:
                    key = parents[key]
                    path.append(point(key))
                path.reverse()
                simplified = [path[0]]
                for index, item in enumerate(path[1:-1], 1):
                    if not self.segment_free(simplified[-1], path[index+1]):
                        simplified.append(item)
                return np.array([*simplified, goal])
            for dx, dy in offsets:
                neighbor = key[0]+dx, key[1]+dy
                next_cost = cost + grid*np.hypot(dx, dy)
                if next_cost >= costs.get(neighbor, np.inf):
                    continue
                destination = point(neighbor)
                if not self.segment_free(current, destination):
                    continue
                costs[neighbor] = next_cost
                parents[neighbor] = key
                heappush(queue, (next_cost+np.linalg.norm(destination[:2]-goal[:2]), next_cost, neighbor))
        return None

    def visible(self, marker, camera, intrinsics, shape, *, occlusions=None):
        """检查标记是否在相机前方、图像范围内且没有被场景盒遮挡。"""
        points = corners(marker)
        local = (points-camera[:3, 3]) @ camera[:3, :3]
        if np.any(local[:, 2] <= .03) or np.any(local[:, 2] >= 3.):
            return 'depth_range'
        pixels = local @ intrinsics.T
        pixels = pixels[:, :2]/pixels[:, 2:]
        if np.any(pixels < 8.) or np.any(pixels > np.array(shape[::-1])-8.):
            return 'camera_fov'
        if np.dot(camera[:3, 3]-marker[:3, 3], marker[:3, 2]) <= 0:
            return 'marker_backface'
        # 同一轮视点枚举中，滚转和光轴偏移会改变投影，但不改变光心到四角的线段。
        # 仅复用静态盒遮挡结果，视场、深度和正反面仍按每个姿态检查。
        if occlusions is None:
            return self._occlusion(camera, points)
        key = (points.tobytes(), camera[:3, 3].tobytes())
        if key not in occlusions:
            occlusions[key] = self._occlusion(camera, points)
        return occlusions[key]

    def _occlusion(self, camera, points):
        for box, center, extent, basis in self.boxes:
            start = camera[:3, 3]-center
            start[:2] = start[:2] @ basis
            for point in points:
                delta = point-camera[:3, 3]
                delta[:2] = delta[:2] @ basis
                low, high = 0., 1.-.001/max(np.linalg.norm(delta), .001)
                for axis in range(3):
                    if abs(delta[axis]) < 1e-9:
                        if abs(start[axis]) > extent[axis]:
                            low, high = 1., 0.
                            break
                        continue
                    bounds = np.sort((np.array([-extent[axis], extent[axis]])-start[axis])/delta[axis])
                    low, high = max(low, bounds[0]), min(high, bounds[1])
                if low <= high:
                    return 'occlusion:' + box['name']
        return None
