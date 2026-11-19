"""单站位巡检的平面底盘、视线和 RM4D 几何。"""
from heapq import heappop, heappush
from itertools import product

import numpy as np


LIMIT = 3.2
FOOTPRINT = np.array([.75, .45])
NAV_MARGIN = .025


def angle(value):
    return (value + np.pi) % (2*np.pi) - np.pi


def rot(yaw):
    cosine, sine = np.cos(yaw), np.sin(yaw)
    return np.array([[cosine, -sine], [sine, cosine]])


def base_tf(site, height):
    result = np.eye(4)
    result[:2, :2] = rot(site[2])
    result[:3, 3] = [site[0], site[1], height]
    return result


def path_cost(path):
    path = np.asarray(path)
    delta = np.diff(path, axis=0)
    return dict(xy_m=float(np.linalg.norm(delta[:, :2], axis=1).sum()),
                yaw_rad=float(np.abs(delta[:, 2]).sum()),
                height_m=float(np.abs(delta[:, 3]).sum()) if path.shape[1] > 3 else 0.)


def corners(marker):
    offsets = np.array(list(product([-.025, .025], repeat=2)))
    return marker[:3, 3] + offsets @ marker[:3, :2].T


class CollisionMap:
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

    def visible(self, marker, camera, intrinsics, shape):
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


def inverse_xy(reduction, flange, height):
    adjusted = flange.copy()
    adjusted[2, 3] -= height
    try:
        z_idx, theta_idx, _, _ = reduction.get_indices_for_ee_pose(
            np.block([[adjusted[:3, :3], np.array([[0.], [0.], [adjusted[2, 3]]])], [adjusted[3:]]]))
    except IndexError:
        return np.empty((0, 2))
    indices = np.argwhere(reduction.map[z_idx, theta_idx])
    canonical = reduction.xy_limits[0] + (indices+.5)*reduction.voxel_res
    axis = flange[:2, 2]
    return canonical @ rot(np.arctan2(axis[1], axis[0])).T + flange[:2, 3]


def forward_hits(reduction, flanges):
    pos = flanges[..., :3, 3]
    axis = flanges[..., :3, 2]
    yaw = np.arctan2(axis[..., 1], axis[..., 0])
    yaw = np.where(np.linalg.norm(axis[..., :2], axis=-1) > 1e-8, yaw,
                   np.arctan2(pos[..., 1], pos[..., 0]))
    cosine, sine = np.cos(yaw), np.sin(yaw)
    scaled_xy = np.stack((-cosine*pos[..., 0]-sine*pos[..., 1],
                          sine*pos[..., 0]-cosine*pos[..., 1]), axis=-1)
    xy = np.floor((scaled_xy-reduction.xy_limits[0])/reduction.voxel_res).astype(int)
    z_idx = np.floor((pos[..., 2]-reduction.z_limits[0])/reduction.voxel_res).astype(int)
    theta = np.minimum(reduction.n_bins_theta-1,
                       (np.arccos(np.clip(axis[..., 2], -1, 1))/reduction.theta_res).astype(int))
    size = reduction.map.shape
    valid = (z_idx >= 0) & (z_idx < size[0]) & np.all((xy >= 0) & (xy < size[2]), axis=-1)
    hits = np.zeros(valid.shape, dtype=bool)
    hits[valid] = reduction.map[z_idx[valid], theta[valid], xy[..., 0][valid], xy[..., 1][valid]]
    return hits
