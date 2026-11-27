"""Planar artificial-potential-field candidate for a known static map.

The path describes the reference centre of the slung load at fixed altitude.
No force from this planner is applied to the simulated plant.
"""
from dataclasses import dataclass

import numpy as np

from route_planning import segment_clear


@dataclass(frozen=True)
class PotentialPath:
    path: np.ndarray
    reached: bool
    reason: str
    iterations: int


def plan_apf(start, goal, obstacles, *, envelope, bounds, step, influence,
             max_iterations=2000, extra_clear=None):
    """Follow a Khatib-style cutoff distance field with safe segment checks.

    The attractive gradient saturates at unit magnitude outside the influence
    distance. Repulsion from one obstacle equals that magnitude at half the
    influence distance. These are numerical design choices, in metres. A
    failed search returns the partial path for diagnosis.
    """
    start, goal = np.asarray(start, float), np.asarray(goal, float)
    low, high = np.asarray(bounds, float).reshape(2, 2)
    circles = np.asarray(obstacles, float).reshape(-1, 3)
    if (start.shape != (2,) or goal.shape != (2,)
            or not np.isfinite(np.r_[start, goal, low, high, circles.ravel(),
                                    envelope, step, influence]).all()
            or np.any(high <= low) or envelope < 0 or min(step, influence) <= 0
            or np.any(circles[:, 2] <= 0) or not isinstance(max_iterations, int)
            or max_iterations <= 0):
        raise ValueError('无效人工势场参数')
    centers, radii = circles[:, :2], circles[:, 2] + envelope
    repulsion_gain = influence**3 / 4.

    def clear(a, b):
        # The rectangular map is convex. If both endpoints are in bounds,
        # every point of their connecting segment is in bounds.
        return (np.all(a >= low) and np.all(a <= high)
                and np.all(b >= low) and np.all(b <= high)
                and segment_clear(a, b, circles, envelope)
                and (extra_clear is None or extra_clear(a, b)))

    def field(point):
        offset = point - goal
        distance = np.linalg.norm(offset)
        potential = (.5 * distance**2 / influence
                     if distance < influence else distance - .5 * influence)
        gradient = offset / max(influence, distance)
        offsets = point - centers
        center_distance = np.linalg.norm(offsets, axis=1)
        clearance = center_distance - radii
        near = clearance < influence
        d = clearance[near]
        inv_delta = 1. / d - 1. / influence
        potential += .5 * repulsion_gain * np.sum(inv_delta**2)
        normals = offsets[near] / center_distance[near, None]
        gradient -= repulsion_gain * np.sum((inv_delta / d**2)[:, None] * normals, axis=0)
        return potential, gradient

    def result(points, reached, reason, iterations):
        return PotentialPath(np.asarray(points, float).reshape(-1, 2), reached,
                             reason, iterations)

    if not (clear(start, start) and clear(goal, goal)):
        return result([], False, '起终点不满足净空', 0)
    points = [start]
    if np.array_equal(start, goal):
        return result(points, True, '到达目标', 0)

    for iteration in range(1, max_iterations + 1):
        current = points[-1]
        if np.linalg.norm(goal - current) <= step and clear(current, goal):
            return result([*points, goal], True, '到达目标', iteration)
        potential, gradient = field(current)
        gradient_norm = np.linalg.norm(gradient)
        if gradient_norm <= 1.e-7:
            return result(points, False, '局部停滞', iteration)
        direction = -gradient / gradient_norm
        trial_step = min(step, step * gradient_norm)
        for _ in range(20):
            candidate = current + trial_step * direction
            if trial_step < 1.e-7:
                break
            if clear(current, candidate):
                trial_potential, _ = field(candidate)
                if trial_potential < potential - 1.e-12:
                    points.append(candidate)
                    break
            trial_step *= .5
        if points[-1] is current:
            return result(points, False, '局部停滞', iteration)

    return result(points, False, '达到迭代上限', max_iterations)
