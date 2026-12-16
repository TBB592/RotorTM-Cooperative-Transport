"""Slow only the predicted cable take-up part of the existing launch path."""
import numpy as np

from large_ground_cycle import Motion


def approach_point(launch, goal, anchors, lengths):
    """Intersect a straight reference with each nominal cable sphere, on ascent."""
    vector = goal-launch
    offset = launch-anchors
    a = np.sum(vector*vector, axis=1)
    b = np.sum(vector*offset, axis=1)
    c = np.sum(offset*offset, axis=1)-lengths**2
    if np.any(a <= 0.) or np.any(c >= 0.) or np.any(lengths <= 0.):
        raise ValueError('名义起吊路径需要松绳出发和正绳长')
    fraction = (np.sqrt(b*b-a*c)-b)/a
    if not np.all(np.isfinite(fraction) & (fraction > 0.) & (fraction < 1.)):
        raise ValueError('名义承力点超出起吊路径')
    return launch+fraction[:, None]*vector


class StagedPickup:
    """Piecewise rest-to-rest motion. No measured load state or actual length."""
    duration = 24.
    times = (0., 9., 15., 24.)
    clearance = .18

    def __init__(self, launch, goal, anchors, lengths):
        launch, goal, anchors, lengths = (np.asarray(x, dtype=float) for x in
                                          (launch, goal, anchors, lengths))
        lengths = lengths.reshape(-1)
        if (launch.shape != (len(lengths), 3) or goal.shape != launch.shape
                or anchors.shape != launch.shape or not len(lengths)):
            raise ValueError('起降点、吊点和绳长的数量不一致')
        near = approach_point(launch, goal, anchors, lengths-self.clearance)
        far = approach_point(launch, goal, anchors, lengths+self.clearance)
        points = (launch, near, far, goal)
        self.segments = [Motion(a, b, end-start) for a, b, start, end in
                         zip(points, points[1:], self.times, self.times[1:])]

    def sample(self, elapsed):
        i = 0 if elapsed < self.times[1] else 1 if elapsed < self.times[2] else 2
        return self.segments[i].sample(elapsed-self.times[i])
