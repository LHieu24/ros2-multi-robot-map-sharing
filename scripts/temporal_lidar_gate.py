"""Stationary-cell persistence gate, not semantic person detection."""
import math


class TemporalLidarGate:
    def __init__(self, cell_size=.10, stable_sec=1.5, min_observations=5, max_gap_sec=.5):
        if (not all(math.isfinite(v) and v > 0 for v in
                    (cell_size, stable_sec, max_gap_sec)) or min_observations < 2):
            raise ValueError('Invalid temporal filter parameters')
        self.cell_size = cell_size
        self.stable_sec = stable_sec
        self.min_observations = min_observations
        self.max_gap_sec = max_gap_sec
        self.history = {}
        self.last_stamp = None

    def update(self, points, stamp):
        if not math.isfinite(stamp):
            raise ValueError('Invalid scan timestamp')
        if self.last_stamp is not None:
            if stamp == self.last_stamp:
                return [False] * len(points)
            if stamp < self.last_stamp:
                self.history.clear()
        self.last_stamp = stamp
        self.history = {cell: state for cell, state in self.history.items()
                        if stamp - state[1] <= self.max_gap_sec}
        keys = [(math.floor(x / self.cell_size), math.floor(y / self.cell_size))
                for x, y in points]
        for key in set(keys):
            first, _, count = self.history.get(key, (stamp, stamp, 0))
            self.history[key] = (first, stamp, count + 1)
        return [stamp - self.history[key][0] >= self.stable_sec and
                self.history[key][2] >= self.min_observations for key in keys]
