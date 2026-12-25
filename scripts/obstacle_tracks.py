"""Deterministic spatial tracking of occupied-cell components (no ROS dependency)."""
import math


class CellTracker:
    def __init__(self, resolution, origin, link_distance=0.20, match_distance=0.75,
                 reidentify_distance=0.30, reuse_deleted_ids=False):
        self.res = resolution
        self.ox, self.oy = origin
        self.link_distance = link_distance
        self.match_distance = match_distance
        self.reidentify_distance = reidentify_distance
        self.reuse_deleted_ids = reuse_deleted_ids
        self.tracks = {}
        # Identity history only: these cells are NOT active obstacles.
        self.retired = {}
        self.next_id = 1

    def center(self, cells):
        return (self.ox + (sum(x for x, _ in cells) / len(cells) + .5) * self.res,
                self.oy + (sum(y for _, y in cells) / len(cells) + .5) * self.res)

    def components(self, cells):
        remaining = set(cells)
        radius = max(1, math.ceil(self.link_distance / self.res))
        offsets = [(dx, dy) for dx in range(-radius, radius + 1)
                   for dy in range(-radius, radius + 1)
                   if (dx or dy) and math.hypot(dx, dy) * self.res <= self.link_distance + 1e-9]
        components = []
        while remaining:
            seed = min(remaining)
            remaining.remove(seed)
            component, stack = {seed}, [seed]
            while stack:
                x, y = stack.pop()
                for dx, dy in offsets:
                    neighbor = (x + dx, y + dy)
                    if neighbor in remaining:
                        remaining.remove(neighbor)
                        component.add(neighbor)
                        stack.append(neighbor)
            components.append(component)
        return components

    def update(self, cells):
        components = self.components(cells)
        centers = [self.center(c) for c in components]
        candidates = []
        for track_id, old in self.tracks.items():
            old_center = self.center(old)
            for index, component in enumerate(components):
                overlap = len(old & component)
                distance = math.dist(old_center, centers[index])
                if overlap or distance <= self.match_distance:
                    candidates.append((-overlap, distance, track_id, index))
        assigned, used_ids = {}, set()
        for _, _, track_id, index in sorted(candidates):
            if index not in assigned and track_id not in used_ids:
                assigned[index] = track_id
                used_ids.add(track_id)
        # Active identities have priority. Match only remaining components to
        # historical identities with a tighter centroid gate.
        historical = []
        for track_id, old in (() if self.reuse_deleted_ids else self.retired.items()):
            old_center = self.center(old)
            for index, component in enumerate(components):
                if index in assigned:
                    continue
                distance = math.dist(old_center, centers[index])
                overlap = len(old & component)
                iou = overlap / len(old | component)
                # A partial view can shift the centroid despite substantial
                # agreement in actual cells. Keep a finite spatial gate too.
                if (distance <= self.reidentify_distance or
                        (iou >= 0.5 and distance <= self.match_distance)):
                    historical.append((-overlap, distance, track_id, index))
        for _, _, track_id, index in sorted(historical):
            if index not in assigned and track_id not in used_ids:
                assigned[index] = track_id
                used_ids.add(track_id)
        updated = {}
        for index, component in enumerate(components):
            track_id = assigned.get(index)
            if track_id is None:
                if self.reuse_deleted_ids:
                    track_id = 1
                    while track_id in used_ids:
                        track_id += 1
                else:
                    track_id = self.next_id
                    self.next_id += 1
                used_ids.add(track_id)
            updated[track_id] = component
        deleted = sorted(set(self.tracks) - set(updated))
        if self.reuse_deleted_ids:
            self.retired.clear()
        else:
            for track_id in deleted:
                self.retired[track_id] = self.tracks[track_id]
        for track_id in updated:
            self.retired.pop(track_id, None)
        self.tracks = updated
        return deleted

    def records(self):
        records = []
        for track_id, cells in sorted(self.tracks.items()):
            cx, cy = self.center(cells)
            points = [(self.ox + (x + .5) * self.res,
                       self.oy + (y + .5) * self.res) for x, y in sorted(cells)]
            records.append(dict(
                id=track_id, centroid=dict(x=cx, y=cy),
                occupied_cells=[list(c) for c in sorted(cells)],
                occupied_centers=[dict(x=x, y=y) for x, y in points],
                observed_radius=max(math.hypot(x-cx, y-cy) for x, y in points) + self.res / math.sqrt(2),
                bbox=dict(min_x=min(x for x, _ in points)-self.res/2,
                          min_y=min(y for _, y in points)-self.res/2,
                          max_x=max(x for x, _ in points)+self.res/2,
                          max_y=max(y for _, y in points)+self.res/2)))
        return records
