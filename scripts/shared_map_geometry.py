"""Conservative area rasterization of rigidly transformed observation cells.

OCCUPIED: any positive-area intersection. FREE: full destination-cell coverage.
Input cells are deduplicated so duplicate samples cannot fabricate FREE area.
"""
from dataclasses import dataclass
import math
from pathlib import Path
import numpy as np
import yaml
from PIL import Image
from map_relations import transform_points, validate_se2


@dataclass(frozen=True)
class Grid:
    resolution: float
    ox: float
    oy: float
    width: int
    height: int

    @classmethod
    def load(cls, path):
        path = Path(path)
        data = yaml.safe_load(path.read_text())
        r = float(data['resolution']); x, y, yaw = map(float, data['origin'])
        if not np.isfinite([r, x, y, yaw]).all() or r <= 0 or abs(yaw) > 1e-6:
            raise ValueError('Shared grids require positive resolution and zero origin yaw')
        image = Path(data['image']).expanduser()
        with Image.open(image if image.is_absolute() else path.parent / image) as im:
            width, height = im.size
        return cls(r, x, y, width, height)

    def cells(self, points):
        out = set()
        for x, y in points:
            if not math.isfinite(x) or not math.isfinite(y):
                raise ValueError('Nonfinite cell center')
            ix = math.floor((x-self.ox)/self.resolution + 1e-8)
            iy = math.floor((y-self.oy)/self.resolution + 1e-8)
            if not (0 <= ix < self.width and 0 <= iy < self.height):
                raise ValueError('Observation outside declared source grid')
            cx, cy = self.center((ix, iy))
            if abs(x-cx) > self.resolution*1e-4 or abs(y-cy) > self.resolution*1e-4:
                raise ValueError('Expected cell centers on declared source grid')
            out.add((ix, iy))
        return out

    def center(self, cell):
        x, y = cell
        return self.ox+(x+.5)*self.resolution, self.oy+(y+.5)*self.resolution


def clip(poly, axis, boundary, greater):
    if not poly:
        return []
    out = []
    a = poly[-1]
    inside = lambda p: p[axis] >= boundary if greater else p[axis] <= boundary
    for b in poly:
        ia, ib = inside(a), inside(b)
        if ia != ib:
            ratio = (boundary-a[axis])/(b[axis]-a[axis])
            out.append([a[0]+ratio*(b[0]-a[0]), a[1]+ratio*(b[1]-a[1])])
        if ib:
            out.append(b)
        a = b
    return out


def area_in_cell(poly, x, y, r):
    # Translate near zero first to reduce cancellation for large map coordinates.
    poly = [[p[0]-x, p[1]-y] for p in poly]
    for axis, boundary, greater in ((0,0,True),(0,r,False),(1,0,True),(1,r,False)):
        poly = clip(poly, axis, boundary, greater)
    if len(poly) < 3:
        return 0.
    return abs(sum(a[0]*b[1]-a[1]*b[0] for a,b in zip(poly,poly[1:]+poly[:1])))*.5


def rasterize(cells, source, target, matrix, free=False):
    validate_se2(matrix)
    areas = {}; r = source.resolution; tr = target.resolution
    for ix, iy in set(cells):
        x = source.ox+ix*r; y = source.oy+iy*r
        poly = transform_points(matrix, [[x,y],[x+r,y],[x+r,y+r],[x,y+r]]).tolist()
        left = max(0, math.floor((min(p[0] for p in poly)-target.ox)/tr))
        right = min(target.width, math.ceil((max(p[0] for p in poly)-target.ox)/tr))
        bottom = max(0, math.floor((min(p[1] for p in poly)-target.oy)/tr))
        top = min(target.height, math.ceil((max(p[1] for p in poly)-target.oy)/tr))
        for ty in range(bottom, top):
            for tx in range(left, right):
                area = area_in_cell(poly,target.ox+tx*tr,target.oy+ty*tr,tr)
                if area > tr*tr*1e-10:
                    cell = (tx,ty)
                    areas[cell] = areas.get(cell,0.)+area
    threshold = tr*tr*(1.-1e-7) if free else tr*tr*1e-10
    return {cell for cell, area in areas.items() if area >= threshold}


def project_pair(occupied, free, source, target, matrix):
    occupied = set(occupied); free = set(free)-occupied
    occ = rasterize(occupied,source,target,matrix)
    return occ, rasterize(free,source,target,matrix,free=True)-occ
