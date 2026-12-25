"""ROS-independent SE(2) geometry, scan registration and versioned map graph.

Convention: T_target_source maps column coordinates from source to target.
Map pixels are never modified. Matching is bounded multi-start nearest-neighbor
optimization, not PLICP, robot recognition, or a global correctness certificate.
"""
from collections import deque
from dataclasses import dataclass
from pathlib import Path
import copy
import hashlib
import json
import math
import os
import tempfile

import numpy as np
import yaml
from scipy.optimize import minimize
from scipy.spatial import cKDTree


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def se2(x=0., y=0., yaw=0.):
    if not np.isfinite([x, y, yaw]).all():
        raise ValueError('Nonfinite pose')
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, x], [s, c, y], [0., 0., 1.]])


def validate_se2(matrix):
    m = np.asarray(matrix, dtype=float)
    if (m.shape != (3, 3) or not np.isfinite(m).all() or
            not np.allclose(m[2], [0, 0, 1], atol=1e-7) or
            not np.allclose(m[:2, :2].T @ m[:2, :2], np.eye(2), atol=1e-7) or
            not math.isclose(np.linalg.det(m[:2, :2]), 1., abs_tol=1e-7)):
        raise ValueError('Expected rigid SE(2), no scale, shear or reflection')
    return m


def inverse(matrix):
    m = validate_se2(matrix)
    out = np.eye(3)
    out[:2, :2] = m[:2, :2].T
    out[:2, 2] = -out[:2, :2] @ m[:2, 2]
    return out


def transform_points(matrix, points):
    m = validate_se2(matrix)
    p = np.asarray(points, dtype=float)
    if p.shape[-1:] != (2,) or not np.isfinite(p).all():
        raise ValueError('Expected finite XY points')
    return p @ m[:2, :2].T + m[:2, 2]


def pose_values(matrix):
    m = validate_se2(matrix)
    return [float(m[0, 2]), float(m[1, 2]), math.atan2(m[1, 0], m[0, 0])]


def relation_from_encounter(map_s_base_s, map_t_base_t, base_t_base_s):
    """T_Mt_Ms = T_Mt_Bt * T_Bt_Bs * inverse(T_Ms_Bs)."""
    return validate_se2(validate_se2(map_t_base_t) @
                        validate_se2(base_t_base_s) @ inverse(map_s_base_s))


def transform_difference(a, b):
    d = inverse(a) @ validate_se2(b)
    return float(np.linalg.norm(d[:2, 2])), abs(wrap(math.atan2(d[1, 0], d[0, 0])))


def file_digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


@dataclass(frozen=True)
class MapSpec:
    robot: str
    yaml_path: Path
    frame: str = 'map'
    base_frame: str = 'base_link'
    odom_frame: str = 'odom'
    scan_topic: str = ''
    tf_topic: str = ''
    tf_static_topic: str = ''
    pose_topic: str = ''

    def fingerprint(self):
        data = yaml.safe_load(self.yaml_path.read_text())
        image = Path(data['image']).expanduser()
        if not image.is_absolute():
            image = self.yaml_path.parent / image
        return {'yaml': file_digest(self.yaml_path), 'image': file_digest(image.resolve())}


def load_config(path):
    path = Path(path).expanduser().resolve()
    cfg = yaml.safe_load(path.read_text())
    root = (path.parent / cfg.get('project_root', '..')).resolve()
    specs = {}
    for name, data in cfg['robots'].items():
        if not name or '/' in name:
            raise ValueError('Robot IDs must be unique simple names')
        p = Path(data['map_yaml']).expanduser()
        specs[name] = MapSpec(
            name, (root / p).resolve() if not p.is_absolute() else p.resolve(),
            data.get('map_frame', 'map'), data.get('base_frame', 'base_link'),
            data.get('odom_frame', 'odom'), data.get('scan_topic', f'/{name}/scan_filtered'),
            data.get('tf_topic', f'/{name}/tf'),
            data.get('tf_static_topic', f'/{name}/tf_static'),
            data.get('pose_topic', f'/{name}/amcl_pose'))
    if not specs:
        raise ValueError('No robots configured')
    registry = Path(cfg.get('registry', 'reports/map_relations/relations.json')).expanduser()
    cfg['registry_path'] = (root / registry).resolve() if not registry.is_absolute() else registry.resolve()
    return cfg, specs


class RelationGraph:
    """Accepted pair relations; BFS paths, explicit cycle gates, no graph SLAM.

    All edges in a graph must reference exactly the current map fingerprints.
    New inconsistent loops are rejected rather than optimized silently.
    """
    def __init__(self, versions, edges=None):
        self.versions = copy.deepcopy(versions)
        self.edges = copy.deepcopy(edges or [])
        seen = set()
        for edge in self.edges:
            key = frozenset((edge['source'], edge['target']))
            if edge['source'] == edge['target'] or not key <= self.versions.keys() or key in seen:
                raise ValueError('Invalid or duplicate edge')
            seen.add(key)
            validate_se2(edge['matrix'])
            if edge.get('status') != 'accepted':
                raise ValueError('Only accepted edges may enter graph')

    @classmethod
    def load(cls, path, specs):
        current = {name: spec.fingerprint() for name, spec in specs.items()}
        if not Path(path).exists():
            return cls(current)
        data = json.loads(Path(path).read_text())
        if data.get('schema_version') != 1 or data.get('convention') != 'T_target_source':
            raise ValueError('Unsupported relation registry format')
        # Adding a robot is allowed; changing/removing a known map is not.
        if any(current.get(name) != version for name, version in data['maps'].items()):
            raise ValueError('Map fingerprint changed; use a new registry or re-establish relations')
        return cls(current, data['edges'])

    def lookup(self, source, target, exclude=None):
        if source not in self.versions or target not in self.versions:
            raise ValueError('Unknown robot/map ID')
        todo = deque([(source, np.eye(3), [source])])
        visited = {source}
        while todo:
            node, matrix, path = todo.popleft()
            if node == target:
                return matrix, path
            for edge in sorted(self.edges, key=lambda e: (e['source'], e['target'])):
                if exclude and frozenset((edge['source'], edge['target'])) == frozenset(exclude):
                    continue
                if edge['source'] == node:
                    nxt, step = edge['target'], validate_se2(edge['matrix'])
                elif edge['target'] == node:
                    nxt, step = edge['source'], inverse(edge['matrix'])
                else:
                    continue
                if nxt not in visited:
                    visited.add(nxt)
                    todo.append((nxt, step @ matrix, path + [nxt]))
        raise ValueError(f'No accepted relation path: {source} -> {target}')

    def add(self, source, target, matrix, report, translation_gate=.25, yaw_gate=.12):
        if source == target or source not in self.versions or target not in self.versions:
            raise ValueError('Select two different configured maps')
        m = validate_se2(matrix)
        if not all(math.isfinite(v) and v > 0 for v in (translation_gate, yaw_gate)):
            raise ValueError('Relation consistency gates must be finite and positive')
        # Check both the old direct relation and an independent route. Repeated
        # small updates must not drift away from the route through other maps.
        for excluded in (None, (source, target)):
            try:
                previous, path = self.lookup(source, target, exclude=excluded)
            except ValueError:
                continue
            dt, da = transform_difference(previous, m)
            if dt > translation_gate or da > yaw_gate:
                raise ValueError(f'Conflicting existing relation/cycle via {path}: {dt:.3f}m, {da:.3f}rad')
        self.edges = [e for e in self.edges if
                      frozenset((e['source'], e['target'])) != frozenset((source, target))]
        self.edges.append(dict(source=source, target=target, matrix=m.tolist(),
                               status='accepted', report=copy.deepcopy(report)))

    def payload(self):
        return dict(schema_version=1, convention='T_target_source',
                    maps=self.versions, edges=self.edges)

    def save(self, path):
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        handle = tempfile.NamedTemporaryFile('w', dir=path.parent, delete=False)
        try:
            with handle:
                json.dump(self.payload(), handle, indent=2, allow_nan=False)
                handle.write('\n')
                handle.flush()
                os.fsync(handle.fileno())
            os.replace(handle.name, path)
        finally:
            Path(handle.name).unlink(missing_ok=True)


def voxel_sample(points, cell=.05, maximum=700):
    p = np.asarray(points, dtype=float)
    if p.ndim != 2 or p.shape[1] != 2 or not np.isfinite(p).all() or len(p) < 3:
        raise ValueError('Too few or invalid scan points')
    _, index = np.unique(np.floor(p / cell).astype(np.int64), axis=0, return_index=True)
    p = p[np.sort(index)]
    if len(p) > maximum:
        p = p[np.linspace(0, len(p)-1, maximum).astype(int)]
    return p


def pair_metrics(source, target, matrix, inlier_distance=.15, cap=.5):
    s, t = np.asarray(source), np.asarray(target)
    moved = transform_points(matrix, s)
    d1 = cKDTree(t).query(moved)[0]
    d2 = cKDTree(moved).query(t)[0]
    d = np.r_[d1, d2]
    return dict(loss=float(np.mean(np.minimum(d1, cap)**2) + np.mean(np.minimum(d2, cap)**2)),
                p90_m=float(np.quantile(d, .90)), mean_m=float(d.mean()),
                source_overlap=float(np.mean(d1 <= inlier_distance)),
                target_overlap=float(np.mean(d2 <= inlier_distance)))


def register_scans(source, target, max_separation=4., angular_starts=36,
                   min_overlap=.60, inlier_distance=.15, max_inlier_rmse=.09,
                   ambiguity_ratio=.08):
    """Bounded multi-start rigid scan registration with competing-mode rejection.

    Source/target coordinates must be in their own base anchors, not map frames.
    A 'pass' is a geometric gate only, not a proof that robots met or are identified.
    """
    if (max_separation <= 0 or angular_starts < 4 or not 0 < min_overlap <= 1 or
            inlier_distance <= 0 or max_inlier_rmse <= 0 or ambiguity_ratio < 0):
        raise ValueError('Invalid registration settings')
    s, t = voxel_sample(source), voxel_sample(target)
    if min(len(s), len(t)) < 40:
        raise ValueError('Need at least 40 spatially distinct points in each scan cloud')
    # Reject almost collinear observations (a single wall).
    if min(np.linalg.eigvalsh(np.cov(s.T))[0], np.linalg.eigvalsh(np.cov(t.T))[0]) < .03:
        raise ValueError('Insufficient 2D geometry; observe corners/multiple walls')
    ts, tt = cKDTree(s), cKDTree(t)
    def loss(z):
        m = se2(z[1], z[2], z[0])
        ds = tt.query(transform_points(m, s))[0]
        dt = ts.query(transform_points(inverse(m), t))[0]
        return float(np.mean(np.minimum(ds, .5)**2) + np.mean(np.minimum(dt, .5)**2))
    candidates = []
    for angle in np.linspace(-math.pi, math.pi, angular_starts, endpoint=False):
        rot = se2(yaw=angle)[:2, :2]
        initial_t = np.clip(t.mean(0) - rot @ s.mean(0), -max_separation*.9, max_separation*.9)
        fit = minimize(loss, [angle, *initial_t], method='Powell',
                       bounds=[(angle-.45, angle+.45), (-max_separation, max_separation),
                               (-max_separation, max_separation)],
                       options={'maxiter':100, 'xtol':1e-5, 'ftol':1e-7})
        if fit.success and np.isfinite(fit.fun):
            m = se2(fit.x[1], fit.x[2], fit.x[0])
            if np.linalg.norm(m[:2, 2]) <= max_separation:
                candidates.append((float(fit.fun), m))
    if not candidates:
        raise ValueError('Registration did not converge within encounter distance bound')
    candidates.sort(key=lambda item:item[0])
    best_loss, best = candidates[0]
    if np.linalg.norm(best[:2, 2]) >= max_separation-.05:
        raise ValueError('Registration reached maximum encounter distance')
    # A geometrically distinct mode with a nearly equal loss is ambiguous.
    for alternative_loss, alternative in candidates[1:]:
        dt, da = transform_difference(best, alternative)
        if (dt > .35 or da > .20) and alternative_loss <= best_loss*(1+ambiguity_ratio)+1e-5:
            raise ValueError('Ambiguous scan alignment; choose a less symmetric encounter area')
    metrics = validate_alignment(s, t, best, min_overlap, inlier_distance, max_inlier_rmse)
    metrics.update(optimizer_loss=best_loss, converged_starts=len(candidates),
                   method='bounded_multistart_rigid_nearest_neighbor')
    return best, metrics


def validate_alignment(source, target, matrix, min_overlap=.60,
                       inlier_distance=.15, max_inlier_rmse=.09):
    s, t = voxel_sample(source), voxel_sample(target)
    moved = transform_points(matrix, s)
    d1, i1 = cKDTree(t).query(moved)
    d2, _ = cKDTree(moved).query(t)
    inside = np.r_[d1[d1 <= inlier_distance], d2[d2 <= inlier_distance]]
    metrics = pair_metrics(s, t, matrix, inlier_distance)
    rmse = float(np.sqrt(np.mean(inside**2))) if len(inside) else float('inf')
    metrics['inlier_rmse_m'] = rmse
    if min(metrics['source_overlap'], metrics['target_overlap']) < min_overlap or rmse > max_inlier_rmse:
        raise ValueError(f'Insufficient scan overlap/fit quality: {metrics}')
    # Inlier target coverage must constrain both translation directions.
    matched = t[np.unique(i1[d1 <= inlier_distance])]
    if len(matched) < 20 or np.linalg.eigvalsh(np.cov(matched.T))[0] < .03:
        raise ValueError('Matched geometry is too narrow; relation is underconstrained')
    return metrics
