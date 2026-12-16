"""Box-cell evidence from direct laser rays, without a fine planning map.

A face occupying a neighbouring box cell must lie before that cell's centre
and extend across the direction of approach. A side face parallel to the
approach, or the near face of a box beyond the cell, is insufficient evidence.
"""
from dataclasses import dataclass
import math


MIN_FACE_SPAN = 0.10
MIN_FACE_POINTS = 4
FACE_RESIDUAL = 0.015
MAX_POINT_GAP = 0.04
CENTRE_TOLERANCE = 0.025


@dataclass(frozen=True)
class BoxObservation:
    state: object
    reason: str
    face_depth: object = None
    face_span: float = 0.0
    clear_rays: int = 0


def _face(points, near, far):
    # Deterministic line candidates support rotated box faces (up to 45 deg).
    # Test points remain actual scan returns, not occupancy pixels.
    stride = max(1, math.ceil(len(points)/16))
    candidates = points[::stride]
    if points and points[-1] not in candidates:
        candidates.append(points[-1])
    faces = []
    for index, (d1, l1) in enumerate(candidates):
        for d2, l2 in candidates[index+1:]:
            dd, dl = d2-d1, l2-l1
            if abs(dl) < MIN_FACE_SPAN*0.6 or abs(dd) > abs(dl)+1e-9:
                continue  # Parallel side walls cannot become blocking faces.
            slope = dd/dl
            depth = d1-slope*l1
            if not near <= depth <= far:
                continue
            scale = math.sqrt(1+slope*slope)
            inliers = sorted(l for d, l in points if abs(d-depth-slope*l)/scale <= FACE_RESIDUAL)
            groups = []
            for lateral in inliers:
                if not groups or lateral-groups[-1][-1] > MAX_POINT_GAP:
                    groups.append([])
                groups[-1].append(lateral)
            for group in groups:
                if (len(group) >= MIN_FACE_POINTS and group[-1]-group[0] >= MIN_FACE_SPAN-1e-9 and
                        group[0] <= CENTRE_TOLERANCE and group[-1] >= -CENTRE_TOLERANCE):
                    width = group[-1]-group[0]
                    faces.append((depth, width))
    if not faces:
        return None
    # First face along the corridor, rather than the widest farther wall.
    # Fits to one noisy physical surface can differ by up to two residuals;
    # retain the widest supported fit within that depth uncertainty.
    nearest = min(depth for depth, _ in faces)
    return max((face for face in faces if face[0] <= nearest+2*FACE_RESIDUAL),
               key=lambda face: face[1])


def observe_box(robot, laser, rays, target, cell_size=0.35):
    """Return occupied/free/unknown for an adjacent box cell.

    Coordinates share one continuous frame (odom in the robot adapter). Rays
    are (unit_x, unit_y, measured_range_or_None). Free requires direct beams
    crossing the cell centre; missing or occluded observations stay unknown.
    """
    dx, dy = target[0]-robot[0], target[1]-robot[1]
    distance = math.hypot(dx, dy)
    if distance < 0.10 or distance > 3*cell_size+0.10:
        return BoxObservation(None, 'invalid neighbour geometry')
    ux, uy = dx/distance, dy/distance
    vx, vy = -uy, ux
    lx, ly = laser[0]-robot[0], laser[1]-robot[1]
    laser_depth, laser_side = lx*ux+ly*uy, lx*vx+ly*vy
    near = max(0.04, distance-cell_size/2-0.03)
    # A box centred in this cell presents its near face BEFORE its centre.
    # A wall at the far boundary belongs to the next box, not this cell.
    far = distance+0.02
    points, clear = [], []
    for rx, ry, measured in rays:
        if measured is None or not math.isfinite(measured) or measured <= 0:
            continue
        along, across = rx*ux+ry*uy, rx*vx+ry*vy
        depth = laser_depth+measured*along
        lateral = laser_side+measured*across
        if near <= depth <= far and abs(lateral) <= cell_size/2+0.03:
            points.append((depth, lateral))
        if along <= 0:
            continue
        to_centre = (distance-laser_depth)/along
        centre_lateral = laser_side+to_centre*across
        if to_centre >= 0 and abs(centre_lateral) <= 0.06 and depth >= distance+0.03:
            clear.append(centre_lateral)
    face = _face(points, near, far)
    if face is not None:
        return BoxObservation(1, 'direct box face', face[0], face[1], len(clear))
    if (len(clear) >= 4 and max(clear)-min(clear) >= 0.06 and
            min(clear) <= 0.02 and max(clear) >= -0.02):
        return BoxObservation(0, 'rays cross cell centre', clear_rays=len(clear))
    return BoxObservation(None, 'occluded or insufficient direct evidence', clear_rays=len(clear))


def combine_observations(observations):
    """Require agreement from distinct scan frames; contradictory rays defer."""
    blocked = [o for o in observations if o.state == 1]
    free = [o for o in observations if o.state == 0]
    if blocked and free:
        return None
    if len(blocked) >= 2 and max(o.face_depth for o in blocked)-min(o.face_depth for o in blocked) <= 0.04:
        return 1
    if len(free) >= 2:
        return 0
    return None
