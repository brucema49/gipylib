"""Read-only refinement of recorded final road matches.

Lane selection uses past position samples. Turn bridges use both anchors and
are computed after the run. Neither operation consumes or writes filter state.
"""
from collections import deque
from dataclasses import dataclass
import math
import re

import numpy as np

from .road_geometry import project_polyline
from .road_types import RoadCandidate


def _width(value):
    match = re.fullmatch(r"(\d+(?:\.\d+)?)\s*(?:m)?", str(value).strip())
    return float(match[1]) if match and float(match[1]) > 0 else None


def _count(value):
    return int(value) if str(value).isdigit() and 1 <= int(value) <= 12 else None


def _lane_widths(tags, direction, has_reverse):
    value = tags.get(f"width:lanes:{direction}")
    if value is None and not has_reverse:
        value = tags.get("width:lanes")
    if value is None:
        return None
    widths = [_width(item) for item in str(value).split("|")]
    if any(item is None for item in widths) or not 1 <= len(widths) <= 12:
        return None
    # OSM lane tags run left to right looking in the travel direction.
    return np.asarray(widths[::-1], dtype=float)


def lane_centres(edge, has_reverse, lane_width, estimate_missing):
    """Return right-positive offsets from the OSM centreline and their provenance."""
    tags = edge.tags
    direction = "backward" if edge.edge_id.endswith(":rev") else "forward"
    opposite = "forward" if direction == "backward" else "backward"
    total = _count(tags.get("lanes"))
    count = _count(tags.get(f"lanes:{direction}"))
    other = _count(tags.get(f"lanes:{opposite}"))
    width = _width(tags.get("width"))
    own_width = _width(tags.get(f"width:{direction}"))
    other_width = _width(tags.get(f"width:{opposite}"))
    widths = _lane_widths(tags, direction, has_reverse)
    if widths is not None:
        if (count is not None and count != len(widths)) or (
                own_width is not None and abs(own_width-widths.sum()) > .3):
            return None
        count, own_width = len(widths), float(widths.sum())
    opposite_widths = _lane_widths(tags, opposite, True) if has_reverse else None
    if opposite_widths is not None:
        if (other is not None and other != len(opposite_widths)) or (
                other_width is not None and abs(other_width-opposite_widths.sum()) > .3):
            return None
        other, other_width = len(opposite_widths), float(opposite_widths.sum())
    estimated = width is None and (own_width is None or (has_reverse and other_width is None))
    if not has_reverse:
        count = count or total
        # A single OSM line with no usable lane subdivision can represent an
        # offset carriageway center in a coarse map. These are display-only
        # alternatives, both retaining the legal directed edge.
        if estimate_missing and widths is None and (count == 1 or (count is None and width is None and own_width is None)):
            return np.array([lane_width / 2, -lane_width / 2]), True
        if count is None or (width is None and own_width is None and not estimate_missing):
            return None
        width = own_width or width or count * lane_width
        if widths is not None:
            return width/2 - np.cumsum(widths) + widths/2, estimated
        return width / 2 - (np.arange(count) + .5) * width / count, estimated
    if tags.get("lanes:both_ways", "0") != "0" or tags.get("divider") not in (None, "", "no"):
        return None
    if total is not None:
        if count is None and other is not None:
            count = total - other
        if other is None and count is not None:
            other = total - count
        if count is None and other is None and total % 2 == 0:
            count = other = total // 2
    if count is None and other is None and total is None and tags.get("highway") in {
        "residential", "unclassified"
    } and (estimate_missing or (width is not None and 5 <= width <= 8)):
        count = other = 1
    if not count or not other or count < 1 or other < 1 or (total and count + other != total):
        return None
    if width is None:
        if own_width is not None and other_width is not None:
            width = own_width + other_width
        elif estimate_missing:
            width = (count + other) * lane_width
        else:
            return None
    directional_width = own_width or (width - other_width if other_width else width * count / (count + other))
    if not 0 < directional_width < width:
        return None
    if other_width is not None and abs(directional_width + other_width - width) > .3:
        return None
    if widths is not None:
        return width/2 - np.cumsum(widths) + widths/2, estimated
    return width / 2 - (np.arange(count) + .5) * directional_width / count, estimated


@dataclass
class Sample:
    row: dict
    time: float
    raw: np.ndarray
    sigma: float
    candidate: RoadCandidate | None = None
    display: np.ndarray | None = None


def lane_probabilities(centres, lateral, sigma, prior=None, movement=0.0, widths=None):
    """Probability mass in lane intervals with a causal adjacent-lane prior."""
    centres = np.asarray(centres, dtype=float)
    if len(centres) == 1:
        return np.ones(1)
    spacing = abs(float(centres[1]-centres[0]))
    if spacing <= 0:
        raise ValueError("lane centres must have positive spacing")
    # Map and inferred geometry uncertainty are added to the projected
    # navigation uncertainty rather than assigning a point to its nearest line.
    effective_sigma = math.hypot(max(.1, sigma), .75)
    scale = math.sqrt(2) * effective_sigma
    widths = np.full(len(centres), spacing) if widths is None else np.asarray(widths)
    masses = np.array([
        .5*(math.erf((centre+width/2-lateral)/scale)
            - math.erf((centre-width/2-lateral)/scale))
        for centre, width in zip(centres, widths, strict=True)
    ])
    if masses.sum() < .05:
        return np.zeros_like(masses)
    if prior is not None and len(prior) == len(centres):
        transition = np.eye(len(centres))
        for i in range(len(centres)):
            for j in (i-1, i+1):
                if 0 <= j < len(centres):
                    signed = (centres[j]-centres[i])*movement
                    probability = .12 if signed > spacing*.25 else .02
                    transition[i, j] = probability
                    transition[i, i] -= probability
        # Soften the history: adjacent high-rate navigation estimates are
        # correlated and should not create certainty by repeated evidence.
        masses *= .9*(np.asarray(prior) @ transition) + .1/len(centres)
    total = masses.sum()
    return masses / total if total > 1e-12 else np.zeros_like(masses)


def refine_display(rows, snapshot, horizontal_sigma, *, horizontal_covariance=None,
                   lane_width=3.5, estimate_missing=False):
    """Return one refined record per input row, preserving raw coordinates."""
    graph, frame = snapshot.graph, snapshot.frame
    vertices = {key: np.array([frame.to_enu(*p)[:2] for p in edge.geometry_lonlat])
                for key, edge in graph.edges.items()}
    samples = []
    history = deque()
    previous_lane = None
    direction_key = None
    covariance = horizontal_covariance if horizontal_covariance is not None else [None] * len(rows)
    for row, sigma, covariance_en in zip(rows, horizontal_sigma, covariance, strict=True):
        time = float(row["timestamp"])
        raw = frame.to_enu(float(row["raw_lon"]), float(row["raw_lat"]))[:2]
        sample = Sample(dict(row), time, raw, float(sigma))
        if samples and (time - samples[-1].time > .75
                        or row["snapshot_id"] != samples[-1].row["snapshot_id"]):
            history.clear()
            direction_key = previous_lane = None
        samples.append(sample)
        while history and time - history[0][0] > 2.0:
            history.popleft()
        movement = raw - history[0][1] if history else np.zeros(2)
        history.append((time, raw))
        key = row["edge_id"]
        if row["snapshot_id"] != graph.snapshot_id or row["status"] != "matched" or key not in graph.edges:
            continue
        edge = graph.edges[key]
        sample.display = frame.to_enu(float(row["display_lon"]), float(row["display_lat"]))[:2]
        projection = project_polyline(sample.display, vertices[key])
        sample.candidate = RoadCandidate(key, projection, tuple(frame.to_lonlat(projection.q_en)),
                                         0., edge.width_m, None, None)
        if row["display_level"] == "lane" or not key.endswith((":fwd", ":rev")):
            continue
        direction = (key.rsplit(":", 2)[0], key.rsplit(":", 1)[1])
        displacement = np.linalg.norm(movement)
        if displacement >= 2.0:
            direction_key = direction if movement @ np.asarray(projection.tangent_en) >= .75 * displacement else None
        if direction_key != direction:
            continue
        reverse = key.rsplit(":", 1)[0] + (":rev" if key.endswith(":fwd") else ":fwd")
        inferred = lane_centres(edge, reverse in graph.edges, lane_width, estimate_missing)
        if inferred is None:
            continue
        centres, estimated = inferred
        right = -np.asarray(projection.normal_en)
        lateral = (raw - projection.q_en) @ right
        if not math.isfinite(sigma) or sigma > 5:
            continue
        lateral_sigma = sigma
        if covariance_en is not None:
            variance = float(right @ covariance_en @ right)
            if not math.isfinite(variance) or variance < 0.0:
                continue
            lateral_sigma = math.sqrt(variance)
        direction_tag = 'forward' if key.endswith(':fwd') else 'backward'
        lane_count = _count(edge.tags.get(f'lanes:{direction_tag}')) or _count(edge.tags.get('lanes'))
        virtual_single_line = (estimated and reverse not in graph.edges
                               and lane_count in (None, 1) and len(centres) == 2)
        # An unambiguous travel-side offset need not agree with the raw
        # lateral position to within the multi-lane assignment gate. Bound
        # the offset by the already matched road's local support instead.
        distance_limit = 15 if len(centres) == 1 or virtual_single_line else 6
        if np.min(np.abs(lateral-centres)) > distance_limit:
            continue
        prior = None
        lateral_movement = 0.
        if previous_lane is not None and previous_lane[0] == direction and time-previous_lane[3] <= 2.:
            prior = previous_lane[1]
            lateral_movement = lateral-previous_lane[2]
        widths = _lane_widths(edge.tags, direction_tag, reverse in graph.edges)
        probabilities = lane_probabilities(centres, lateral, lateral_sigma, prior, lateral_movement, widths)
        previous_lane = (direction, probabilities, lateral, time)
        order = np.argsort(-probabilities)
        best = int(order[0])
        if virtual_single_line:
            best = 0  # travel-side convention for a virtual pair, not physical lane attribution
        elif len(order) > 1 and (probabilities[best] < .8 or lateral_sigma > 1.8):
            continue
        sample.display = np.asarray(projection.q_en) + centres[best] * right
        lon, lat = frame.to_lonlat(sample.display)
        provenance = "assumed_lane_width" if estimated else "tagged_width"
        sample.row.update(display_lon=lon, display_lat=lat, display_level="lane",
                          source="inferred_lane_" + provenance, lane_id=f"{key}:right:{best+1}")
    _bridge_gaps(samples, snapshot, vertices)
    return [sample.row for sample in samples]


def _bridge_gaps(samples, snapshot, vertices):
    left = None
    for right, end in enumerate(samples):
        if end.candidate is None:
            continue
        if left is not None and right > left + 1:
            start = samples[left]
            gap = samples[left+1:right]
            bridge = _turn_curve(start, gap, end, snapshot, vertices)
            if bridge is not None:
                for item, point in zip(gap, bridge, strict=True):
                    lon, lat = snapshot.frame.to_lonlat(point)
                    item.row.update(status="matched", display_level="turn", source="turn_bridge",
                                    display_lon=lon, display_lat=lat, edge_id="", lane_id="",
                                    degradation_reason="offline_turn_bridge")
        left = right


def _turn_curve(start, gap, end, snapshot, vertices):
    span = end.time - start.time
    samples = [start, *gap, end]
    if not 0 < span <= 12 or any(
        item.row["snapshot_id"] != start.row["snapshot_id"] or not 0 <= item.sigma <= 3.5
        for item in samples
    ) or any(item.row["status"] != "ambiguous" for item in gap):
        return None
    if max(np.diff([item.time for item in samples])) > .75:
        return None
    a, b = start.candidate, end.candidate
    t0, t1 = np.array(a.projection.tangent_en), np.array(b.projection.tangent_en)
    if not -.80 <= t0 @ t1 <= .85:
        return None
    raw = np.array([item.raw for item in samples])
    steps = np.linalg.norm(np.diff(raw, axis=0), axis=1)
    distance = steps.sum()
    if distance < 5 or distance / span < 1.5:
        return None
    if (raw[min(3, len(raw)-1)]-raw[0]) @ t0 <= 0 or (raw[-1]-raw[max(0, len(raw)-4)]) @ t1 <= 0:
        return None
    route = snapshot.router.transition(a, b, distance*1.55 + 8)
    if route is None or abs(route.length_m-distance) > max(10., .4 * distance):
        return None
    # Fit cubic endpoint handles to the measured approach and turn, constrained
    # to follow the two directed tangents. Parameterize by measured arc length.
    u = (np.cumsum(steps)[:-1]/distance)[:, None]
    v = 1-u
    p0, p3 = start.display, end.display
    base = (v**3+3*v*v*u)*p0 + (u**3+3*u*u*v)*p3
    controls = np.stack((3*v*v*u*t0, -3*u*u*v*t1), axis=-1)
    handles = np.linalg.lstsq(controls.reshape(-1, 2), (raw[1:-1]-base).ravel(), rcond=None)[0]
    handles = np.clip(handles, .5, .55 * distance)
    curve = base + controls @ handles
    if np.max(np.linalg.norm(curve - raw[1:-1], axis=1)) > 6:
        return None
    check = np.linspace(0, 1, max(9, 3*len(samples)))[:, None]
    other = 1-check
    p1 = p0 + t0*handles[0]
    p2 = p3 - t1*handles[1]
    dense = other**3*p0 + 3*other**2*check*p1 + 3*other*check**2*p2 + check**3*p3
    for point in dense:
        if min(project_polyline(point, vertices[key]).distance_m for key in route.path_edge_ids) > 7:
            return None
    return curve
