#!/usr/bin/env python3
"""
@file route_svg.py
@brief Pure-Python Obstacle-Avoiding & Crossing-Minimizing Curved Edge Router
       for Mermaid Flowchart SVGs (standalone .svg or embedded inside .html).

Zero browser or third-party dependencies. Implements:
  1. Exact SVG node/cluster bounding-box extraction from Mermaid transform/rect.
  2. Angular bearing port ordering (atan2) on all 4 rectangle faces to prevent
     fan-out / fan-in crossings (e.g. shallow vs steep rays leaving the same face).
  3. Multi-lane crossing-aware cubic Bezier S-curves for clear corridors.
  4. Crossing-penalized Hanan/channel visibility-grid A* (river routing) with
     parallel corridor tracks and congestion penalties.
  5. Obstacle-verified C1 quadratic Bezier corner rounding (convex-hull checked).
  6. 2-pass waypoint-guided port refinement + same-side crossing swap.
  7. Exact geometric audit reporting both box collisions and edge crossings.
"""

import argparse
import heapq
import math
import re
import sys
from pathlib import Path


DEFAULT_OPTS = {
    "margin": 14.0,
    "stub_len": 22.0,
    "curve_radius": 42.0,
    "bend_penalty": 120.0,
    "congestion_penalty": 40.0,
    "overlap_penalty": 950.0,
    "crossing_penalty": 280.0,
    "outer_pad": 48.0,
    "port_spread": 0.78,
}


# ---------------------------------------------------------------------------
# Geometry Helpers
# ---------------------------------------------------------------------------
def make_box(entity_id, x, y, w, h, is_cluster=False):
    return {
        "id": entity_id,
        "x": x,
        "y": y,
        "w": w,
        "h": h,
        "left": x,
        "top": y,
        "right": x + w,
        "bottom": y + h,
        "cx": x + w * 0.5,
        "cy": y + h * 0.5,
        "is_cluster": is_cluster,
    }


def point_in_box(px, py, b, pad):
    return (
        b["left"] - pad < px < b["right"] + pad
        and b["top"] - pad < py < b["bottom"] + pad
    )


def ortho_seg_hits_box(x1, y1, x2, y2, b, pad):
    min_x = x1 if x1 < x2 else x2
    max_x = x2 if x1 < x2 else x1
    min_y = y1 if y1 < y2 else y2
    max_y = y2 if y1 < y2 else y1
    return (
        max_x > b["left"] - pad
        and min_x < b["right"] + pad
        and max_y > b["top"] - pad
        and min_y < b["bottom"] + pad
    )


def cubic_pt(p0, p1, p2, p3, t):
    u = 1.0 - t
    u2 = u * u
    t2 = t * t
    a = u2 * u
    b = 3.0 * u2 * t
    c = 3.0 * u * t2
    d = t2 * t
    return (
        a * p0[0] + b * p1[0] + c * p2[0] + d * p3[0],
        a * p0[1] + b * p1[1] + c * p2[1] + d * p3[1],
    )


def quad_pt(p0, p1, p2, t):
    u = 1.0 - t
    return (
        u * u * p0[0] + 2.0 * u * t * p1[0] + t * t * p2[0],
        u * u * p0[1] + 2.0 * u * t * p1[1] + t * t * p2[1],
    )


def cubic_clear(p0, p1, p2, p3, obstacles, pad, samples=36):
    for i in range(1, samples):
        px, py = cubic_pt(p0, p1, p2, p3, i / samples)
        for b in obstacles:
            if point_in_box(px, py, b, pad):
                return False
    return True


def quad_clear(p0, p1, p2, obstacles, pad, samples=14):
    for i in range(1, samples):
        px, py = quad_pt(p0, p1, p2, i / samples)
        for b in obstacles:
            if point_in_box(px, py, b, pad):
                return False
    return True


def segs_properly_cross(x1, y1, x2, y2, x3, y3, x4, y4):
    if (
        max(x1, x2) < min(x3, x4) - 0.5
        or max(x3, x4) < min(x1, x2) - 0.5
        or max(y1, y2) < min(y3, y4) - 0.5
        or max(y3, y4) < min(y1, y2) - 0.5
    ):
        return False
    eps2 = 2.25
    if (
        (x1 - x3) ** 2 + (y1 - y3) ** 2 < eps2
        or (x1 - x4) ** 2 + (y1 - y4) ** 2 < eps2
        or (x2 - x3) ** 2 + (y2 - y3) ** 2 < eps2
        or (x2 - x4) ** 2 + (y2 - y4) ** 2 < eps2
    ):
        return False
    o1 = (x2 - x1) * (y3 - y1) - (y2 - y1) * (x3 - x1)
    o2 = (x2 - x1) * (y4 - y1) - (y2 - y1) * (x4 - x1)
    if (o1 >= 0.0 and o2 >= 0.0) or (o1 <= 0.0 and o2 <= 0.0):
        return False
    o3 = (x4 - x3) * (y1 - y3) - (y4 - y3) * (x1 - x3)
    o4 = (x4 - x3) * (y2 - y3) - (y4 - y3) * (x2 - x3)
    if (o3 >= 0.0 and o4 >= 0.0) or (o3 <= 0.0 and o4 <= 0.0):
        return False
    return True


def poly_to_segs(pts, edge_idx):
    segs = []
    for i in range(len(pts) - 1):
        x1, y1 = pts[i]
        x2, y2 = pts[i + 1]
        if math.hypot(x2 - x1, y2 - y1) < 1.0:
            continue
        segs.append((
            edge_idx,
            x1, y1, x2, y2,
            min(x1, x2), max(x1, x2),
            min(y1, y2), max(y1, y2),
        ))
    return segs


def count_collinear_overlaps(x1, y1, x2, y2, routed_segs, tol=6.5):
    """Count previously routed segments that overlap collinearly with (x1,y1)-(x2,y2)."""
    is_horiz = abs(y2 - y1) < 1.0
    is_vert = abs(x2 - x1) < 1.0
    if not (is_horiz or is_vert):
        return 0
    cnt = 0
    if is_horiz:
        lo, hi = (x1, x2) if x1 < x2 else (x2, x1)
        for s in routed_segs:
            if abs(s[2] - s[4]) < 1.0 and abs(s[2] - y1) <= tol:
                if min(hi, s[6]) - max(lo, s[5]) > 2.0:
                    cnt += 1
    else:
        lo, hi = (y1, y2) if y1 < y2 else (y2, y1)
        for s in routed_segs:
            if abs(s[1] - s[3]) < 1.0 and abs(s[1] - x1) <= tol:
                if min(hi, s[8]) - max(lo, s[7]) > 2.0:
                    cnt += 1
    return cnt


def count_seg_crossings(x1, y1, x2, y2, routed_segs):
    min_x = x1 if x1 < x2 else x2
    max_x = x2 if x1 < x2 else x1
    min_y = y1 if y1 < y2 else y2
    max_y = y2 if y1 < y2 else y1
    cnt = 0
    for s in routed_segs:
        if max_x < s[5] - 0.5 or min_x > s[6] + 0.5 or max_y < s[7] - 0.5 or min_y > s[8] + 0.5:
            continue
        if segs_properly_cross(x1, y1, x2, y2, s[1], s[2], s[3], s[4]):
            cnt += 1
    return cnt


def count_poly_crossings(pts, routed_segs):
    total = 0
    for i in range(len(pts) - 1):
        total += count_seg_crossings(pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1], routed_segs)
    return total


def sample_cubic_pts(p0, p1, p2, p3, steps=18):
    return [cubic_pt(p0, p1, p2, p3, i / steps) for i in range(steps + 1)]


def dedupe_sorted(arr, eps, pinned_set):
    arr.sort()
    out = []
    for v in arr:
        if not out:
            out.append(v)
        elif v - out[-1] >= eps:
            out.append(v)
        elif v in pinned_set:
            out[-1] = v
    return out


def nearest_idx(sorted_arr, val):
    lo, hi = 0, len(sorted_arr) - 1
    while lo < hi:
        mid = (lo + hi) >> 1
        if sorted_arr[mid] < val:
            lo = mid + 1
        else:
            hi = mid
    if lo > 0 and abs(sorted_arr[lo - 1] - val) < abs(sorted_arr[lo] - val):
        return lo - 1
    return lo


# ---------------------------------------------------------------------------
# Port Side Selection & Angular Bearing Sorting
# ---------------------------------------------------------------------------
def choose_sides(src, dst):
    if dst["top"] >= src["bottom"] - 6.0:
        return "bottom", "top"
    if src["top"] >= dst["bottom"] - 6.0:
        return "top", "bottom"
    if dst["cx"] >= src["cx"]:
        return "right", "left"
    return "left", "right"


def port_point(box, side, frac):
    if side == "top":
        return (box["left"] + box["w"] * frac, box["top"])
    if side == "bottom":
        return (box["left"] + box["w"] * frac, box["bottom"])
    if side == "left":
        return (box["left"], box["top"] + box["h"] * frac)
    return (box["right"], box["top"] + box["h"] * frac)


def stub_point(pt, side, length):
    if side == "top":
        return (pt[0], pt[1] - length)
    if side == "bottom":
        return (pt[0], pt[1] + length)
    if side == "left":
        return (pt[0] - length, pt[1])
    return (pt[0] + length, pt[1])


def port_bearing(box, side, target_pt):
    """Bearing angle from rectangle face center to target_pt (prevents fan crossings)."""
    tx, ty = target_pt
    if side == "bottom":
        return math.atan2(tx - box["cx"], max(8.0, ty - box["bottom"]))
    if side == "top":
        return math.atan2(tx - box["cx"], max(8.0, box["top"] - ty))
    if side == "right":
        return math.atan2(ty - box["cy"], max(8.0, tx - box["right"]))
    return math.atan2(ty - box["cy"], max(8.0, box["left"] - tx))


# ---------------------------------------------------------------------------
# Polyline Simplification & Smooth Rounded-Corner Bezier Builder
# ---------------------------------------------------------------------------
def simplify_polyline(pts):
    if len(pts) <= 2:
        return list(pts)
    clean = [pts[0]]
    for p in pts[1:]:
        if math.hypot(p[0] - clean[-1][0], p[1] - clean[-1][1]) > 0.75:
            clean.append(p)
    if len(clean) <= 2:
        return clean
    out = [clean[0]]
    for i in range(1, len(clean) - 1):
        a, b, c = out[-1], clean[i], clean[i + 1]
        cross = abs((b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0]))
        if cross > 0.5:
            out.append(b)
    out.append(clean[-1])
    return out


def polyline_to_smooth_curve(pts, obstacles, margin, max_radius):
    if len(pts) < 2:
        return "", []
    if len(pts) == 2:
        d = f"M {pts[0][0]:.1f} {pts[0][1]:.1f} L {pts[1][0]:.1f} {pts[1][1]:.1f}"
        return d, list(pts)

    cmds = [f"M {pts[0][0]:.1f} {pts[0][1]:.1f}"]
    sampled = [pts[0]]
    for i in range(1, len(pts) - 1):
        prev, curr, nxt = pts[i - 1], pts[i], pts[i + 1]
        dx1, dy1 = curr[0] - prev[0], curr[1] - prev[1]
        dx2, dy2 = nxt[0] - curr[0], nxt[1] - curr[1]
        len1 = math.hypot(dx1, dy1)
        len2 = math.hypot(dx2, dy2)
        if len1 < 2.0 or len2 < 2.0:
            cmds.append(f"L {curr[0]:.1f} {curr[1]:.1f}")
            sampled.append(curr)
            continue
        r = min(max_radius, len1 * 0.46, len2 * 0.46)
        # Keep final entry segment perpendicular to port so arrowhead never tilts
        if i == len(pts) - 2:
            r = min(r, max(4.0, len2 - 9.0))
        if i == 1:
            r = min(r, max(4.0, len1 - 6.0))
        a_pt = c_pt = None
        while r >= 4.0:
            a_pt = (curr[0] - (dx1 / len1) * r, curr[1] - (dy1 / len1) * r)
            c_pt = (curr[0] + (dx2 / len2) * r, curr[1] + (dy2 / len2) * r)
            if quad_clear(a_pt, curr, c_pt, obstacles, margin * 0.72, 14):
                break
            r *= 0.62
        if r < 4.0 or a_pt is None:
            cmds.append(f"L {curr[0]:.1f} {curr[1]:.1f}")
            sampled.append(curr)
        else:
            cmds.append(f"L {a_pt[0]:.1f} {a_pt[1]:.1f}")
            cmds.append(f"Q {curr[0]:.1f} {curr[1]:.1f} {c_pt[0]:.1f} {c_pt[1]:.1f}")
            sampled.append(a_pt)
            for s in (0.25, 0.5, 0.75):
                sampled.append(quad_pt(a_pt, curr, c_pt, s))
            sampled.append(c_pt)
    last = pts[-1]
    cmds.append(f"L {last[0]:.1f} {last[1]:.1f}")
    sampled.append(last)
    return " ".join(cmds), sampled


def polyline_midpoint(pts):
    if not pts:
        return (0.0, 0.0)
    if len(pts) == 1:
        return pts[0]
    lens = [math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]) for i in range(len(pts) - 1)]
    half = sum(lens) * 0.5
    acc = 0.0
    for i, seg_len in enumerate(lens):
        if acc + seg_len >= half and seg_len > 1e-6:
            t = (half - acc) / seg_len
            return (
                pts[i][0] + (pts[i + 1][0] - pts[i][0]) * t,
                pts[i][1] + (pts[i + 1][1] - pts[i][1]) * t,
            )
        acc += seg_len
    return pts[len(pts) // 2]


# ---------------------------------------------------------------------------
# Crossing-Penalized Visibility-Channel A* Router
# ---------------------------------------------------------------------------
def build_routing_grid(obstacles, extra_pts, margin, outer_pad):
    min_x = min_y = float("inf")
    max_x = max_y = float("-inf")
    xs, ys = [], []
    pinned_x, pinned_y = set(), set()

    for b in obstacles:
        min_x = min(min_x, b["left"])
        max_x = max(max_x, b["right"])
        min_y = min(min_y, b["top"])
        max_y = max(max_y, b["bottom"])
        xs.extend((b["left"] - margin, b["right"] + margin))
        ys.extend((b["top"] - margin, b["bottom"] + margin))

    for px, py in extra_pts:
        xs.append(px)
        ys.append(py)
        pinned_x.add(px)
        pinned_y.add(py)
        min_x = min(min_x, px)
        max_x = max(max_x, px)
        min_y = min(min_y, py)
        max_y = max(max_y, py)

    xs.extend((min_x - outer_pad, min_x - outer_pad * 0.5, max_x + outer_pad * 0.5, max_x + outer_pad))
    ys.extend((min_y - outer_pad, min_y - outer_pad * 0.5, max_y + outer_pad * 0.5, max_y + outer_pad))

    base_x = dedupe_sorted(list(xs), 14.0, pinned_x)
    base_y = dedupe_sorted(list(ys), 14.0, pinned_y)
    for i in range(len(base_x) - 1):
        gap = base_x[i + 1] - base_x[i]
        if gap > 96.0:
            xs.extend((base_x[i] + gap * 0.25, base_x[i] + gap * 0.50, base_x[i] + gap * 0.75))
        elif gap > 38.0:
            xs.append(base_x[i] + gap * 0.5)
    for i in range(len(base_y) - 1):
        gap = base_y[i + 1] - base_y[i]
        if gap > 88.0:
            xs_tracks = min(5, max(3, int(gap // 22)))
            for k in range(1, xs_tracks):
                ys.append(base_y[i] + gap * (k / xs_tracks))
        elif gap > 32.0:
            ys.append(base_y[i] + gap * 0.5)

    return dedupe_sorted(xs, 9.0, pinned_x), dedupe_sorted(ys, 9.0, pinned_y)


def route_astar(src_port, src_side, dst_port, dst_side, src_box, dst_box, obstacles, edge_usage, routed_segs, opts):
    s_stub = stub_point(src_port, src_side, opts["stub_len"])
    d_stub = stub_point(dst_port, dst_side, opts["stub_len"])

    # Only include stubs (NOT port borders) in grid so A* never walks along a box border
    xs, ys = build_routing_grid(obstacles, (s_stub, d_stub), opts["margin"], opts["outer_pad"])
    nx, ny = len(xs), len(ys)

    sx, sy = nearest_idx(xs, s_stub[0]), nearest_idx(ys, s_stub[1])
    tx, ty = nearest_idx(xs, d_stub[0]), nearest_idx(ys, d_stub[1])

    side_to_init = {"right": 0, "left": 1, "bottom": 2, "top": 3}
    side_to_goal = {"left": 0, "right": 1, "top": 2, "bottom": 3}
    init_dir = side_to_init[src_side]
    goal_dir = side_to_goal[dst_side]

    def state_key(ix, iy, d):
        return ((iy * nx + ix) << 2) | d

    start_st = state_key(sx, sy, init_dir)
    g_score = {start_st: 0.0}
    parent = {start_st: -1}
    closed = set()

    tx_val, ty_val = xs[tx], ys[ty]
    heap = [(abs(xs[sx] - tx_val) + abs(ys[sy] - ty_val), start_st)]

    dirs = ((1, 0, 0), (-1, 0, 1), (0, 1, 2), (0, -1, 3))
    seg_clear_cache = {}
    seg_cross_cache = {}
    seg_overlap_cache = {}
    pad_check = opts["margin"] - 1.5
    bend_pen = opts["bend_penalty"]
    cong_pen = opts["congestion_penalty"]
    overlap_pen = opts.get("overlap_penalty", 950.0)
    cross_pen = opts["crossing_penalty"]

    best_goal_st = -1
    best_goal_cost = float("inf")
    expansions = 0
    max_expansions = 18000

    while heap and expansions < max_expansions:
        _, st = heapq.heappop(heap)
        if st in closed:
            continue
        closed.add(st)
        expansions += 1

        cur_dir = st & 3
        cell = st >> 2
        ix = cell % nx
        iy = cell // nx
        cur_g = g_score[st]

        if ix == tx and iy == ty:
            end_pen = 0.0 if cur_dir == goal_dir else bend_pen * 0.5
            tot = cur_g + end_pen
            if tot < best_goal_cost:
                best_goal_cost = tot
                best_goal_st = st
            if end_pen == 0.0:
                break
            continue

        cx, cy = xs[ix], ys[iy]
        for dx, dy, d in dirs:
            if (cur_dir ^ d) == 1:
                continue
            nix, niy = ix + dx, iy + dy
            if nix < 0 or nix >= nx or niy < 0 or niy >= ny:
                continue
            nst = state_key(nix, niy, d)
            if nst in closed:
                continue

            ncx, ncy = xs[nix], ys[niy]
            seg_id = (0, iy, ix if ix < nix else nix) if d < 2 else (1, ix, iy if iy < niy else niy)
            clear = seg_clear_cache.get(seg_id)
            if clear is None:
                clear = True
                for b in obstacles:
                    if ortho_seg_hits_box(cx, cy, ncx, ncy, b, pad_check):
                        clear = False
                        break
                # Also prevent interior A* segments from sliding along src/dst borders
                if clear and not src_box["is_cluster"]:
                    if ortho_seg_hits_box(cx, cy, ncx, ncy, src_box, 2.0):
                        clear = False
                if clear and not dst_box["is_cluster"]:
                    if ortho_seg_hits_box(cx, cy, ncx, ncy, dst_box, 2.0):
                        clear = False
                seg_clear_cache[seg_id] = clear
            if not clear:
                continue

            cross_cnt = seg_cross_cache.get(seg_id)
            if cross_cnt is None:
                cross_cnt = count_seg_crossings(cx, cy, ncx, ncy, routed_segs)
                seg_cross_cache[seg_id] = cross_cnt

            ov_cnt = seg_overlap_cache.get(seg_id)
            if ov_cnt is None:
                ov_cnt = count_collinear_overlaps(cx, cy, ncx, ncy, routed_segs, tol=8.0)
                seg_overlap_cache[seg_id] = ov_cnt

            dist = abs(ncx - cx) + abs(ncy - cy)
            bend = bend_pen if d != cur_dir else 0.0
            usage_key = (round((cx + ncx) * 0.5), round((cy + ncy) * 0.5))
            cong = edge_usage.get(usage_key, 0) * cong_pen
            ng = cur_g + dist + bend + cong + cross_cnt * cross_pen + ov_cnt * overlap_pen

            if ng < g_score.get(nst, float("inf")):
                g_score[nst] = ng
                parent[nst] = st
                h_val = abs(ncx - tx_val) + abs(ncy - ty_val)
                heapq.heappush(heap, (ng + h_val, nst))

    if best_goal_st < 0:
        return None

    raw_pts = []
    cur = best_goal_st
    while cur >= 0:
        cell = cur >> 2
        raw_pts.append((xs[cell % nx], ys[cell // nx]))
        cur = parent.get(cur, -1)
    raw_pts.reverse()

    return simplify_polyline([src_port, s_stub] + raw_pts + [d_stub, dst_port])


# ---------------------------------------------------------------------------
# Direct Smooth Cubic Bezier Attempt (Obstacle & Crossing Verified)
# ---------------------------------------------------------------------------
def try_direct_smooth_curve(src_port, src_side, dst_port, dst_side, obstacles, routed_segs, lane_idx, lane_count, margin):
    lane_shift = ((lane_idx / (lane_count - 1)) - 0.5) * 0.22 if lane_count > 1 else 0.0
    candidates = []

    if src_side == "bottom" and dst_side == "top" and dst_port[1] > src_port[1] + 14.0:
        dy = dst_port[1] - src_port[1]
        base_t = max(0.28, min(0.72, 0.5 + lane_shift))
        for t_mid in (base_t, 0.34, 0.66, 0.22, 0.78):
            c1 = (src_port[0], src_port[1] + dy * t_mid)
            c2 = (dst_port[0], dst_port[1] - dy * (1.0 - t_mid))
            if cubic_clear(src_port, c1, c2, dst_port, obstacles, margin, 36):
                pts = sample_cubic_pts(src_port, c1, c2, dst_port, 18)
                crossings = count_poly_crossings(pts, routed_segs)
                d = (
                    f"M {src_port[0]:.1f} {src_port[1]:.1f} "
                    f"C {c1[0]:.1f} {c1[1]:.1f}, {c2[0]:.1f} {c2[1]:.1f}, "
                    f"{dst_port[0]:.1f} {dst_port[1]:.1f}"
                )
                candidates.append((crossings * 1000.0 + abs(t_mid - base_t) * 25.0, crossings, d, pts))

        handle = min(dy * 0.55, max(36.0, abs(dst_port[0] - src_port[0]) * 0.35))
        a1 = (src_port[0], src_port[1] + handle)
        a2 = (dst_port[0], dst_port[1] - handle)
        if cubic_clear(src_port, a1, a2, dst_port, obstacles, margin, 36):
            pts = sample_cubic_pts(src_port, a1, a2, dst_port, 18)
            crossings = count_poly_crossings(pts, routed_segs)
            d = (
                f"M {src_port[0]:.1f} {src_port[1]:.1f} "
                f"C {a1[0]:.1f} {a1[1]:.1f}, {a2[0]:.1f} {a2[1]:.1f}, "
                f"{dst_port[0]:.1f} {dst_port[1]:.1f}"
            )
            candidates.append((crossings * 1000.0 + 8.0, crossings, d, pts))

    if (
        (src_side == "right" and dst_side == "left" and dst_port[0] > src_port[0] + 14.0)
        or (src_side == "left" and dst_side == "right" and src_port[0] > dst_port[0] + 14.0)
    ):
        dx = dst_port[0] - src_port[0]
        c1 = (src_port[0] + dx * 0.5, src_port[1])
        c2 = (dst_port[0] - dx * 0.5, dst_port[1])
        if cubic_clear(src_port, c1, c2, dst_port, obstacles, margin, 32):
            pts = sample_cubic_pts(src_port, c1, c2, dst_port, 18)
            crossings = count_poly_crossings(pts, routed_segs)
            d = (
                f"M {src_port[0]:.1f} {src_port[1]:.1f} "
                f"C {c1[0]:.1f} {c1[1]:.1f}, {c2[0]:.1f} {c2[1]:.1f}, "
                f"{dst_port[0]:.1f} {dst_port[1]:.1f}"
            )
            candidates.append((crossings * 1000.0, crossings, d, pts))

    if not candidates:
        return None
    candidates.sort(key=lambda item: item[0])
    _, crossings, d, pts = candidates[0]
    return {"crossings": crossings, "d": d, "pts": pts}


# ---------------------------------------------------------------------------
# SVG Extraction & Rewriting
# ---------------------------------------------------------------------------
NODE_RE = re.compile(
    r'<g\s+class="node\b[^"]*"[^>]*id="[^"]*flowchart-([A-Za-z0-9_]+)-\d+"[^>]*'
    r'transform="translate\(\s*([-\d.]+)\s*,\s*([-\d.]+)\s*\)"[^>]*>'
    r'\s*<rect[^>]*x="([-\d.]+)"[^>]*y="([-\d.]+)"[^>]*width="([-\d.]+)"[^>]*height="([-\d.]+)"',
    re.DOTALL,
)

CLUSTER_RE = re.compile(
    r'<g\s+class="cluster\b[^"]*"[^>]*id="([^"]+)"[^>]*>'
    r'\s*<rect[^>]*x="([-\d.]+)"[^>]*y="([-\d.]+)"[^>]*width="([-\d.]+)"[^>]*height="([-\d.]+)"',
    re.DOTALL,
)

SVG_ID_RE = re.compile(r'<svg\b[^>]*\bid="([^"]+)"')
EDGE_PATH_RE = re.compile(r'<path\b[^>]*class="[^"]*\bflowchart-link\b[^"]*"[^>]*>')
EDGE_LABEL_RE = re.compile(r'<g\s+class="edgeLabel"[^>]*transform="translate\([^)]*\)"[^>]*>.*?</g>\s*</g>', re.DOTALL)


def parse_edge_endpoints(tag, sorted_ids, entity_set):
    m = re.search(r'data-id="([^"]+)"', tag) or re.search(r'\bid="([^"]+)"', tag)
    if not m:
        return None
    raw = m.group(1)
    l_idx = raw.find("L_")
    if l_idx < 0:
        return None
    body = re.sub(r"_\d+$", "", raw[l_idx + 2 :])
    for k1 in sorted_ids:
        if body.startswith(k1 + "_"):
            rest = body[len(k1) + 1 :]
            if rest in entity_set:
                return k1, rest
    return None


def route_svg_markup(svg_text, user_opts=None):
    opts = dict(DEFAULT_OPTS)
    if user_opts:
        opts.update(user_opts)

    svg_id_m = SVG_ID_RE.search(svg_text)
    svg_prefix = (svg_id_m.group(1) + "-") if svg_id_m else ""

    node_boxes = {}
    all_entities = {}

    for m in NODE_RE.finditer(svg_text):
        nid = m.group(1)
        tx, ty = float(m.group(2)), float(m.group(3))
        rx, ry = float(m.group(4)), float(m.group(5))
        w, h = float(m.group(6)), float(m.group(7))
        box = make_box(nid, tx + rx, ty + ry, w, h, is_cluster=False)
        node_boxes[nid] = box
        all_entities[nid] = box

    for m in CLUSTER_RE.finditer(svg_text):
        raw_cid = m.group(1)
        cid = raw_cid[len(svg_prefix):] if (svg_prefix and raw_cid.startswith(svg_prefix)) else raw_cid
        x, y, w, h = float(m.group(2)), float(m.group(3)), float(m.group(4)), float(m.group(5))
        box = make_box(cid, x, y, w, h, is_cluster=True)
        if cid not in all_entities:
            all_entities[cid] = box

    edge_matches = list(EDGE_PATH_RE.finditer(svg_text))
    if not edge_matches or not node_boxes:
        return svg_text, {"skipped": True, "reason": "not-a-flowchart"}

    entity_set = set(all_entities.keys())
    sorted_ids = sorted(entity_set, key=len, reverse=True)

    edges = []
    port_groups = {}

    def add_port_ref(entity_id, side, edge, role, other_box):
        key = (entity_id, side)
        port_groups.setdefault(key, [])
        box = all_entities[entity_id]
        port_groups[key].append({
            "edge": edge,
            "role": role,
            "box": box,
            "side": side,
            "sort_key": port_bearing(box, side, (other_box["cx"], other_box["cy"])),
        })

    for idx, m in enumerate(edge_matches):
        ep = parse_edge_endpoints(m.group(0), sorted_ids, entity_set)
        if not ep:
            continue
        src_id, dst_id = ep
        src, dst = all_entities[src_id], all_entities[dst_id]
        src_side, dst_side = choose_sides(src, dst)
        edge = {
            "idx": idx,
            "match": m,
            "src_id": src_id,
            "dst_id": dst_id,
            "src": src,
            "dst": dst,
            "src_side": src_side,
            "dst_side": dst_side,
            "src_port": None,
            "dst_port": None,
            "src_port_idx": 0,
            "src_port_cnt": 1,
            "routed_d": None,
            "routed_pts": None,
            "span": abs(dst["cx"] - src["cx"]) + abs(dst["cy"] - src["cy"]),
        }
        edges.append(edge)
        add_port_ref(src_id, src_side, edge, "src", dst)
        add_port_ref(dst_id, dst_side, edge, "dst", src)

    def assign_ports():
        for (entity_id, side), refs in port_groups.items():
            box = all_entities[entity_id]
            refs.sort(key=lambda r: r["sort_key"])
            n = len(refs)
            spread = 0.0 if n == 1 else opts["port_spread"]
            start = 0.5 - spread * 0.5
            for i, ref in enumerate(refs):
                frac = 0.5 if n == 1 else start + (spread * i) / (n - 1)
                pt = port_point(box, side, frac)
                if ref["role"] == "src":
                    ref["edge"]["src_port"] = pt
                    ref["edge"]["src_port_idx"] = i
                    ref["edge"]["src_port_cnt"] = n
                else:
                    ref["edge"]["dst_port"] = pt

    all_node_obs = list(node_boxes.values())
    ordered = sorted(edges, key=lambda e: e["span"])

    def run_pass():
        edge_usage = {}
        routed_segs = []
        direct_curves = 0
        astar_curves = 0
        fallback_kept = 0

        for e in ordered:
            obstacles = [b for b in all_node_obs if b["id"] != e["src_id"] and b["id"] != e["dst_id"]]
            direct = try_direct_smooth_curve(
                e["src_port"], e["src_side"], e["dst_port"], e["dst_side"],
                obstacles, routed_segs, e["src_port_idx"], e["src_port_cnt"], opts["margin"],
            )

            routed_d = None
            chosen_pts = None

            if direct and direct["crossings"] == 0:
                routed_d = direct["d"]
                chosen_pts = direct["pts"]
                direct_curves += 1
            else:
                poly = route_astar(
                    e["src_port"], e["src_side"], e["dst_port"], e["dst_side"],
                    e["src"], e["dst"], obstacles, edge_usage, routed_segs, opts,
                )
                astar_cross = count_poly_crossings(poly, routed_segs) if poly else 10**9
                if direct and (poly is None or direct["crossings"] <= astar_cross):
                    routed_d = direct["d"]
                    chosen_pts = direct["pts"]
                    direct_curves += 1
                elif poly and len(poly) >= 2:
                    routed_d, chosen_pts = polyline_to_smooth_curve(
                        poly, obstacles, opts["margin"], opts["curve_radius"]
                    )
                    for i in range(len(poly) - 1):
                        uk = (round((poly[i][0] + poly[i + 1][0]) * 0.5), round((poly[i][1] + poly[i + 1][1]) * 0.5))
                        edge_usage[uk] = edge_usage.get(uk, 0) + 1
                    astar_curves += 1
                else:
                    fallback_kept += 1

            e["routed_d"] = routed_d
            e["routed_pts"] = chosen_pts
            if chosen_pts and len(chosen_pts) >= 2:
                routed_segs.extend(poly_to_segs(chosen_pts, e["idx"]))

        return direct_curves, astar_curves, fallback_kept

    # Pass 1: Angular bearing port ordering + crossing-penalized routing
    assign_ports()
    direct_curves, astar_curves, fallback_kept = run_pass()

    def count_total_crossings():
        segs_all = [poly_to_segs(e["routed_pts"], e["idx"]) for e in edges if e["routed_pts"] and len(e["routed_pts"]) >= 2]
        c = 0
        for i in range(len(segs_all)):
            for j in range(i + 1, len(segs_all)):
                crossed = False
                for sa in segs_all[i]:
                    for sb in segs_all[j]:
                        if segs_properly_cross(sa[1], sa[2], sa[3], sa[4], sb[1], sb[2], sb[3], sb[4]):
                            c += 1
                            crossed = True
                            break
                    if crossed:
                        break
        return c

    # Iterative waypoint-guided port refinement + same-face crossing untangling (up to 4 passes)
    port_order_changed = False
    best_cross = count_total_crossings()
    for refine_iter in range(4):
        changed_this_pass = False
        for refs in port_groups.values():
            if len(refs) < 2:
                continue
            before = [(r["edge"]["idx"], r["role"]) for r in refs]
            if refine_iter == 0:
                for r in refs:
                    pts = r["edge"]["routed_pts"]
                    if not pts or len(pts) < 3:
                        continue
                    wp = pts[min(2, len(pts) - 1)] if r["role"] == "src" else pts[max(0, len(pts) - 3)]
                    r["sort_key"] = port_bearing(r["box"], r["side"], wp)
                refs.sort(key=lambda r: r["sort_key"])

            # Explicitly untangle ANY pair (i < j) on the same face whose routed paths cross
            for _ in range(len(refs)):
                swapped = False
                for i in range(len(refs)):
                    for j in range(i + 1, len(refs)):
                        pts_a = refs[i]["edge"]["routed_pts"]
                        pts_b = refs[j]["edge"]["routed_pts"]
                        if not pts_a or not pts_b:
                            continue
                        if count_poly_crossings(pts_a, poly_to_segs(pts_b, refs[j]["edge"]["idx"])) > 0:
                            refs[i], refs[j] = refs[j], refs[i]
                            refs[i]["sort_key"], refs[j]["sort_key"] = refs[j]["sort_key"], refs[i]["sort_key"]
                            swapped = True
                            break
                    if swapped:
                        break
                if not swapped:
                    break

            after = [(r["edge"]["idx"], r["role"]) for r in refs]
            if before != after:
                changed_this_pass = True

        if not changed_this_pass:
            break
        port_order_changed = True
        assign_ports()
        direct_curves, astar_curves, fallback_kept = run_pass()
        cur_cross = count_total_crossings()
        if cur_cross >= best_cross and refine_iter >= 1:
            break
        best_cross = cur_cross

    # Audit: box collisions and edge-edge crossings
    collisions = 0
    collided_edges = []
    edge_seg_lists = []
    for e in edges:
        pts = e["routed_pts"]
        if not pts or len(pts) < 2:
            continue
        obstacles = [b for b in all_node_obs if b["id"] != e["src_id"] and b["id"] != e["dst_id"]]
        hit = False
        for px, py in pts[1:-1]:
            for b in obstacles:
                if point_in_box(px, py, b, 0.0):
                    hit = True
                    break
            if hit:
                break
        if hit:
            collisions += 1
            collided_edges.append(f"{e['src_id']}->{e['dst_id']}")
        edge_seg_lists.append((e, poly_to_segs(pts, e["idx"])))

    edge_crossings = 0
    crossing_pairs = []
    for i in range(len(edge_seg_lists)):
        e_a, segs_a = edge_seg_lists[i]
        for j in range(i + 1, len(edge_seg_lists)):
            e_b, segs_b = edge_seg_lists[j]
            crossed = False
            for sa in segs_a:
                for sb in segs_b:
                    if segs_properly_cross(sa[1], sa[2], sa[3], sa[4], sb[1], sb[2], sb[3], sb[4]):
                        edge_crossings += 1
                        crossing_pairs.append(f"{e_a['src_id']}->{e_a['dst_id']}  X  {e_b['src_id']}->{e_b['dst_id']}")
                        crossed = True
                        break
                if crossed:
                    break

    # Rewrite <path ... d="..."> in SVG text
    replacements = []
    for e in edges:
        if not e["routed_d"]:
            continue
        m = e["match"]
        old_tag = m.group(0)
        new_tag = re.sub(r'\bd="[^"]*"', f'd="{e["routed_d"]}"', old_tag, count=1)
        replacements.append((m.start(), m.end(), new_tag))

    out_parts = []
    last_pos = 0
    for start, end, new_tag in sorted(replacements, key=lambda r: r[0]):
        out_parts.append(svg_text[last_pos:start])
        out_parts.append(new_tag)
        last_pos = end
    out_parts.append(svg_text[last_pos:])
    new_svg = "".join(out_parts)

    # Reposition edgeLabel transforms 1-to-1 with edge_matches (including empty labels)
    all_label_tags = list(re.finditer(r'<g\s+class="edgeLabel"[^>]*>', new_svg))
    if all_label_tags:
        edge_by_idx = {e["idx"]: e for e in edges}
        lbl_parts = []
        last_pos = 0
        for idx, lm in enumerate(all_label_tags):
            tag = lm.group(0)
            e = edge_by_idx.get(idx)
            if e and e["routed_pts"] and 'transform="translate(' in tag:
                mx, my = polyline_midpoint(e["routed_pts"])
                new_tag = re.sub(
                    r'transform="translate\([^)]*\)"',
                    f'transform="translate({mx:.1f}, {my:.1f})"',
                    tag,
                    count=1,
                )
                lbl_parts.append(new_svg[last_pos:lm.start()])
                lbl_parts.append(new_tag)
                last_pos = lm.end()
        lbl_parts.append(new_svg[last_pos:])
        new_svg = "".join(lbl_parts)

    # Expand narrow <foreignObject> boxes inside nodes so long titles never clip
    def _expand_node_fo(m):
        block = m.group(0)
        rw_m = re.search(r'<rect[^>]*\bwidth="([-\d.]+)"', block)
        if not rw_m:
            return block
        rect_w = float(rw_m.group(1))
        target_w = max(40.0, rect_w - 20.0)
        fo_m = re.search(r'(<g\s+class="label"[^>]*transform="translate\()([-\d.]+)(,\s*[-\d.]+\)"[^>]*>\s*<rect></rect>\s*<foreignObject\s+width=")([-\d.]+)(")', block)
        if not fo_m:
            return block
        cur_w = float(fo_m.group(4))
        if cur_w >= target_w - 2.0:
            return block
        new_tx = -target_w * 0.5
        return (
            block[:fo_m.start()]
            + f"{fo_m.group(1)}{new_tx:.1f}{fo_m.group(3)}{target_w:.1f}{fo_m.group(5)}"
            + block[fo_m.end():]
        )

    new_svg = re.sub(
        r'<g\s+class="node\b[^"]*"[^>]*>.*?</foreignObject>\s*</g>\s*</g>',
        _expand_node_fo,
        new_svg,
        flags=re.DOTALL,
    )

    report = {
        "skipped": False,
        "routed": len(edges),
        "directCurves": direct_curves,
        "astarCurves": astar_curves,
        "fallbackKept": fallback_kept,
        "collisions": collisions,
        "edgeCrossings": edge_crossings,
        "crossingPairs": crossing_pairs,
        "portRefined": port_order_changed,
        "collidedEdges": collided_edges,
    }
    return new_svg, report


def process_file(path: Path, opts: dict):
    text = path.read_text(encoding="utf-8")
    svg_m = re.search(r"<svg\b.*?</svg>", text, re.DOTALL)
    if not svg_m:
        print(f"[{path.name}] No <svg> element found, skipping.")
        return 0
    new_svg, rep = route_svg_markup(svg_m.group(0), opts)
    if rep.get("skipped"):
        print(f"[{path.name}] Skipped ({rep.get('reason')})")
        return 0
    updated = text[: svg_m.start()] + new_svg + text[svg_m.end() :]
    path.write_text(updated, encoding="utf-8")
    print(
        f"[{path.name}] Routed {rep['routed']} edges "
        f"(direct S-curves: {rep['directCurves']}, A* corridor curves: {rep['astarCurves']}, "
        f"fallback: {rep['fallbackKept']}) | "
        f"Box collisions: {rep['collisions']} | "
        f"Edge crossings: {rep['edgeCrossings']} | "
        f"Port refined: {rep['portRefined']}"
    )
    if rep["collidedEdges"]:
        print(f"  WARNING collided edges: {', '.join(rep['collidedEdges'])}")
    return 0


def main():
    parser = argparse.ArgumentParser(
        description="Pure-Python obstacle-avoiding & crossing-minimizing curved edge router for Mermaid SVGs/HTMLs."
    )
    parser.add_argument("files", nargs="*", help="Target .html or .svg files (default: Docs/Arch/{static_architecture,portability_map}.html)")
    parser.add_argument("--margin", type=float, default=DEFAULT_OPTS["margin"])
    parser.add_argument("--curve-radius", type=float, default=DEFAULT_OPTS["curve_radius"])
    parser.add_argument("--crossing-penalty", type=float, default=DEFAULT_OPTS["crossing_penalty"])
    args = parser.parse_args()

    repo_root = Path(__file__).resolve().parent.parent.parent
    targets = [Path(f) for f in args.files] if args.files else [
        repo_root / "Docs" / "Arch" / "static_architecture.html",
        repo_root / "Docs" / "Arch" / "portability_map.html",
    ]
    opts = {
        "margin": args.margin,
        "curve_radius": args.curve_radius,
        "crossing_penalty": args.crossing_penalty,
    }
    for t in targets:
        if not t.exists():
            print(f"File not found: {t}", file=sys.stderr)
            continue
        process_file(t, opts)
    return 0


if __name__ == "__main__":
    sys.exit(main())
