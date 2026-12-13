/**
 * @file edge_router.js
 * @brief Obstacle-Avoiding Curved Edge Router for Mermaid Flowchart SVGs.
 *
 * Algorithms implemented:
 *  1. Exact SVG-space bounding-box extraction for all nodes (obstacles) and clusters.
 *  2. Crossing-minimizing port distribution along rectangle borders (prevents
 *     stacked arrowheads and sideways border entries).
 *  3. Fast-path obstacle-verified cubic Bezier S-curves for clear corridors
 *     with automatic lane staggering to separate parallel curves.
 *  4. Sparse Hanan/Channel visibility-grid A* shortest-path search with bend
 *     and congestion penalties whenever a direct curve would intersect a box.
 *  5. Obstacle-verified C1 quadratic Bezier corner rounding (convex-hull
 *     checked) so every corridor route renders as a smooth, organic curve
 *     guaranteed never to pass behind any node rectangle.
 *  6. Automatic edge-label repositioning and post-route geometric collision audit.
 */
(function (global) {
  "use strict";

  const DEFAULT_OPTS = {
    margin: 14,            /* Minimum clearance around non-endpoint rectangles (px) */
    stubLen: 22,           /* Perpendicular exit/entry stub length at ports (px) */
    curveRadius: 42,       /* Max quadratic Bezier corner radius for A* routes (px) */
    bendPenalty: 120,      /* Equivalent px penalty per 90-degree turn in A* */
    congestionPenalty: 40, /* Penalty per prior edge sharing a grid segment */
    overlapPenalty: 950,   /* Strong penalty for collinear overlap on same track */
    crossingPenalty: 280,  /* Strong penalty per crossing with an existing routed edge */
    proximityPenalty: 14,  /* Mild penalty for hugging an obstacle margin */
    outerPad: 48,          /* Extra routing corridor outside diagram bounds (px) */
    portSpread: 0.78,      /* Fraction of rectangle edge used for port distribution */
    auditSamples: 56       /* Points sampled per curve for collision verification */
  };

  /* -------------------------------------------------------------------------
   * Geometry Helpers
   * ------------------------------------------------------------------------- */
  function toLocalRect(svg, invCtm, el) {
    const r = el.getBoundingClientRect();
    if (r.width <= 0 || r.height <= 0) return null;
    const p1 = svg.createSVGPoint();
    const p2 = svg.createSVGPoint();
    p1.x = r.left;
    p1.y = r.top;
    p2.x = r.right;
    p2.y = r.bottom;
    const lp1 = p1.matrixTransform(invCtm);
    const lp2 = p2.matrixTransform(invCtm);
    const x = Math.min(lp1.x, lp2.x);
    const y = Math.min(lp1.y, lp2.y);
    const w = Math.abs(lp2.x - lp1.x);
    const h = Math.abs(lp2.y - lp1.y);
    return { x, y, w, h, left: x, top: y, right: x + w, bottom: y + h, cx: x + w * 0.5, cy: y + h * 0.5 };
  }

  function pointInBox(px, py, b, pad) {
    return (
      px > b.left - pad &&
      px < b.right + pad &&
      py > b.top - pad &&
      py < b.bottom + pad
    );
  }

  function orthoSegHitsBox(x1, y1, x2, y2, b, pad) {
    const minX = Math.min(x1, x2);
    const maxX = Math.max(x1, x2);
    const minY = Math.min(y1, y2);
    const maxY = Math.max(y1, y2);
    return (
      maxX > b.left - pad &&
      minX < b.right + pad &&
      maxY > b.top - pad &&
      minY < b.bottom + pad
    );
  }

  function cubicPt(p0, p1, p2, p3, t) {
    const u = 1 - t;
    const u2 = u * u;
    const t2 = t * t;
    const a = u2 * u;
    const b = 3 * u2 * t;
    const c = 3 * u * t2;
    const d = t2 * t;
    return {
      x: a * p0.x + b * p1.x + c * p2.x + d * p3.x,
      y: a * p0.y + b * p1.y + c * p2.y + d * p3.y
    };
  }

  function quadPt(p0, p1, p2, t) {
    const u = 1 - t;
    return {
      x: u * u * p0.x + 2 * u * t * p1.x + t * t * p2.x,
      y: u * u * p0.y + 2 * u * t * p1.y + t * t * p2.y
    };
  }

  function cubicClear(p0, p1, p2, p3, obstacles, pad, samples) {
    for (let i = 1; i < samples; i++) {
      const t = i / samples;
      const pt = cubicPt(p0, p1, p2, p3, t);
      for (let j = 0; j < obstacles.length; j++) {
        if (pointInBox(pt.x, pt.y, obstacles[j], pad)) return false;
      }
    }
    return true;
  }

  function quadClear(p0, p1, p2, obstacles, pad, samples) {
    for (let i = 1; i < samples; i++) {
      const t = i / samples;
      const pt = quadPt(p0, p1, p2, t);
      for (let j = 0; j < obstacles.length; j++) {
        if (pointInBox(pt.x, pt.y, obstacles[j], pad)) return false;
      }
    }
    return true;
  }

  function dedupeSorted(arr, eps, pinnedSet) {
    arr.sort((a, b) => a - b);
    const out = [];
    for (let i = 0; i < arr.length; i++) {
      const v = arr[i];
      if (out.length === 0) {
        out.push(v);
      } else if (v - out[out.length - 1] >= eps) {
        out.push(v);
      } else if (pinnedSet && pinnedSet.has(v)) {
        out[out.length - 1] = v;
      }
    }
    return out;
  }

  function nearestIdx(sortedArr, val) {
    let lo = 0, hi = sortedArr.length - 1;
    while (lo < hi) {
      const mid = (lo + hi) >> 1;
      if (sortedArr[mid] < val) lo = mid + 1;
      else hi = mid;
    }
    if (lo > 0 && Math.abs(sortedArr[lo - 1] - val) < Math.abs(sortedArr[lo] - val)) {
      return lo - 1;
    }
    return lo;
  }

  /* -------------------------------------------------------------------------
   * Min-Heap for A* Priority Queue
   * ------------------------------------------------------------------------- */
  class MinHeap {
    constructor() { this.a = []; }
    get size() { return this.a.length; }
    push(item) {
      const a = this.a;
      a.push(item);
      let i = a.length - 1;
      while (i > 0) {
        const p = (i - 1) >> 1;
        if (a[p].f <= a[i].f) break;
        const tmp = a[p]; a[p] = a[i]; a[i] = tmp;
        i = p;
      }
    }
    pop() {
      const a = this.a;
      const top = a[0];
      const last = a.pop();
      if (a.length > 0) {
        a[0] = last;
        let i = 0;
        const n = a.length;
        while (true) {
          let l = (i << 1) + 1;
          let r = l + 1;
          let s = i;
          if (l < n && a[l].f < a[s].f) s = l;
          if (r < n && a[r].f < a[s].f) s = r;
          if (s === i) break;
          const tmp = a[i]; a[i] = a[s]; a[s] = tmp;
          i = s;
        }
      }
      return top;
    }
  }

  /* -------------------------------------------------------------------------
   * Entity ID Parsing (handles IDs containing underscores)
   * ------------------------------------------------------------------------- */
  function parseEdgeEndpoints(pathEl, entityIds) {
    const raw = pathEl.getAttribute("data-id") || pathEl.id || "";
    const lIdx = raw.indexOf("L_");
    if (lIdx < 0) return null;
    const body = raw.slice(lIdx + 2).replace(/_\d+$/, "");
    /* Try longest matching prefix first to avoid partial matches */
    const sorted = Array.from(entityIds).sort((a, b) => b.length - a.length);
    for (let i = 0; i < sorted.length; i++) {
      const k1 = sorted[i];
      if (body.startsWith(k1 + "_")) {
        const rest = body.slice(k1.length + 1);
        if (entityIds.has(rest)) {
          return { srcId: k1, dstId: rest };
        }
      }
    }
    return null;
  }

  /* -------------------------------------------------------------------------
   * Port Side Selection & Crossing-Minimizing Distribution
   * ------------------------------------------------------------------------- */
  function chooseSides(src, dst) {
    const dy = dst.cy - src.cy;
    const dx = dst.cx - src.cx;
    /* Downward flow (standard TB flowchart) */
    if (dst.top >= src.bottom - 6) {
      return { srcSide: "bottom", dstSide: "top" };
    }
    /* Upward back-edge */
    if (src.top >= dst.bottom - 6) {
      return { srcSide: "top", dstSide: "bottom" };
    }
    /* Same horizontal rank */
    if (dx >= 0) {
      return { srcSide: "right", dstSide: "left" };
    }
    return { srcSide: "left", dstSide: "right" };
  }

  function portPoint(box, side, frac) {
    if (side === "top")    return { x: box.left + box.w * frac, y: box.top };
    if (side === "bottom") return { x: box.left + box.w * frac, y: box.bottom };
    if (side === "left")   return { x: box.left, y: box.top + box.h * frac };
    return                        { x: box.right, y: box.top + box.h * frac };
  }

  function stubPoint(pt, side, len) {
    if (side === "top")    return { x: pt.x, y: pt.y - len };
    if (side === "bottom") return { x: pt.x, y: pt.y + len };
    if (side === "left")   return { x: pt.x - len, y: pt.y };
    return                        { x: pt.x + len, y: pt.y };
  }

  /* -------------------------------------------------------------------------
   * Polyline Simplification & Smooth Rounded-Corner Bezier Builder
   * ------------------------------------------------------------------------- */
  function simplifyPolyline(pts) {
    if (pts.length <= 2) return pts.slice();
    const clean = [pts[0]];
    for (let i = 1; i < pts.length; i++) {
      const prev = clean[clean.length - 1];
      if (Math.hypot(pts[i].x - prev.x, pts[i].y - prev.y) > 0.75) {
        clean.push(pts[i]);
      }
    }
    if (clean.length <= 2) return clean;
    const out = [clean[0]];
    for (let i = 1; i < clean.length - 1; i++) {
      const a = out[out.length - 1];
      const b = clean[i];
      const c = clean[i + 1];
      const cross = Math.abs((b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x));
      if (cross > 0.5) out.push(b);
    }
    out.push(clean[clean.length - 1]);
    return out;
  }

  function polylineToSmoothCurve(pts, obstacles, margin, maxRadius) {
    if (pts.length < 2) return "";
    if (pts.length === 2) {
      return `M ${pts[0].x.toFixed(1)} ${pts[0].y.toFixed(1)} L ${pts[1].x.toFixed(1)} ${pts[1].y.toFixed(1)}`;
    }
    const cmds = [`M ${pts[0].x.toFixed(1)} ${pts[0].y.toFixed(1)}`];
    for (let i = 1; i < pts.length - 1; i++) {
      const prev = pts[i - 1];
      const curr = pts[i];
      const next = pts[i + 1];
      const dx1 = curr.x - prev.x, dy1 = curr.y - prev.y;
      const dx2 = next.x - curr.x, dy2 = next.y - curr.y;
      const len1 = Math.hypot(dx1, dy1);
      const len2 = Math.hypot(dx2, dy2);
      if (len1 < 2 || len2 < 2) {
        cmds.push(`L ${curr.x.toFixed(1)} ${curr.y.toFixed(1)}`);
        continue;
      }
      let r = Math.min(maxRadius, len1 * 0.46, len2 * 0.46);
      if (i === pts.length - 2) r = Math.min(r, Math.max(4, len2 - 9));
      if (i === 1) r = Math.min(r, Math.max(4, len1 - 6));
      let aPt = null, cPt = null;
      /* Shrink radius only if the quadratic arc would clip an obstacle */
      while (r >= 4) {
        aPt = { x: curr.x - (dx1 / len1) * r, y: curr.y - (dy1 / len1) * r };
        cPt = { x: curr.x + (dx2 / len2) * r, y: curr.y + (dy2 / len2) * r };
        if (quadClear(aPt, curr, cPt, obstacles, margin * 0.72, 14)) break;
        r *= 0.62;
      }
      if (r < 4 || !aPt || !cPt) {
        cmds.push(`L ${curr.x.toFixed(1)} ${curr.y.toFixed(1)}`);
      } else {
        cmds.push(`L ${aPt.x.toFixed(1)} ${aPt.y.toFixed(1)}`);
        cmds.push(`Q ${curr.x.toFixed(1)} ${curr.y.toFixed(1)} ${cPt.x.toFixed(1)} ${cPt.y.toFixed(1)}`);
      }
    }
    const last = pts[pts.length - 1];
    cmds.push(`L ${last.x.toFixed(1)} ${last.y.toFixed(1)}`);
    return cmds.join(" ");
  }

  /* -------------------------------------------------------------------------
   * 2D Segment Intersection & Crossing Detection
   * ------------------------------------------------------------------------- */
  function orient2d(ax, ay, bx, by, cx, cy) {
    return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
  }

  function segsProperlyCross(x1, y1, x2, y2, x3, y3, x4, y4) {
    /* Fast AABB reject */
    if (Math.max(x1, x2) < Math.min(x3, x4) - 0.5 ||
        Math.max(x3, x4) < Math.min(x1, x2) - 0.5 ||
        Math.max(y1, y2) < Math.min(y3, y4) - 0.5 ||
        Math.max(y3, y4) < Math.min(y1, y2) - 0.5) {
      return false;
    }
    /* Ignore shared endpoints */
    const eps2 = 2.25;
    if ((x1 - x3) * (x1 - x3) + (y1 - y3) * (y1 - y3) < eps2 ||
        (x1 - x4) * (x1 - x4) + (y1 - y4) * (y1 - y4) < eps2 ||
        (x2 - x3) * (x2 - x3) + (y2 - y3) * (y2 - y3) < eps2 ||
        (x2 - x4) * (x2 - x4) + (y2 - y4) * (y2 - y4) < eps2) {
      return false;
    }
    const o1 = orient2d(x1, y1, x2, y2, x3, y3);
    const o2 = orient2d(x1, y1, x2, y2, x4, y4);
    if ((o1 > 0 && o2 > 0) || (o1 < 0 && o2 < 0) || (o1 === 0 && o2 === 0)) return false;
    const o3 = orient2d(x3, y3, x4, y4, x1, y1);
    const o4 = orient2d(x3, y3, x4, y4, x2, y2);
    if ((o3 > 0 && o4 > 0) || (o3 < 0 && o4 < 0)) return false;
    return (o1 * o2 < 0) && (o3 * o4 < 0);
  }

  function countSegCrossings(x1, y1, x2, y2, routedSegs) {
    const minX = Math.min(x1, x2), maxX = Math.max(x1, x2);
    const minY = Math.min(y1, y2), maxY = Math.max(y1, y2);
    let cnt = 0;
    for (let i = 0; i < routedSegs.length; i++) {
      const s = routedSegs[i];
      if (maxX < s.minX - 0.5 || minX > s.maxX + 0.5 || maxY < s.minY - 0.5 || minY > s.maxY + 0.5) {
        continue;
      }
      if (segsProperlyCross(x1, y1, x2, y2, s.x1, s.y1, s.x2, s.y2)) cnt++;
    }
    return cnt;
  }

  function polyToSegs(pts, edgeId) {
    const segs = [];
    for (let i = 0; i < pts.length - 1; i++) {
      const a = pts[i], b = pts[i + 1];
      if (Math.hypot(b.x - a.x, b.y - a.y) < 1.0) continue;
      segs.push({
        edgeId,
        x1: a.x, y1: a.y, x2: b.x, y2: b.y,
        minX: Math.min(a.x, b.x), maxX: Math.max(a.x, b.x),
        minY: Math.min(a.y, b.y), maxY: Math.max(a.y, b.y)
      });
    }
    return segs;
  }

  function sampleCubicPts(p0, p1, p2, p3, steps) {
    const pts = [];
    for (let i = 0; i <= steps; i++) pts.push(cubicPt(p0, p1, p2, p3, i / steps));
    return pts;
  }

  function countPolyCrossings(pts, routedSegs) {
    let total = 0;
    for (let i = 0; i < pts.length - 1; i++) {
      total += countSegCrossings(pts[i].x, pts[i].y, pts[i + 1].x, pts[i + 1].y, routedSegs);
    }
    return total;
  }

  /* -------------------------------------------------------------------------
   * Angular Bearing Port Ordering (prevents fan-out / fan-in crossings)
   * ------------------------------------------------------------------------- */
  function portBearing(box, side, targetPt) {
    if (side === "bottom") {
      return Math.atan2(targetPt.x - box.cx, Math.max(8, targetPt.y - box.bottom));
    }
    if (side === "top") {
      return Math.atan2(targetPt.x - box.cx, Math.max(8, box.top - targetPt.y));
    }
    if (side === "right") {
      return Math.atan2(targetPt.y - box.cy, Math.max(8, targetPt.x - box.right));
    }
    /* left */
    return Math.atan2(targetPt.y - box.cy, Math.max(8, box.left - targetPt.x));
  }

  /* -------------------------------------------------------------------------
   * Sparse Visibility-Channel A* Orthogonal Router (Crossing-Penalized)
   * ------------------------------------------------------------------------- */
  function buildRoutingGrid(obstacles, extraPts, margin, outerPad) {
    let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
    const xs = [];
    const ys = [];
    const pinnedX = new Set();
    const pinnedY = new Set();

    obstacles.forEach((b) => {
      minX = Math.min(minX, b.left);
      maxX = Math.max(maxX, b.right);
      minY = Math.min(minY, b.top);
      maxY = Math.max(maxY, b.bottom);
      xs.push(b.left - margin, b.right + margin);
      ys.push(b.top - margin, b.bottom + margin);
    });

    extraPts.forEach((p) => {
      xs.push(p.x);
      ys.push(p.y);
      pinnedX.add(p.x);
      pinnedY.add(p.y);
      minX = Math.min(minX, p.x);
      maxX = Math.max(maxX, p.x);
      minY = Math.min(minY, p.y);
      maxY = Math.max(maxY, p.y);
    });

    /* Add outer escape corridors */
    xs.push(minX - outerPad, minX - outerPad * 0.5, maxX + outerPad * 0.5, maxX + outerPad);
    ys.push(minY - outerPad, minY - outerPad * 0.5, maxY + outerPad * 0.5, maxY + outerPad);

    /* Add parallel corridor tracks in wide free gaps (enables river routing while keeping grid compact) */
    const baseX = dedupeSorted(xs.slice(), 10, pinnedX);
    const baseY = dedupeSorted(ys.slice(), 10, pinnedY);
    for (let i = 0; i < baseX.length - 1; i++) {
      const gap = baseX[i + 1] - baseX[i];
      if (gap > 90) {
        xs.push(baseX[i] + gap * 0.33, baseX[i] + gap * 0.67);
      } else if (gap > 32) {
        xs.push(baseX[i] + gap * 0.5);
      }
    }
    for (let i = 0; i < baseY.length - 1; i++) {
      const gap = baseY[i + 1] - baseY[i];
      if (gap > 75) {
        ys.push(baseY[i] + gap * 0.30, baseY[i] + gap * 0.55, baseY[i] + gap * 0.78);
      } else if (gap > 26) {
        ys.push(baseY[i] + gap * 0.5);
      }
    }

    return {
      xs: dedupeSorted(xs, 6, pinnedX),
      ys: dedupeSorted(ys, 6, pinnedY)
    };
  }

  function routeAStar(srcPort, srcSide, dstPort, dstSide, obstacles, edgeUsage, routedSegs, opts) {
    const sStub = stubPoint(srcPort, srcSide, opts.stubLen);
    const dStub = stubPoint(dstPort, dstSide, opts.stubLen);

    const extraPts = [sStub, dStub];
    const grid = buildRoutingGrid(obstacles, extraPts, opts.margin, opts.outerPad);
    const xs = grid.xs;
    const ys = grid.ys;
    const nx = xs.length;
    const ny = ys.length;

    const sx = nearestIdx(xs, sStub.x);
    const sy = nearestIdx(ys, sStub.y);
    const tx = nearestIdx(xs, dStub.x);
    const ty = nearestIdx(ys, dStub.y);

    /* Direction indices: 0=R, 1=L, 2=D, 3=U */
    const initDir = srcSide === "right" ? 0 : srcSide === "left" ? 1 : srcSide === "bottom" ? 2 : 3;
    const goalDir = dstSide === "left" ? 0 : dstSide === "right" ? 1 : dstSide === "top" ? 2 : 3;

    const totalStates = nx * ny * 4;
    const gScore = new Float64Array(totalStates);
    gScore.fill(Infinity);
    const parent = new Int32Array(totalStates);
    parent.fill(-1);
    const closed = new Uint8Array(totalStates);

    const stateKey = (ix, iy, d) => ((iy * nx + ix) << 2) | d;
    const h = (ix, iy) => Math.abs(xs[ix] - xs[tx]) + Math.abs(ys[iy] - ys[ty]);

    const heap = new MinHeap();
    const startState = stateKey(sx, sy, initDir);
    gScore[startState] = 0;
    heap.push({ state: startState, f: h(sx, sy) });

    const DIRS = [
      { dx: 1, dy: 0, d: 0 },
      { dx: -1, dy: 0, d: 1 },
      { dx: 0, dy: 1, d: 2 },
      { dx: 0, dy: -1, d: 3 }
    ];

    const segClearCache = new Map();
    const segCrossCache = new Map();

    function isSegClear(x1, y1, x2, y2, segId) {
      let v = segClearCache.get(segId);
      if (v !== undefined) return v;
      v = true;
      for (let i = 0; i < obstacles.length; i++) {
        if (orthoSegHitsBox(x1, y1, x2, y2, obstacles[i], opts.margin - 1.5)) {
          v = false;
          break;
        }
      }
      segClearCache.set(segId, v);
      return v;
    }

    function segCrossCount(x1, y1, x2, y2, segId) {
      let c = segCrossCache.get(segId);
      if (c !== undefined) return c;
      c = countSegCrossings(x1, y1, x2, y2, routedSegs);
      segCrossCache.set(segId, c);
      return c;
    }

    let bestGoalState = -1;
    let bestGoalCost = Infinity;
    let expansions = 0;
    const maxExpansions = 14000;

    while (heap.size > 0 && expansions < maxExpansions) {
      const cur = heap.pop();
      const st = cur.state;
      if (closed[st]) continue;
      closed[st] = 1;
      expansions++;

      const curDir = st & 3;
      const cell = st >> 2;
      const ix = cell % nx;
      const iy = (cell / nx) | 0;

      if (ix === tx && iy === ty) {
        const endPenalty = (curDir === goalDir) ? 0 : opts.bendPenalty * 0.5;
        const totalCost = gScore[st] + endPenalty;
        if (totalCost < bestGoalCost) {
          bestGoalCost = totalCost;
          bestGoalState = st;
        }
        if (endPenalty === 0) break;
        continue;
      }

      const cx = xs[ix];
      const cy = ys[iy];
      const curG = gScore[st];

      for (let k = 0; k < 4; k++) {
        const dir = DIRS[k];
        if ((curDir ^ dir.d) === 1) continue;
        const nix = ix + dir.dx;
        const niy = iy + dir.dy;
        if (nix < 0 || nix >= nx || niy < 0 || niy >= ny) continue;

        const nst = stateKey(nix, niy, dir.d);
        if (closed[nst]) continue;

        const ncx = xs[nix];
        const ncy = ys[niy];
        const segId = (dir.d < 2)
          ? `H:${iy}:${Math.min(ix, nix)}`
          : `V:${ix}:${Math.min(iy, niy)}`;

        if (!isSegClear(cx, cy, ncx, ncy, segId)) continue;

        const dist = Math.abs(ncx - cx) + Math.abs(ncy - cy);
        const bend = (dir.d !== curDir) ? opts.bendPenalty : 0;
        const usageKey = `${Math.round((cx + ncx) * 0.5)}:${Math.round((cy + ncy) * 0.5)}`;
        const cong = (edgeUsage.get(usageKey) || 0) * opts.congestionPenalty;
        const cross = segCrossCount(cx, cy, ncx, ncy, segId) * opts.crossingPenalty;

        const ng = curG + dist + bend + cong + cross;
        if (ng < gScore[nst]) {
          gScore[nst] = ng;
          parent[nst] = st;
          heap.push({ state: nst, f: ng + h(nix, niy) });
        }
      }
    }

    if (bestGoalState < 0) return null;

    const rawPts = [];
    let cur = bestGoalState;
    while (cur >= 0) {
      const cell = cur >> 2;
      const ix = cell % nx;
      const iy = (cell / nx) | 0;
      rawPts.push({ x: xs[ix], y: ys[iy] });
      cur = parent[cur];
    }
    rawPts.reverse();

    const fullPts = [srcPort, sStub, ...rawPts, dStub, dstPort];
    return simplifyPolyline(fullPts);
  }

  /* -------------------------------------------------------------------------
   * Direct Smooth Cubic Bezier Attempt (Obstacle & Crossing Verified)
   * ------------------------------------------------------------------------- */
  function tryDirectSmoothCurve(srcPort, srcSide, dstPort, dstSide, obstacles, routedSegs, laneIdx, laneCount, margin) {
    const laneShift = laneCount > 1 ? ((laneIdx / (laneCount - 1)) - 0.5) * 0.22 : 0;
    const candidates = [];

    if (srcSide === "bottom" && dstSide === "top" && dstPort.y > srcPort.y + 14) {
      const dy = dstPort.y - srcPort.y;
      const baseT = Math.max(0.28, Math.min(0.72, 0.5 + laneShift));
      const tList = [baseT, 0.34, 0.66, 0.24, 0.76];
      tList.forEach((tMid) => {
        const c1 = { x: srcPort.x, y: srcPort.y + dy * tMid };
        const c2 = { x: dstPort.x, y: dstPort.y - dy * (1 - tMid) };
        if (cubicClear(srcPort, c1, c2, dstPort, obstacles, margin, 40)) {
          const pts = sampleCubicPts(srcPort, c1, c2, dstPort, 18);
          const crossings = countPolyCrossings(pts, routedSegs);
          candidates.push({
            crossings,
            score: crossings * 1000 + Math.abs(tMid - baseT) * 25,
            d: `M ${srcPort.x.toFixed(1)} ${srcPort.y.toFixed(1)} C ${c1.x.toFixed(1)} ${c1.y.toFixed(1)}, ${c2.x.toFixed(1)} ${c2.y.toFixed(1)}, ${dstPort.x.toFixed(1)} ${dstPort.y.toFixed(1)}`,
            mid: cubicPt(srcPort, c1, c2, dstPort, 0.5),
            pts
          });
        }
      });
      const handle = Math.min(dy * 0.55, Math.max(36, Math.abs(dstPort.x - srcPort.x) * 0.35));
      const a1 = { x: srcPort.x, y: srcPort.y + handle };
      const a2 = { x: dstPort.x, y: dstPort.y - handle };
      if (cubicClear(srcPort, a1, a2, dstPort, obstacles, margin, 40)) {
        const pts = sampleCubicPts(srcPort, a1, a2, dstPort, 18);
        const crossings = countPolyCrossings(pts, routedSegs);
        candidates.push({
          crossings,
          score: crossings * 1000 + 8,
          d: `M ${srcPort.x.toFixed(1)} ${srcPort.y.toFixed(1)} C ${a1.x.toFixed(1)} ${a1.y.toFixed(1)}, ${a2.x.toFixed(1)} ${a2.y.toFixed(1)}, ${dstPort.x.toFixed(1)} ${dstPort.y.toFixed(1)}`,
          mid: cubicPt(srcPort, a1, a2, dstPort, 0.5),
          pts
        });
      }
    }

    if ((srcSide === "right" && dstSide === "left" && dstPort.x > srcPort.x + 14) ||
        (srcSide === "left" && dstSide === "right" && srcPort.x > dstPort.x + 14)) {
      const dx = dstPort.x - srcPort.x;
      const c1 = { x: srcPort.x + dx * 0.5, y: srcPort.y };
      const c2 = { x: dstPort.x - dx * 0.5, y: dstPort.y };
      if (cubicClear(srcPort, c1, c2, dstPort, obstacles, margin, 36)) {
        const pts = sampleCubicPts(srcPort, c1, c2, dstPort, 18);
        const crossings = countPolyCrossings(pts, routedSegs);
        candidates.push({
          crossings,
          score: crossings * 1000,
          d: `M ${srcPort.x.toFixed(1)} ${srcPort.y.toFixed(1)} C ${c1.x.toFixed(1)} ${c1.y.toFixed(1)}, ${c2.x.toFixed(1)} ${c2.y.toFixed(1)}, ${dstPort.x.toFixed(1)} ${dstPort.y.toFixed(1)}`,
          mid: cubicPt(srcPort, c1, c2, dstPort, 0.5),
          pts
        });
      }
    }

    if (candidates.length === 0) return null;
    candidates.sort((a, b) => a.score - b.score);
    return candidates[0];
  }

  /* -------------------------------------------------------------------------
   * Main Entry Point: routeFlowchartSvg(svgEl, userOpts)
   * ------------------------------------------------------------------------- */
  function routeFlowchartSvg(svg, userOpts) {
    const opts = Object.assign({}, DEFAULT_OPTS, userOpts || {});
    const edgePaths = Array.from(svg.querySelectorAll("path.flowchart-link"));
    if (edgePaths.length === 0) {
      return { skipped: true, reason: "not-a-flowchart", routed: 0, directCurves: 0, astarCurves: 0, collisions: 0 };
    }

    const edgePathsGroup = edgePaths[0].parentNode;
    const ctm = edgePathsGroup.getScreenCTM();
    if (!ctm) {
      return { skipped: true, reason: "no-ctm", routed: 0, directCurves: 0, astarCurves: 0, collisions: 0 };
    }
    const invCtm = ctm.inverse();

    /* 1. Extract all solid node obstacles and cluster containers */
    const nodeBoxes = new Map();    /* id -> rect (solid obstacle) */
    const clusterBoxes = new Map(); /* id -> rect (container endpoint only) */
    const allEntities = new Map();

    svg.querySelectorAll("g.node").forEach((n) => {
      const m = (n.id || "").match(/flowchart-([A-Za-z0-9_]+)-/);
      if (!m) return;
      const shape = n.querySelector("rect, polygon, circle, ellipse, path") || n;
      const box = toLocalRect(svg, invCtm, shape);
      if (box) {
        box.id = m[1];
        box.isCluster = false;
        nodeBoxes.set(m[1], box);
        allEntities.set(m[1], box);
      }
    });

    const svgPrefix = svg.id ? svg.id + "-" : "";
    svg.querySelectorAll("g.cluster").forEach((c) => {
      const rawCid = c.id || "";
      if (!rawCid) return;
      const cid = svgPrefix && rawCid.startsWith(svgPrefix) ? rawCid.slice(svgPrefix.length) : rawCid;
      const shape = c.querySelector("rect") || c;
      const box = toLocalRect(svg, invCtm, shape);
      if (box) {
        box.id = cid;
        box.isCluster = true;
        clusterBoxes.set(cid, box);
        if (!allEntities.has(cid)) allEntities.set(cid, box);
      }
    });

    const entityIds = new Set(allEntities.keys());
    const edgeLabels = Array.from(svg.querySelectorAll("g.edgeLabel"));

    /* 2. Build edge descriptors and assign port sides */
    const edges = [];
    const portGroups = new Map(); /* `${entityId}:${side}` -> [ { edge, role, box, side, sortKey } ] */

    function addPortRef(entityId, side, edge, role, otherBox) {
      const key = `${entityId}:${side}`;
      if (!portGroups.has(key)) portGroups.set(key, []);
      const box = allEntities.get(entityId);
      const sortKey = portBearing(box, side, { x: otherBox.cx, y: otherBox.cy });
      portGroups.get(key).push({ edge, role, box, side, sortKey });
    }

    edgePaths.forEach((p, idx) => {
      const ep = parseEdgeEndpoints(p, entityIds);
      if (!ep) return;
      const src = allEntities.get(ep.srcId);
      const dst = allEntities.get(ep.dstId);
      if (!src || !dst) return;
      const { srcSide, dstSide } = chooseSides(src, dst);
      const edge = {
        idx,
        path: p,
        lblEl: edgeLabels[idx] || null,
        srcId: ep.srcId,
        dstId: ep.dstId,
        src,
        dst,
        srcSide,
        dstSide,
        srcPort: null,
        dstPort: null,
        routedPts: null,
        span: Math.abs(dst.cx - src.cx) + Math.abs(dst.cy - src.cy)
      };
      edges.push(edge);
      addPortRef(ep.srcId, srcSide, edge, "src", dst);
      addPortRef(ep.dstId, dstSide, edge, "dst", src);
    });

    /* Helper: assign port coordinates from current portGroups order */
    function assignPortsFromGroups() {
      portGroups.forEach((refs, key) => {
        const [entityId, side] = key.split(":");
        const box = allEntities.get(entityId);
        refs.sort((a, b) => a.sortKey - b.sortKey);
        const n = refs.length;
        const spread = n === 1 ? 0 : opts.portSpread;
        const start = 0.5 - spread * 0.5;
        refs.forEach((ref, i) => {
          const frac = n === 1 ? 0.5 : start + (spread * i) / (n - 1);
          const pt = portPoint(box, side, frac);
          if (ref.role === "src") {
            ref.edge.srcPort = pt;
            ref.edge.srcPortIdx = i;
            ref.edge.srcPortCount = n;
          } else {
            ref.edge.dstPort = pt;
            ref.edge.dstPortIdx = i;
            ref.edge.dstPortCount = n;
          }
        });
      });
    }

    /* Helper: execute one complete crossing-aware routing pass */
    function runRoutingPass(orderedEdges, allNodeObs) {
      const edgeUsage = new Map();
      const routedSegs = [];
      let directCurves = 0;
      let astarCurves = 0;
      let fallbackKept = 0;
      let minRouteX = Infinity, maxRouteX = -Infinity;
      let minRouteY = Infinity, maxRouteY = -Infinity;

      orderedEdges.forEach((e) => {
        const obstacles = allNodeObs.filter((b) => b.id !== e.srcId && b.id !== e.dstId);

        let routedD = null;
        let labelPos = null;
        let chosenPts = null;

        /* Attempt 1: Obstacle- & crossing-verified smooth cubic Bezier S-curve */
        const direct = tryDirectSmoothCurve(
          e.srcPort, e.srcSide, e.dstPort, e.dstSide,
          obstacles, routedSegs, e.srcPortIdx || 0, e.srcPortCount || 1, opts.margin
        );

        if (direct && direct.crossings === 0) {
          routedD = direct.d;
          labelPos = direct.mid;
          chosenPts = direct.pts;
          directCurves++;
        } else {
          /* Attempt 2: Crossing-penalized visibility-channel A* + C1 Bezier rounding */
          const poly = routeAStar(
            e.srcPort, e.srcSide, e.dstPort, e.dstSide,
            obstacles, edgeUsage, routedSegs, opts
          );
          const astarCross = poly ? countPolyCrossings(poly, routedSegs) : Infinity;

          if (direct && (!poly || direct.crossings <= astarCross)) {
            routedD = direct.d;
            labelPos = direct.mid;
            chosenPts = direct.pts;
            directCurves++;
          } else if (poly && poly.length >= 2) {
            routedD = polylineToSmoothCurve(poly, obstacles, opts.margin, opts.curveRadius);
            chosenPts = poly;
            let bestLen = -1;
            for (let i = 0; i < poly.length - 1; i++) {
              const segLen = Math.hypot(poly[i + 1].x - poly[i].x, poly[i + 1].y - poly[i].y);
              if (segLen > bestLen) {
                bestLen = segLen;
                labelPos = {
                  x: (poly[i].x + poly[i + 1].x) * 0.5,
                  y: (poly[i].y + poly[i + 1].y) * 0.5
                };
              }
            }
            for (let i = 0; i < poly.length - 1; i++) {
              const key = `${Math.round((poly[i].x + poly[i + 1].x) * 0.5)}:${Math.round((poly[i].y + poly[i + 1].y) * 0.5)}`;
              edgeUsage.set(key, (edgeUsage.get(key) || 0) + 1);
            }
            astarCurves++;
          } else {
            fallbackKept++;
          }
        }

        e.routedD = routedD;
        e.labelPos = labelPos;
        e.routedPts = chosenPts;

        if (chosenPts && chosenPts.length >= 2) {
          chosenPts.forEach((pt) => {
            minRouteX = Math.min(minRouteX, pt.x);
            maxRouteX = Math.max(maxRouteX, pt.x);
            minRouteY = Math.min(minRouteY, pt.y);
            maxRouteY = Math.max(maxRouteY, pt.y);
          });
          const newSegs = polyToSegs(chosenPts, e.idx);
          for (let i = 0; i < newSegs.length; i++) routedSegs.push(newSegs[i]);
        }
      });

      return { directCurves, astarCurves, fallbackKept, minRouteX, maxRouteX, minRouteY, maxRouteY };
    }

    /* 3. Pass 1: Angular bearing port assignment + crossing-aware routing */
    assignPortsFromGroups();
    const ordered = edges.slice().sort((a, b) => a.span - b.span);
    const allNodeObs = Array.from(nodeBoxes.values());
    let stats = runRoutingPass(ordered, allNodeObs);

    /* 4. Pass 2: Waypoint-guided port refinement + same-side crossing swap */
    let portOrderChanged = false;
    portGroups.forEach((refs) => {
      if (refs.length < 2) return;
      const beforeIds = refs.map((r) => `${r.edge.idx}:${r.role}`).join(",");

      /* Update bearing using actual first/last interior waypoint of each routed path */
      refs.forEach((ref) => {
        const pts = ref.edge.routedPts;
        if (!pts || pts.length < 3) return;
        const wp = ref.role === "src"
          ? pts[Math.min(2, pts.length - 1)]
          : pts[Math.max(0, pts.length - 3)];
        ref.sortKey = portBearing(ref.box, ref.side, wp);
      });
      refs.sort((a, b) => a.sortKey - b.sortKey);

      /* Explicitly untangle any adjacent pair on the same face whose paths cross */
      for (let pass = 0; pass < refs.length; pass++) {
        let swapped = false;
        for (let i = 0; i < refs.length - 1; i++) {
          const ptsA = refs[i].edge.routedPts;
          const ptsB = refs[i + 1].edge.routedPts;
          if (!ptsA || !ptsB) continue;
          const segsB = polyToSegs(ptsB, refs[i + 1].edge.idx);
          if (countPolyCrossings(ptsA, segsB) > 0) {
            const tmp = refs[i];
            refs[i] = refs[i + 1];
            refs[i + 1] = tmp;
            const kTmp = refs[i].sortKey;
            refs[i].sortKey = refs[i + 1].sortKey;
            refs[i + 1].sortKey = kTmp;
            swapped = true;
          }
        }
        if (!swapped) break;
      }

      const afterIds = refs.map((r) => `${r.edge.idx}:${r.role}`).join(",");
      if (beforeIds !== afterIds) portOrderChanged = true;
    });

    if (portOrderChanged) {
      assignPortsFromGroups();
      stats = runRoutingPass(ordered, allNodeObs);
    }

    const { directCurves, astarCurves, fallbackKept, minRouteX, maxRouteX, minRouteY, maxRouteY } = stats;

    /* Commit final SVG path data and reposition edge labels */
    edges.forEach((e) => {
      if (!e.routedD) return;
      e.path.setAttribute("d", e.routedD);
      if (e.lblEl && e.lblEl.textContent && e.lblEl.textContent.trim().length > 0 && e.labelPos) {
        try {
          const totalLen = e.path.getTotalLength();
          const pt = e.path.getPointAtLength(totalLen * 0.5);
          e.lblEl.setAttribute("transform", `translate(${pt.x.toFixed(1)}, ${pt.y.toFixed(1)})`);
        } catch (_) {
          e.lblEl.setAttribute("transform", `translate(${e.labelPos.x.toFixed(1)}, ${e.labelPos.y.toFixed(1)})`);
        }
      }
    });

    /* 5. Expand SVG viewBox if any corridor route used outer margins */
    const vbAttr = svg.getAttribute("viewBox");
    if (vbAttr && isFinite(minRouteX)) {
      const parts = vbAttr.trim().split(/\s+/).map(Number);
      if (parts.length === 4) {
        let [vx, vy, vw, vh] = parts;
        const pad = 24;
        const newMinX = Math.min(vx, minRouteX - pad);
        const newMinY = Math.min(vy, minRouteY - pad);
        const newMaxX = Math.max(vx + vw, maxRouteX + pad);
        const newMaxY = Math.max(vy + vh, maxRouteY + pad);
        const newW = newMaxX - newMinX;
        const newH = newMaxY - newMinY;
        if (newW > vw + 1 || newH > vh + 1 || newMinX < vx - 1 || newMinY < vy - 1) {
          svg.setAttribute("viewBox", `${newMinX.toFixed(1)} ${newMinY.toFixed(1)} ${newW.toFixed(1)} ${newH.toFixed(1)}`);
          svg.setAttribute("width", String(Math.ceil(newW)));
          svg.setAttribute("height", String(Math.ceil(newH)));
          if (svg.style && svg.style.maxWidth) {
            svg.style.maxWidth = `${Math.ceil(newW)}px`;
          }
        }
      }
    }

    /* 6. Post-route geometric collision & edge-crossing audit */
    let collisions = 0;
    const collidedEdges = [];
    const sampledEdgePolys = [];

    edges.forEach((e) => {
      const obstacles = allNodeObs.filter((b) => b.id !== e.srcId && b.id !== e.dstId);
      let len = 0;
      try { len = e.path.getTotalLength(); } catch (_) { return; }
      if (len < 6) return;
      let hit = false;
      for (let s = 1; s < opts.auditSamples; s++) {
        const dist = (len * s) / opts.auditSamples;
        if (dist < 4 || dist > len - 4) continue;
        const pt = e.path.getPointAtLength(dist);
        for (let j = 0; j < obstacles.length; j++) {
          if (pointInBox(pt.x, pt.y, obstacles[j], 0)) {
            hit = true;
            break;
          }
        }
        if (hit) break;
      }
      if (hit) {
        collisions++;
        collidedEdges.push(`${e.srcId}->${e.dstId}`);
      }
      const chordPts = [];
      const chordSteps = 18;
      for (let s = 0; s <= chordSteps; s++) {
        chordPts.push(e.path.getPointAtLength((len * s) / chordSteps));
      }
      sampledEdgePolys.push(polyToSegs(chordPts, e.idx));
    });

    let edgeCrossings = 0;
    for (let i = 0; i < sampledEdgePolys.length; i++) {
      for (let j = i + 1; j < sampledEdgePolys.length; j++) {
        const segsA = sampledEdgePolys[i];
        const segsB = sampledEdgePolys[j];
        let crossed = false;
        for (let a = 0; a < segsA.length && !crossed; a++) {
          for (let b = 0; b < segsB.length; b++) {
            if (segsProperlyCross(
              segsA[a].x1, segsA[a].y1, segsA[a].x2, segsA[a].y2,
              segsB[b].x1, segsB[b].y1, segsB[b].x2, segsB[b].y2
            )) {
              edgeCrossings++;
              crossed = true;
              break;
            }
          }
        }
      }
    }

    return {
      skipped: false,
      routed: edges.length,
      directCurves,
      astarCurves,
      fallbackKept,
      collisions,
      edgeCrossings,
      portRefined: portOrderChanged,
      collidedEdges
    };
  }

  global.BldcArchRouter = { routeFlowchartSvg };
})(window);
