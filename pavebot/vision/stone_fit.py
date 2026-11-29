"""
Stone finder for packed pallets and loose stones (ifm O3R ToF frame), no training.

Why: at ~1 m the O3R225 pixel is ~9 mm, joints are 2-5 mm, so packed stones merge into blobs
and the team detector only finds fragments. But the stone size is known. So:

  1. floor plane (team RANSAC) -> height of every pixel
  2. height levels (layers) from a histogram
  3. per layer: top-down raster (4 mm cells) of the layer surface, joints cut out
     (joint = pixel lower than its 5x5 median by > DIP_MM: mixed pixels on a joint read low)
  4. matched filter: a 205 x 102 mm rectangle at every position and angle.
        fill = how much of the (slightly shrunk) rectangle is surface
        ring = how much of a thin strip just outside the edges is NOT surface
     score = fill * ring. A stone in a packed pallet has joints all round -> high ring.
  5. local maxima, non-max suppression, strict checks -> stone centre, long axis, normal

Output = same Detection objects as adapter.detect_stones, so REF / CAL / find_pick are unchanged.
"""
from __future__ import annotations

import math

import cv2
import numpy as np

import stein_erkennung as se

# ---- geometry (m)
STONE_L = 0.205
STONE_W = 0.102
CELL = 0.004            # raster cell
# ---- tuning
DIP_MM = 3.0            # joint: pixel this much below its 5x5 median
MIN_JOINT_PX = 6        # connected dip pixels needed to count as a joint (not texture)
BAND = 0.018            # +- m around a layer height counts as that layer
SHRINK = 0.012          # fill is measured on the rectangle shrunk by this per side
RING_IN = 0.0           # ring starts at the nominal edge (inside start lets shifted fits tie) ...
RING_OUT = 0.010        # ... and ends this far outside
ANGLE_STEP = 2.0        # deg, coarse search
MIN_FILL = 0.80
MIN_RING = 0.55
MIN_SCORE = 0.55
MIN_TOP_M, MAX_TOP_M = 0.06, 0.50   # stone tops above the floor (box/rover parts are higher)
MIN_LAYER_PX = 120      # a layer needs at least ~half a stone of pixels
NMS_DIST = 0.08         # m, two stones' centres are never closer than this
MAX_OVERLAP = 0.10      # accepted stones may overlap by at most 10 % of a stone
EDGE_MARGIN_PX = 2      # rectangle must not touch invalid / image-border pixels


def _overlap(r1, r2):
    """Intersection area of two rotated rects / one stone's area."""
    ok, pts = cv2.rotatedRectangleIntersection(r1, r2)
    if ok == cv2.INTERSECT_NONE or pts is None or len(pts) < 3:
        return 0.0
    return float(cv2.contourArea(cv2.convexHull(pts))) / (r1[1][0] * r1[1][1])


def _levels(h, valid):
    hv = h[valid & (h > 0.03) & (h < 1.0)]
    if hv.size == 0:
        return []
    bins = np.arange(0.03, 1.0, 0.005)
    hist, edges = np.histogram(hv, bins=bins)
    hs = np.convolve(hist, np.ones(3) / 3, mode="same")
    levels = []
    for i in range(1, len(hs) - 1):
        if hs[i] >= hs[i - 1] and hs[i] > hs[i + 1] and hist[max(i - 3, 0):i + 4].sum() >= MIN_LAYER_PX:
            c = 0.5 * (edges[i] + edges[i + 1])
            if MIN_TOP_M <= c <= MAX_TOP_M and all(abs(c - l) > 2 * BAND for l in levels):
                levels.append(c)
    return levels


def _raster(ab, mask, origin, shape):
    img = np.zeros(shape, np.uint8)
    ij = np.floor((ab[mask] - origin) / CELL).astype(int)
    ok = (ij[:, 0] >= 0) & (ij[:, 0] < shape[1]) & (ij[:, 1] >= 0) & (ij[:, 1] < shape[0])
    img[ij[ok, 1], ij[ok, 0]] = 1
    return img


def _score_maps(surface, blocked):
    """Returns best score, its angle, fill, ring per raster cell (rectangle centred there)."""
    H, W = surface.shape
    s = surface.astype(np.float32)
    known = 1.0 - blocked.astype(np.float32)     # 1 = we know what is there
    l_in = max(int(round((STONE_L - 2 * SHRINK) / CELL)), 3)
    w_in = max(int(round((STONE_W - 2 * SHRINK) / CELL)), 3)
    l_a = int(round((STONE_L - 2 * RING_IN) / CELL))
    w_a = int(round((STONE_W - 2 * RING_IN) / CELL))
    l_b = int(round((STONE_L + 2 * RING_OUT) / CELL))
    w_b = int(round((STONE_W + 2 * RING_OUT) / CELL))
    best = np.zeros((H, W), np.float32)
    best_ang = np.zeros((H, W), np.float32)
    best_fill = np.zeros((H, W), np.float32)
    best_ring = np.zeros((H, W), np.float32)
    c = (W / 2.0, H / 2.0)
    for ang in np.arange(0.0, 180.0, ANGLE_STEP):
        Mf = cv2.getRotationMatrix2D(c, ang, 1.0)
        Mb = cv2.invertAffineTransform(Mf)
        rs = cv2.warpAffine(s, Mf, (W, H), flags=cv2.INTER_NEAREST, borderValue=0)
        rk = cv2.warpAffine(known, Mf, (W, H), flags=cv2.INTER_NEAREST, borderValue=0)
        box = lambda img, l, w: cv2.boxFilter(img, -1, (l, w), normalize=False,
                                              borderType=cv2.BORDER_CONSTANT)
        fill = box(rs, l_in, w_in) / float(l_in * w_in)
        ring_area = float(l_b * w_b - l_a * w_a)
        ring_surf = (box(rs, l_b, w_b) - box(rs, l_a, w_a)) / ring_area
        ring_known = (box(rk, l_b, w_b) - box(rk, l_a, w_a)) / ring_area
        ring = np.clip(1.0 - ring_surf, 0, 1) * (ring_known > 0.6)   # unknown ring = no evidence
        whole_known = box(rk, l_b, w_b) / float(l_b * w_b)
        sc = fill * ring * (whole_known > 0.9)
        sc_b = cv2.warpAffine(sc, Mb, (W, H), flags=cv2.INTER_NEAREST, borderValue=0)
        upd = sc_b > best
        if upd.any():
            best[upd] = sc_b[upd]
            best_ang[upd] = ang
            best_fill[upd] = cv2.warpAffine(fill, Mb, (W, H), flags=cv2.INTER_NEAREST)[upd]
            best_ring[upd] = cv2.warpAffine(ring, Mb, (W, H), flags=cv2.INTER_NEAREST)[upd]
    return best, best_ang, best_fill, best_ring


def _refine(surface, blocked, cx, cy, ang0):
    """Fine search +-3 deg / +-3 cells around a coarse hit, sub-cell via score-weighted mean."""
    H, W = surface.shape
    pad = int((STONE_L + 2 * RING_OUT) / CELL) + 8
    x0, y0 = max(int(cx) - pad, 0), max(int(cy) - pad, 0)
    x1, y1 = min(int(cx) + pad, W), min(int(cy) + pad, H)
    sub_s, sub_b = surface[y0:y1, x0:x1], blocked[y0:y1, x0:x1]
    best = (-1.0, cx, cy, ang0, 0, 0)
    for a in np.arange(ang0 - 3.0, ang0 + 3.01, 0.5):
        sc, fi, ri = _score_at_angle(sub_s, sub_b, a)
        yy, xx = int(cy) - y0, int(cx) - x0
        win = sc[max(yy - 4, 0):yy + 5, max(xx - 4, 0):xx + 5]
        if win.size == 0:
            continue
        k = np.unravel_index(np.argmax(win), win.shape)
        if win[k] > best[0]:
            py, px = k[0] + max(yy - 4, 0), k[1] + max(xx - 4, 0)
            # sub-cell centre: weighted mean of the plateau near the max
            r = 2
            ys, xs = np.mgrid[max(py - r, 0):py + r + 1, max(px - r, 0):px + r + 1]
            w = np.clip(sc[ys, xs] - 0.9 * win[k], 0, None)
            if w.sum() > 0:
                fx, fy = (xs * w).sum() / w.sum(), (ys * w).sum() / w.sum()
            else:
                fx, fy = px, py
            best = (float(win[k]), fx + x0, fy + y0, a, float(fi[py, px]), float(ri[py, px]))
    return best


def _score_at_angle(surface, blocked, ang):
    H, W = surface.shape
    s = surface.astype(np.float32)
    known = 1.0 - blocked.astype(np.float32)
    c = (W / 2.0, H / 2.0)
    Mf = cv2.getRotationMatrix2D(c, ang, 1.0)
    Mb = cv2.invertAffineTransform(Mf)
    rs = cv2.warpAffine(s, Mf, (W, H), flags=cv2.INTER_NEAREST, borderValue=0)
    rk = cv2.warpAffine(known, Mf, (W, H), flags=cv2.INTER_NEAREST, borderValue=0)
    box = lambda img, l, w: cv2.boxFilter(img, -1, (l, w), normalize=False, borderType=cv2.BORDER_CONSTANT)
    l_in = max(int(round((STONE_L - 2 * SHRINK) / CELL)), 3)
    w_in = max(int(round((STONE_W - 2 * SHRINK) / CELL)), 3)
    l_a, w_a = int(round((STONE_L - 2 * RING_IN) / CELL)), int(round((STONE_W - 2 * RING_IN) / CELL))
    l_b, w_b = int(round((STONE_L + 2 * RING_OUT) / CELL)), int(round((STONE_W + 2 * RING_OUT) / CELL))
    fill = box(rs, l_in, w_in) / float(l_in * w_in)
    ring_area = float(l_b * w_b - l_a * w_a)
    ring = np.clip(1.0 - (box(rs, l_b, w_b) - box(rs, l_a, w_a)) / ring_area, 0, 1)
    ring *= ((box(rk, l_b, w_b) - box(rk, l_a, w_a)) / ring_area) > 0.6
    sc = fill * ring * ((box(rk, l_b, w_b) / float(l_b * w_b)) > 0.9)
    back = lambda m: cv2.warpAffine(m, Mb, (W, H), flags=cv2.INTER_LINEAR, borderValue=0)
    return back(sc), back(fill), back(ring)


def find_stones(xyz, gueltig, rng=None):
    """-> list of dicts: point (3D, camera frame, top centre), axis (3D unit, long axis),
    normal (3D unit, towards camera), plus info (score, fill, ring, height, layer)."""
    rng = rng or np.random.default_rng(1)
    valid = gueltig & np.isfinite(xyz).all(-1) & (np.linalg.norm(xyz, axis=-1) > 0.05)
    if valid.sum() < 500:
        return [], {}
    bp, n = se.finde_boden(xyz[valid], rng)
    # deterministic in-plane axes (camera x projected onto the floor) -> same frame every photo
    ex = np.array([1.0, 0.0, 0.0]) if abs(n[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    u = ex - np.dot(ex, n) * n
    u /= np.linalg.norm(u)
    v = np.cross(n, u)
    h = np.where(valid, (xyz - bp) @ n, np.nan).astype(np.float32)
    h0 = np.nan_to_num(h, nan=0.0)
    dip = valid & ((h0 - cv2.medianBlur(h0, 5)) < -DIP_MM / 1000.0)
    # joints are lines: drop isolated dip pixels (surface texture), keep connected runs
    nl, lab, st, _ = cv2.connectedComponentsWithStats(dip.astype(np.uint8), connectivity=8)
    keep = np.zeros(nl, bool)
    keep[1:] = st[1:, cv2.CC_STAT_AREA] >= MIN_JOINT_PX
    dip = keep[lab]
    q = xyz - bp
    ab = np.stack([q @ u, q @ v], -1)

    # image-border / invalid neighbourhood: we cannot tell what is there
    inval = (~valid).astype(np.uint8)
    inval[:EDGE_MARGIN_PX, :] = inval[-EDGE_MARGIN_PX:, :] = 1
    inval[:, :EDGE_MARGIN_PX] = inval[:, -EDGE_MARGIN_PX:] = 1

    out = []
    dbg = {"levels": [], "floor": (bp, n, u, v)}
    for lev in _levels(h, valid):
        band = valid & (np.abs(h0 - lev) < BAND)
        surf_px = band & ~dip
        if surf_px.sum() < MIN_LAYER_PX:
            continue
        sel = band | dip
        lo = ab[band].min(0) - 0.15
        hi = ab[band].max(0) + 0.15
        shape = (int((hi[1] - lo[1]) / CELL) + 1, int((hi[0] - lo[0]) / CELL) + 1)
        surf = _raster(ab, surf_px, lo, shape)
        surf = cv2.morphologyEx(surf, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))   # fill splat holes
        joint = cv2.dilate(_raster(ab, dip & (np.abs(h0 - lev) < 2 * BAND), lo, shape), np.ones((2, 2), np.uint8))
        surf &= 1 - joint
        # cells seen by the camera at all (any valid pixel) vs unseen (behind things / outside FOV)
        seen = cv2.morphologyEx(_raster(ab, valid, lo, shape), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
        bad = cv2.dilate(_raster(ab, inval.astype(bool) | ~valid, lo, shape), np.ones((3, 3), np.uint8))
        blocked = ((1 - seen) | (bad & (1 - surf))).astype(np.uint8)
        sc, ang, fill, ring = _score_maps(surf, blocked)
        dbg["levels"].append({"h": lev, "lo": lo, "surf": surf, "score": sc})

        # local maxima + NMS
        k = int(NMS_DIST / CELL) | 1
        peaks = (sc >= cv2.dilate(sc, np.ones((k, k), np.uint8))) & (sc >= MIN_SCORE)
        ys, xs = np.nonzero(peaks)
        order = np.argsort(-sc[ys, xs])
        taken = []
        for i in order:
            cx, cy = float(xs[i]), float(ys[i])
            if any(math.hypot(cx - tx, cy - ty) * CELL < NMS_DIST for tx, ty, _ in taken):
                continue
            s_, fx, fy, a_, fi, ri = _refine(surf, blocked, cx, cy, float(ang[ys[i], xs[i]]))
            if s_ < MIN_SCORE or fi < MIN_FILL or ri < MIN_RING:
                continue
            rect = ((float(fx), float(fy)), (float(STONE_L / CELL), float(STONE_W / CELL)), float(a_))
            if any(_overlap(rect, r) > MAX_OVERLAP for _, _, r in taken):
                continue                     # a better stone already claims this area
            taken.append((fx, fy, rect))
            ca = lo + (np.array([fx, fy]) + 0.5) * CELL           # centre in (a, b) plane metres
            th = math.radians(a_)      # raster x=a, y=b: on-screen clockwise = +angle in (a, b)
            axis2 = np.array([math.cos(th), math.sin(th)])
            # height of this stone's top: median of band pixels inside the stone
            rel = ab - ca
            la, lb = rel @ axis2, rel @ np.array([-axis2[1], axis2[0]])
            # precise long axis: principal axis of this stone's top-surface points (2:1 rectangle)
            sel = band & ~dip & (np.abs(la) < STONE_L / 2 + 0.003) & (np.abs(lb) < STONE_W / 2 + 0.003)
            if sel.sum() > 30:
                pts = ab[sel] - ab[sel].mean(0)
                w_, V_ = np.linalg.eigh(pts.T @ pts)
                pa = V_[:, 1] * (1 if V_[:, 1] @ axis2 >= 0 else -1)
                if w_[1] > 2.5 * w_[0] and math.degrees(math.acos(min(1.0, abs(float(pa @ axis2))))) < 6.0:
                    axis2 = pa / np.linalg.norm(pa)
                    la, lb = rel @ axis2, rel @ np.array([-axis2[1], axis2[0]])
            inside = band & (np.abs(la) < STONE_L / 2 - SHRINK) & (np.abs(lb) < STONE_W / 2 - SHRINK)
            top = float(np.median(h0[inside])) if inside.sum() > 10 else lev
            point = bp + ca[0] * u + ca[1] * v + top * n
            axis = axis2[0] * u + axis2[1] * v
            out.append({
                "point": point, "axis": axis / np.linalg.norm(axis), "normal": n.copy(),
                "inside_px": inside,
                "info": {"stein": True, "score": round(s_, 2), "fill": round(fi, 2), "ring": round(ri, 2),
                         "hoehe_m": round(top, 3), "laenge_m": STONE_L, "breite_m": STONE_W,
                         "greifpunkt_m": [round(float(x), 4) for x in point],
                         "plane_deg": round(math.degrees(th), 1), "am_rand": False},
            })
    out.sort(key=lambda d: (-d["info"]["hoehe_m"], -d["info"]["score"]))
    return out, dbg


def draw(amp, stones, skala=3):
    """Amplitude image with every found stone filled + numbered."""
    g = amp[np.isfinite(amp)]
    lo, hi = (np.percentile(g, 2), np.percentile(g, 98)) if g.size else (0, 1)
    img = np.clip((amp - lo) / max(hi - lo, 1e-6) * 255, 0, 255).astype(np.uint8)
    img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    img = cv2.resize(img, None, fx=skala, fy=skala, interpolation=cv2.INTER_NEAREST)
    cols = [(0, 200, 0), (0, 200, 255), (255, 120, 0), (200, 0, 200), (0, 120, 255), (255, 255, 0)]
    for i, s in enumerate(stones):
        m = cv2.resize(s["inside_px"].astype(np.uint8), None, fx=skala, fy=skala,
                       interpolation=cv2.INTER_NEAREST)
        col = cols[i % len(cols)]
        ov = img.copy()
        ov[m > 0] = col
        img = cv2.addWeighted(ov, 0.45, img, 0.55, 0)
        cnt, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(img, cnt, -1, col, 1)
        ys, xs = np.nonzero(m)
        if len(xs):
            t = f"{i}"
            cv2.putText(img, t, (int(xs.mean()) - 5, int(ys.mean()) + 5), cv2.FONT_HERSHEY_SIMPLEX,
                        0.5, (255, 255, 255), 2)
            cv2.putText(img, t, (int(xs.mean()) - 5, int(ys.mean()) + 5), cv2.FONT_HERSHEY_SIMPLEX,
                        0.5, col, 1)
    return img
