#!/usr/bin/env python3
"""
Parametric exact-manifold STL generator for the Baratza Encore grinder adapter neck.
Zero external dependencies (Python 3 standard library only).

Usage:
    python3 cad/optional/grinder_adapter_neck_baratza_encore.py

Outputs:
    print/optional/grinder_adapter_neck_baratza_encore.stl (in print orientation, Z=0 flat face)

Mates:
  - Top (Z=0 in print orientation): Doso grinder_adapter_seat (3x M3 self-tapping pilot holes
    on R=27.0 mm BCD, D=2.60 mm x 8.0 mm deep, center chute D=33.0 mm)
  - Bottom (Z=10..35 in print orientation): Baratza Encore single-dose hopper
    (hopper.stl upper wall: OD=71.00 mm, ID=68.20 mm, wall=1.40 mm, straight height >= 23.5 mm)
    via a captive double-walled rim channel with lead-in chamfers, 100% support-free.
"""

import math
import os
import struct
from collections import Counter

# ---------------- Editable Design Parameters (mm) ----------------
N_REV = 180              # Angular segments around main axis (2 deg resolution)
N_HOLE = 36              # Angular segments per M3 screw hole (10 deg resolution)

# Seat interface (matches grinder_adapter_seat.step & grinder_adapter_neck_sample.step)
CHUTE_DIAMETER = 33.00   # Center bean chute opening (matches seat)
BOLT_CIRCLE_D  = 54.00   # 3x M3 screw bolt circle diameter (R = 27.0 mm)
HOLE_ANGLES_DEG = [90.0, -30.0, -150.0]  # Print orientation (flips around X to -90, 30, 150)
PILOT_DIAMETER = 2.60    # M3 self-tapping pilot hole diameter
HOLE_DEPTH     = 8.00    # Blind hole depth (matches sample neck; use M3x10 or M3x12 CSK)
HOLE_CHAMFER   = 0.30    # 45-deg screw entry chamfer at Z=0

# Baratza Encore single-dose hopper dimensions (measured from hopper.stl)
HOPPER_OD      = 71.00   # Upper outer diameter of hopper
HOPPER_ID      = 68.20   # Upper inner diameter of hopper
CLEARANCE      = 0.30    # Radial clearance per side (0.60 mm diametral)

# Adapter neck dimensions
SKIRT_WALL     = 3.00    # Outer skirt radial wall thickness
SPIGOT_WALL    = 3.00    # Inner spigot radial wall thickness
PLATE_HEIGHT   = 10.00   # Solid mounting plate thickness (>= HOLE_DEPTH + 2.0 mm)
ENGAGE_HEIGHT  = 25.00   # Vertical engagement over/inside hopper rim

# Derived radii & heights
R_CHUTE      = CHUTE_DIAMETER / 2.0
R_BOLT       = BOLT_CIRCLE_D / 2.0
R_PILOT      = PILOT_DIAMETER / 2.0
R_SPIGOT_OUT = HOPPER_ID / 2.0 - CLEARANCE       # 33.80 mm (OD = 67.60 mm)
R_SPIGOT_IN  = R_SPIGOT_OUT - SPIGOT_WALL        # 30.80 mm (ID = 61.60 mm)
R_SKIRT_IN   = HOPPER_OD / 2.0 + CLEARANCE       # 35.80 mm (ID = 71.60 mm)
R_SKIRT_OUT  = R_SKIRT_IN + SKIRT_WALL           # 38.80 mm (OD = 77.60 mm)
Z_PLATE      = PLATE_HEIGHT                      # 10.00 mm
Z_TOP        = Z_PLATE + ENGAGE_HEIGHT           # 35.00 mm

# Revolved cross-section profile (R, Z), CCW in (R, Z) plane from outer Z=0 to inner Z=0
PROFILE = [
    (R_SKIRT_OUT - 0.30,  0.00),          # Outer edge on Z=0 seat-mating face
    (R_SKIRT_OUT,         0.30),          # 0.3 mm bottom outer edge break
    (R_SKIRT_OUT,         Z_TOP - 0.80),  # Outer skirt vertical wall
    (R_SKIRT_OUT - 0.80,  Z_TOP),         # 0.8 mm x 45 deg outer top chamfer
    (R_SKIRT_IN + 1.00,   Z_TOP),         # Outer skirt rim flat
    (R_SKIRT_IN,          Z_TOP - 1.50),  # Outer skirt inner lead-in chamfer (1.5 x 1.0 mm)
    (R_SKIRT_IN,          Z_PLATE),       # Outer skirt inner mating wall
    (R_SPIGOT_OUT,        Z_PLATE),       # Hopper rim flat seat floor
    (R_SPIGOT_OUT,        Z_TOP - 2.00),  # Inner spigot outer mating wall
    (R_SPIGOT_OUT - 1.20, Z_TOP),         # Inner spigot outer lead-in chamfer (2.0 x 1.2 mm)
    (R_SPIGOT_IN + 0.50,  Z_TOP),         # Inner spigot rim flat
    (R_SPIGOT_IN,         Z_TOP - 0.50),  # Inner spigot inner edge break (0.5 mm)
    (R_SPIGOT_IN,         Z_PLATE),       # Inner spigot straight bore down to plate
    (R_CHUTE,             Z_PLATE),       # Flat horizontal underside step
    (R_CHUTE,             0.00),          # Straight 33 mm center bean chute
]


# ---------------- Exact 2D Polygon Triangulation with Holes ----------------
def cross2(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def point_in_tri(p, a, b, c):
    return (
        cross2(a, b, p) >= -1e-12
        and cross2(b, c, p) >= -1e-12
        and cross2(c, a, p) >= -1e-12
    )


def merge_holes(outer, holes, pts):
    holes_sorted = sorted(holes, key=lambda h: max(pts[i][0] for i in h), reverse=True)
    poly = list(outer)

    for hole in holes_sorted:
        m_pos = max(range(len(hole)), key=lambda k: pts[hole[k]][0])
        m_idx = hole[m_pos]
        M = pts[m_idx]

        best_x = float("inf")
        best_edge_i = None
        n = len(poly)
        for i in range(n):
            u, v = poly[i], poly[(i + 1) % n]
            pu, pv = pts[u], pts[v]
            if (pu[1] <= M[1] < pv[1]) or (pv[1] <= M[1] < pu[1]):
                t = (M[1] - pu[1]) / (pv[1] - pu[1])
                ix = pu[0] + t * (pv[0] - pu[0])
                if ix >= M[0] - 1e-12 and ix < best_x:
                    best_x = ix
                    best_edge_i = i

        assert best_edge_i is not None, "Ray cast failed to hit outer boundary"
        I = (best_x, M[1])
        u, v = poly[best_edge_i], poly[(best_edge_i + 1) % n]
        p_pos = best_edge_i if pts[u][0] >= pts[v][0] else (best_edge_i + 1) % n
        P = pts[poly[p_pos]]

        ta, tb, tc = (M, P, I) if cross2(M, I, P) < 0 else (M, I, P)
        best_cand = None
        best_ang = float("inf")
        best_dist = float("inf")
        for k in range(n):
            vk = poly[k]
            if vk == poly[p_pos] or vk == m_idx:
                continue
            pk = pts[vk]
            prev_p = pts[poly[(k - 1) % n]]
            next_p = pts[poly[(k + 1) % n]]
            if cross2(prev_p, pk, next_p) < 1e-12:
                if abs(cross2(ta, tb, tc)) > 1e-12 and point_in_tri(pk, ta, tb, tc):
                    ang = abs(math.atan2(pk[1] - M[1], pk[0] - M[0]))
                    dist = math.hypot(pk[0] - M[0], pk[1] - M[1])
                    if (ang < best_ang - 1e-9) or (abs(ang - best_ang) <= 1e-9 and dist < best_dist):
                        best_ang = ang
                        best_dist = dist
                        best_cand = k

        vis_pos = best_cand if best_cand is not None else p_pos
        hole_rot = hole[m_pos:] + hole[:m_pos]
        poly = poly[: vis_pos + 1] + hole_rot + [m_idx, poly[vis_pos]] + poly[vis_pos + 1 :]

    return poly


def ear_clip(poly, pts):
    p = list(poly)
    tris = []
    guard = 0
    max_iters = len(p) * len(p) * 4

    while len(p) > 3:
        guard += 1
        if guard > max_iters:
            raise RuntimeError(f"Ear clipping did not converge; remaining={len(p)}")
        n = len(p)
        best_k = None
        best_score = -1.0

        for k in range(n):
            i_prev, i_curr, i_next = p[(k - 1) % n], p[k], p[(k + 1) % n]
            if i_prev == i_curr or i_curr == i_next or i_prev == i_next:
                continue
            a, b, c = pts[i_prev], pts[i_curr], pts[i_next]
            area2 = cross2(a, b, c)
            if area2 <= 1e-10:
                continue
            contains = False
            for m in range(n):
                im = p[m]
                if im in (i_prev, i_curr, i_next):
                    continue
                pm = pts[im]
                if (
                    (abs(pm[0] - a[0]) < 1e-11 and abs(pm[1] - a[1]) < 1e-11)
                    or (abs(pm[0] - b[0]) < 1e-11 and abs(pm[1] - b[1]) < 1e-11)
                    or (abs(pm[0] - c[0]) < 1e-11 and abs(pm[1] - c[1]) < 1e-11)
                ):
                    continue
                if point_in_tri(pm, a, b, c):
                    contains = True
                    break
            if not contains:
                per = (
                    math.hypot(b[0] - a[0], b[1] - a[1])
                    + math.hypot(c[0] - b[0], c[1] - b[1])
                    + math.hypot(a[0] - c[0], a[1] - c[1])
                )
                score = area2 / (per * per) if per > 0 else 0.0
                if score > best_score:
                    best_score = score
                    best_k = k

        if best_k is None:
            removed = False
            for k in range(n):
                i_prev, i_curr, i_next = p[(k - 1) % n], p[k], p[(k + 1) % n]
                if abs(cross2(pts[i_prev], pts[i_curr], pts[i_next])) <= 1e-10:
                    del p[k]
                    removed = True
                    break
            if not removed:
                raise RuntimeError(f"No ear found; remaining={len(p)}")
        else:
            i_prev, i_curr, i_next = p[(best_k - 1) % n], p[best_k], p[(best_k + 1) % n]
            tris.append((i_prev, i_curr, i_next))
            del p[best_k]

    if len(p) == 3 and cross2(pts[p[0]], pts[p[1]], pts[p[2]]) > 1e-12:
        tris.append((p[0], p[1], p[2]))
    return tris


# ---------------- Build Complete 3D Mesh ----------------
def build_mesh():
    verts = []
    tris = []

    def add_vert(x, y, z):
        idx = len(verts)
        verts.append((x, y, z))
        return idx

    rings = []
    for r, z in PROFILE:
        ring = []
        for k in range(N_REV):
            ang = 2.0 * math.pi * k / N_REV
            ring.append(add_vert(r * math.cos(ang), r * math.sin(ang), z))
        rings.append(ring)

    for p_idx in range(len(rings) - 1):
        r0, r1 = rings[p_idx], rings[p_idx + 1]
        for k in range(N_REV):
            kn = (k + 1) % N_REV
            tris.append((r0[k], r0[kn], r1[kn]))
            tris.append((r0[k], r1[kn], r1[k]))

    hole_z0_loops_cw = []
    r_mouth = R_PILOT + HOLE_CHAMFER
    for h_deg in HOLE_ANGLES_DEG:
        rad = math.radians(h_deg)
        hx, hy = R_BOLT * math.cos(rad), R_BOLT * math.sin(rad)
        h_rings = []
        for hr, hz in [(r_mouth, 0.0), (R_PILOT, HOLE_CHAMFER), (R_PILOT, HOLE_DEPTH)]:
            hring = []
            for k in range(N_HOLE):
                ang = 2.0 * math.pi * k / N_HOLE
                hring.append(add_vert(hx + hr * math.cos(ang), hy + hr * math.sin(ang), hz))
            h_rings.append(hring)

        hole_z0_loops_cw.append(list(reversed(h_rings[0])))

        for p_idx in range(len(h_rings) - 1):
            r0, r1 = h_rings[p_idx], h_rings[p_idx + 1]
            for k in range(N_HOLE):
                kn = (k + 1) % N_HOLE
                tris.append((r0[k], r1[k], r1[kn]))
                tris.append((r0[k], r1[kn], r0[kn]))

        c_idx = add_vert(hx, hy, HOLE_DEPTH)
        top_ring = h_rings[-1]
        for k in range(N_HOLE):
            kn = (k + 1) % N_HOLE
            tris.append((c_idx, top_ring[kn], top_ring[k]))

    pts_2d = {i: (v[0], v[1]) for i, v in enumerate(verts)}
    outer_ccw = list(rings[0])
    holes_cw = [list(reversed(rings[-1]))] + hole_z0_loops_cw
    merged_poly = merge_holes(outer_ccw, holes_cw, pts_2d)
    for a, b, c in ear_clip(merged_poly, pts_2d):
        tris.append((a, c, b))  # -Z outward normal on Z=0 mating face

    return verts, tris


def validate_mesh(verts, tris):
    half_edges = Counter()
    undirected = Counter()
    deg = 0
    signed_vol = 0.0
    for a, b, c in tris:
        va, vb, vc = verts[a], verts[b], verts[c]
        signed_vol += (
            va[0] * (vb[1] * vc[2] - vb[2] * vc[1])
            - va[1] * (vb[0] * vc[2] - vb[2] * vc[0])
            + va[2] * (vb[0] * vc[1] - vb[1] * vc[0])
        ) / 6.0
        ax, ay, az = vb[0] - va[0], vb[1] - va[1], vb[2] - va[2]
        bx, by, bz = vc[0] - va[0], vc[1] - va[1], vc[2] - va[2]
        nx, ny, nz = ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx
        if 0.5 * math.sqrt(nx * nx + ny * ny + nz * nz) < 1e-10:
            deg += 1
        for u, v in ((a, b), (b, c), (c, a)):
            half_edges[(u, v)] += 1
            undirected[(min(u, v), max(u, v))] += 1

    non_manifold = sum(1 for v in undirected.values() if v != 2)
    bad_orient = sum(1 for (u, v), cnt in half_edges.items() if cnt != 1 or half_edges.get((v, u), 0) != 1)
    euler = len(verts) - len(undirected) + len(tris)
    assert non_manifold == 0 and bad_orient == 0 and deg == 0 and signed_vol > 0 and euler == 0, (
        f"Validation failed: non_manifold={non_manifold}, bad_orient={bad_orient}, "
        f"deg={deg}, vol={signed_vol}, euler={euler}"
    )
    print(
        f"Validated: {len(verts)} verts, {len(tris)} tris, "
        f"volume={signed_vol/1000.0:.2f} cm^3, watertight 2-manifold (euler={euler})"
    )


def write_binary_stl(path, verts, tris, header_text="Doso Baratza Encore Grinder Adapter Neck"):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    hdr = header_text.encode("ascii")[:80].ljust(80, b" ")
    with open(path, "wb") as f:
        f.write(hdr)
        f.write(struct.pack("<I", len(tris)))
        for a, b, c in tris:
            va, vb, vc = verts[a], verts[b], verts[c]
            ax, ay, az = vb[0] - va[0], vb[1] - va[1], vb[2] - va[2]
            bx, by, bz = vc[0] - va[0], vc[1] - va[1], vc[2] - va[2]
            nx, ny, nz = ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx
            l = math.sqrt(nx * nx + ny * ny + nz * nz)
            if l > 0:
                nx /= l
                ny /= l
                nz /= l
            f.write(struct.pack("<12fH", nx, ny, nz, *va, *vb, *vc, 0))
    print(f"Wrote {path} ({os.path.getsize(path)} bytes)")


if __name__ == "__main__":
    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
    out_path = os.path.join(repo_root, "print", "optional", "grinder_adapter_neck_baratza_encore.stl")
    verts, tris = build_mesh()
    validate_mesh(verts, tris)
    write_binary_stl(out_path, verts, tris)
