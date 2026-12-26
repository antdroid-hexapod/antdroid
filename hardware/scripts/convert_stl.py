#!/usr/bin/env python3
"""Convert AntDroid reference STLs to compact Binary STLs and analyze geometry.

Pure Python 3, zero external dependencies.
Reads 10 STLs from antdroid-hardware-master/stl/, writes Binary STLs to:
  - antdroid/hardware/meshes/
  - antdroid/simulator/public/meshes/
  - antdroid/ros2_ws/src/antdroid_description/meshes/
And saves exact geometry + mounting/pivot analysis to:
  - antdroid/hardware/meshes/mesh_manifest.json
"""

from __future__ import annotations

import json
import math
import os
import shutil
import struct
import sys
from collections import Counter, defaultdict
from pathlib import Path

# Source -> destination mapping (relative to stl/ root)
STL_MAP: list[tuple[str, str]] = [
    ("cuerpo/Base inferior.stl", "base_inferior.stl"),
    ("cuerpo/Base superior RPI2.stl", "base_superior_rpi2.stl"),
    ("cuerpo/Separador cuerpo.stl", "separador_cuerpo.stl"),
    ("cuerpo/Soporte camara.stl", "soporte_camara.stl"),
    ("pata/Coxa.stl", "coxa.stl"),
    ("pata/Femur.stl", "femur.stl"),
    ("pata/Femur simetria.stl", "femur_simetria.stl"),
    ("pata/Separador.stl", "separador_pata.stl"),
    ("pata/Tibia.stl", "tibia.stl"),
    ("996R/Tapa servo.stl", "tapa_servo.stl"),
]

Vec3 = tuple[float, float, float]
Tri = tuple[Vec3, Vec3, Vec3, Vec3]  # (normal, v1, v2, v3)


def is_binary_stl(data: bytes) -> bool:
    if len(data) < 84:
        return False
    tri_count = struct.unpack_from("<I", data, 80)[0]
    return 84 + 50 * tri_count == len(data)


def parse_binary_stl(data: bytes) -> list[Tri]:
    tri_count = struct.unpack_from("<I", data, 80)[0]
    tris: list[Tri] = []
    offset = 84
    unpack = struct.Struct("<12fH").unpack_from
    for _ in range(tri_count):
        vals = unpack(data, offset)
        offset += 50
        n = (vals[0], vals[1], vals[2])
        v1 = (vals[3], vals[4], vals[5])
        v2 = (vals[6], vals[7], vals[8])
        v3 = (vals[9], vals[10], vals[11])
        tris.append((n, v1, v2, v3))
    return tris


def parse_ascii_stl(data: bytes) -> list[Tri]:
    text = data.decode("utf-8", errors="ignore")
    tris: list[Tri] = []
    normal: Vec3 = (0.0, 0.0, 0.0)
    verts: list[Vec3] = []
    for raw in text.splitlines():
        parts = raw.strip().split()
        if not parts:
            continue
        kw = parts[0].lower()
        if kw == "facet" and len(parts) >= 5 and parts[1].lower() == "normal":
            normal = (float(parts[2]), float(parts[3]), float(parts[4]))
            verts = []
        elif kw == "vertex" and len(parts) >= 4:
            verts.append((float(parts[1]), float(parts[2]), float(parts[3])))
        elif kw == "endfacet":
            if len(verts) == 3:
                tris.append((normal, verts[0], verts[1], verts[2]))
            verts = []
    return tris


def compute_normal(v1: Vec3, v2: Vec3, v3: Vec3) -> Vec3:
    ux, uy, uz = v2[0] - v1[0], v2[1] - v1[1], v2[2] - v1[2]
    vx, vy, vz = v3[0] - v1[0], v3[1] - v1[1], v3[2] - v1[2]
    nx = uy * vz - uz * vy
    ny = uz * vx - ux * vz
    nz = ux * vy - uy * vx
    length = math.sqrt(nx * nx + ny * ny + nz * nz)
    if length > 1e-12:
        return (nx / length, ny / length, nz / length)
    return (0.0, 0.0, 0.0)


def write_binary_stl(path: Path, header_label: str, tris: list[Tri]) -> int:
    header = header_label.encode("ascii", errors="replace")[:80].ljust(80, b"\x00")
    buf = bytearray(84 + 50 * len(tris))
    buf[0:80] = header
    struct.pack_into("<I", buf, 80, len(tris))
    pack_into = struct.Struct("<12fH").pack_into
    offset = 84
    for n, v1, v2, v3 in tris:
        nx, ny, nz = n
        if nx == 0.0 and ny == 0.0 and nz == 0.0:
            nx, ny, nz = compute_normal(v1, v2, v3)
        pack_into(
            buf,
            offset,
            nx, ny, nz,
            v1[0], v1[1], v1[2],
            v2[0], v2[1], v2[2],
            v3[0], v3[1], v3[2],
            0,
        )
        offset += 50
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(buf)
    return len(buf)


def unique_vertices(tris: list[Tri], decimals: int = 3) -> list[Vec3]:
    seen: dict[tuple[float, float, float], Vec3] = {}
    for _, v1, v2, v3 in tris:
        for v in (v1, v2, v3):
            k = (round(v[0], decimals), round(v[1], decimals), round(v[2], decimals))
            if k not in seen:
                seen[k] = v
    return list(seen.values())


def bbox(verts: list[Vec3]) -> tuple[Vec3, Vec3]:
    xs = [v[0] for v in verts]
    ys = [v[1] for v in verts]
    zs = [v[2] for v in verts]
    return (min(xs), min(ys), min(zs)), (max(xs), max(ys), max(zs))


def round3(v: Vec3) -> list[float]:
    return [round(v[0], 3), round(v[1], 3), round(v[2], 3)]


def analyze_plate_geometry(name: str, tris: list[Tri], verts: list[Vec3]) -> dict:
    """Analyze Base inferior / Base superior RPI2 for coxa servo mount positions.

    Specifically checks:
      - Plate flatness / primary axis / thickness axis
      - Z-layer histogram to find plate top/bottom faces
      - Circular/arc vertex clusters (cylindrical holes) in XY using circle fitting
        or high-density edge analysis
      - Vertex density & vertical wall segment counts near (±78, ±55), (0, ±55), (0, ±78)
    """
    bmin, bmax = bbox(verts)
    cx = (bmin[0] + bmax[0]) * 0.5
    cy = (bmin[1] + bmax[1]) * 0.5
    cz = (bmin[2] + bmax[2]) * 0.5
    sx = bmax[0] - bmin[0]
    sy = bmax[1] - bmin[1]
    sz = bmax[2] - bmin[2]

    # Identify thin axis (plate normal)
    dims = [("x", sx), ("y", sy), ("z", sz)]
    thin_axis = min(dims, key=lambda d: d[1])[0]

    def proj(v: Vec3) -> tuple[float, float, float]:
        # Returns (u, w, t) where t is the thin axis
        if thin_axis == "x":
            return (v[1], v[2], v[0])
        elif thin_axis == "y":
            return (v[0], v[2], v[1])
        else:
            return (v[0], v[1], v[2])

    # Z (thin-axis) histogram
    t_hist = Counter(round(proj(v)[2], 1) for v in verts)
    top_t_levels = [{"coord": k, "vertex_count": c} for k, c in t_hist.most_common(8)]

    # Center coordinates relative to plate bbox center
    pverts = [(proj(v)[0], proj(v)[1], proj(v)[2]) for v in verts]
    pcu = (min(p[0] for p in pverts) + max(p[0] for p in pverts)) * 0.5
    pcw = (min(p[1] for p in pverts) + max(p[1] for p in pverts)) * 0.5

    # Find vertical triangles (normal perpendicular to thin axis) -> holes, cutouts, edges
    vertical_segments: list[tuple[float, float, float, float]] = []
    # Also track vertex counts in 2mm-grid cells for vertical-wall vertices
    wall_verts_by_cell: dict[tuple[int, int], list[tuple[float, float]]] = defaultdict(list)
    wall_all: list[tuple[float, float]] = []

    for n, v1, v2, v3 in tris:
        nx, ny, nz = n
        if nx == 0.0 and ny == 0.0 and nz == 0.0:
            nx, ny, nz = compute_normal(v1, v2, v3)
        nt = {"x": nx, "y": ny, "z": nz}[thin_axis]
        if abs(nt) < 0.15:  # vertical face (wall of hole/cutout/outer rim)
            pv1, pv2, pv3 = proj(v1), proj(v2), proj(v3)
            # Midpoint in plate plane
            mu = (pv1[0] + pv2[0] + pv3[0]) / 3.0
            mw = (pv1[1] + pv2[1] + pv3[1]) / 3.0
            wall_all.append((mu, mw))
            # Check horizontal edges on this triangle
            pts = [pv1, pv2, pv3]
            for i in range(3):
                a, b = pts[i], pts[(i + 1) % 3]
                if abs(a[2] - b[2]) < 0.1:
                    seg_len = math.hypot(a[0] - b[0], a[1] - b[1])
                    if seg_len > 0.2:
                        vertical_segments.append((a[0], a[1], b[0], b[1]))
            cell = (int(round(mu / 5.0)), int(round(mw / 5.0)))
            wall_verts_by_cell[cell].append((mu, mw))

    # Extract cylindrical hole centers using connected components of short segments
    # on a spatial grid (radius ~1-6mm for M2.5/M3/bearing holes, or larger for servo shafts)
    # Build undirected graph of rounded 2D vertices from vertical_segments (unique Z projected)
    adj: dict[tuple[int, int], set[tuple[int, int]]] = defaultdict(set)
    pt_map: dict[tuple[int, int], tuple[float, float]] = {}

    def key2d(x: float, y: float) -> tuple[int, int]:
        return (int(round(x * 100)), int(round(y * 100)))

    for x1, y1, x2, y2 in vertical_segments:
        if math.hypot(x2 - x1, y2 - y1) > 8.0:
            # Skip long straight edges (plate perimeter, big slot walls)
            continue
        k1, k2 = key2d(x1, y1), key2d(x2, y2)
        if k1 != k2:
            adj[k1].add(k2)
            adj[k2].add(k1)
            pt_map[k1] = (x1, y1)
            pt_map[k2] = (x2, y2)

    visited: set[tuple[int, int]] = set()
    circles: list[dict] = []
    for node in list(adj.keys()):
        if node in visited:
            continue
        # BFS component
        comp: list[tuple[int, int]] = []
        stack = [node]
        visited.add(node)
        while stack:
            cur = stack.pop()
            comp.append(cur)
            for nb in adj[cur]:
                if nb not in visited:
                    visited.add(nb)
                    stack.append(nb)
        if len(comp) < 10:
            continue
        pts = [pt_map[k] for k in comp]
        us = [p[0] for p in pts]
        ws = [p[1] for p in pts]
        min_u, max_u = min(us), max(us)
        min_w, max_w = min(ws), max(ws)
        du, dw = max_u - min_u, max_w - min_w
        if du < 1.5 or dw < 1.5 or max(du, dw) > 35.0:
            continue
        cu = (min_u + max_u) * 0.5
        cw = (min_w + max_w) * 0.5
        radii = [math.hypot(p[0] - cu, p[1] - cw) for p in pts]
        r_mean = sum(radii) / len(radii)
        if r_mean < 0.8:
            continue
        r_std = math.sqrt(sum((r - r_mean) ** 2 for r in radii) / len(radii))
        aspect = min(du, dw) / max(du, dw)
        if aspect > 0.78 and r_std / r_mean < 0.15:
            circles.append({
                "raw_u": round(cu, 2),
                "raw_w": round(cw, 2),
                "rel_u": round(cu - pcu, 2),
                "rel_w": round(cw - pcw, 2),
                "radius": round(r_mean, 2),
                "diameter": round(r_mean * 2.0, 2),
                "vertex_count": len(comp),
            })

    # Deduplicate concentric/nearly identical circles (e.g. from top/bottom faces)
    circles.sort(key=lambda c: (-c["vertex_count"], -c["radius"]))
    # Group circles with centers within 1.0mm
    circle_groups: list[dict] = []
    for c in circles:
        merged = False
        for g in circle_groups:
            if math.hypot(c["raw_u"] - g["raw_u"], c["raw_w"] - g["raw_w"]) < 1.5 and abs(c["radius"] - g["radius"]) < 0.6:
                g["vertex_count"] += c["vertex_count"]
                merged = True
                break
        if not merged:
            circle_groups.append(dict(c))

    # Also find ALL rectangular/axis-aligned or angled large loops (servo cutouts)
    # Build graph with ALL segments up to 60mm
    adj_all: dict[tuple[int, int], set[tuple[int, int]]] = defaultdict(set)
    pt_all: dict[tuple[int, int], tuple[float, float]] = {}
    for x1, y1, x2, y2 in vertical_segments:
        k1, k2 = key2d(x1, y1), key2d(x2, y2)
        if k1 != k2:
            adj_all[k1].add(k2)
            adj_all[k2].add(k1)
            pt_all[k1] = (x1, y1)
            pt_all[k2] = (x2, y2)

    visited_all: set[tuple[int, int]] = set()
    large_loops: list[dict] = []
    for node in list(adj_all.keys()):
        if node in visited_all:
            continue
        comp = []
        stack = [node]
        visited_all.add(node)
        while stack:
            cur = stack.pop()
            comp.append(cur)
            for nb in adj_all[cur]:
                if nb not in visited_all:
                    visited_all.add(nb)
                    stack.append(nb)
        if len(comp) < 4:
            continue
        pts = [pt_all[k] for k in comp]
        us = [p[0] for p in pts]
        ws = [p[1] for p in pts]
        du, dw = max(us) - min(us), max(ws) - min(ws)
        # Servo cutout for MG996R is ~41mm x 20mm (or rotated 45 deg -> ~43mm x 43mm)
        if 15.0 <= min(du, dw) <= 65.0 and 25.0 <= max(du, dw) <= 75.0:
            cu = (min(us) + max(us)) * 0.5
            cw = (min(ws) + max(ws)) * 0.5
            large_loops.append({
                "raw_u": round(cu, 2),
                "raw_w": round(cw, 2),
                "rel_u": round(cu - pcu, 2),
                "rel_w": round(cw - pcw, 2),
                "size_u": round(du, 2),
                "size_w": round(dw, 2),
                "vertex_count": len(comp),
            })

    # Find servo-like mounting screw holes: MG996R has 4 holes per servo (approx 49mm x 10mm pattern)
    # Also find all holes with radius 1.0..2.2mm (M2.5-M4 screws) and 2.5..15mm (bearings/pass-through)
    small_holes = [c for c in circle_groups if 1.0 <= c["radius"] <= 2.3]
    big_holes = [c for c in circle_groups if c["radius"] > 2.3]

    # Check vertex counts around expected coxa positions relative to center
    # Note: plate could be rotated 90 deg in XY! Test both (u, w) and (w, u)
    def count_near(pts_list: list[tuple[float, float]], cu0: float, cw0: float, r: float = 12.0) -> int:
        cnt = 0
        r2 = r * r
        for pu, pw in pts_list:
            du = (pu - pcu) - cu0
            dw = (pw - pcw) - cw0
            if du * du + dw * dw <= r2:
                cnt += 1
        return cnt

    # Candidate test points in plate-centered frame
    test_coords = {
        "corner_78_55": [(78, 55), (78, -55), (-78, 55), (-78, -55)],
        "middle_0_55": [(0, 55), (0, -55)],
        "middle_0_78": [(0, 78), (0, -78)],
        "corner_55_78": [(55, 78), (55, -78), (-55, 78), (-55, -78)],
        "middle_55_0": [(55, 0), (-55, 0)],
        "middle_78_0": [(78, 0), (-78, 0)],
    }
    density_probe = {
        label: [
            {"pos": [x, y], "wall_tri_hits_r12mm": count_near(wall_all, x, y, 12.0)}
            for x, y in pts
        ]
        for label, pts in test_coords.items()
    }

    # Detect MG996R servo cutouts directly from long vertical segments (length ~18-45mm)
    # Find ALL vertical faces (area > 0) and group by their midpoint orientation
    long_walls: list[dict] = []
    for x1, y1, x2, y2 in vertical_segments:
        L = math.hypot(x2 - x1, y2 - y1)
        if 18.0 <= L <= 46.0:
            ang = math.degrees(math.atan2(y2 - y1, x2 - x1)) % 180.0
            mx = (x1 + x2) * 0.5 - pcu
            my = (y1 + y2) * 0.5 - pcw
            long_walls.append({
                "mid_u": round(mx, 2),
                "mid_w": round(my, 2),
                "len": round(L, 2),
                "angle_deg": round(ang, 1),
            })

    # Cluster nearby midpoints of parallel opposite edges (~41mm or ~20mm apart)
    # Better: find pairs of parallel lines of similar length (~38-44mm) separated by ~19-23mm
    servo_wall_pairs: list[dict] = []
    long_40 = [w for w in long_walls if 37.0 <= w["len"] <= 45.0]
    # Deduplicate same wall (top/bottom edges of plate)
    dedup_40: list[dict] = []
    for w in long_40:
        if not any(math.hypot(w["mid_u"] - d["mid_u"], w["mid_w"] - d["mid_w"]) < 2.0 and abs(w["angle_deg"] - d["angle_deg"]) < 3.0 for d in dedup_40):
            dedup_40.append(w)

    for i in range(len(dedup_40)):
        for j in range(i + 1, len(dedup_40)):
            a, b = dedup_40[i], dedup_40[j]
            da = abs(a["angle_deg"] - b["angle_deg"])
            da = min(da, 180.0 - da)
            if da > 3.0:
                continue
            dist = math.hypot(a["mid_u"] - b["mid_u"], a["mid_w"] - b["mid_w"])
            if 18.0 <= dist <= 24.0:
                cu = (a["mid_u"] + b["mid_u"]) * 0.5
                cw = (a["mid_w"] + b["mid_w"]) * 0.5
                servo_wall_pairs.append({
                    "rel_u": round(cu, 2),
                    "rel_w": round(cw, 2),
                    "wall_len": round((a["len"] + b["len"]) * 0.5, 2),
                    "wall_sep": round(dist, 2),
                    "angle_deg": round(a["angle_deg"], 1),
                })

    # Find ALL 4-hole / 2-hole symmetric outer cluster centroids (distance > 35mm from center)
    outer_big_holes = [
        h for h in big_holes if math.hypot(h["rel_u"], h["rel_w"]) > 35.0
    ]

    return {
        "thin_axis": thin_axis,
        "bbox_center_raw": round3((cx, cy, cz)),
        "plate_plane_axes": [a for a in ("x", "y", "z") if a != thin_axis],
        "plate_center_uw": [round(pcu, 3), round(pcw, 3)],
        "top_thin_axis_levels": top_t_levels,
        "total_small_holes_count": len(small_holes),
        "total_big_holes_count": len(big_holes),
        "big_holes": sorted(big_holes, key=lambda h: (round(h["rel_u"], 0), round(h["rel_w"], 0))),
        "outer_big_holes": sorted(outer_big_holes, key=lambda h: (round(h["rel_u"], 0), round(h["rel_w"], 0))),
        "small_holes_sample": sorted(
            [h for h in small_holes if math.hypot(h["rel_u"], h["rel_w"]) > 40.0],
            key=lambda h: (round(h["rel_u"], 0), round(h["rel_w"], 0)),
        ),
        "large_loops": large_loops,
        "mg996r_wall_pairs": servo_wall_pairs,
        "density_probe": density_probe,
        "long_walls_38_45mm": dedup_40[:30],
    }


def analyze_circles_3d(tris: list[Tri], verts: list[Vec3]) -> dict:
    """Detect cylindrical holes projected onto each principal plane (XY, XZ, YZ)."""
    bmin, bmax = bbox(verts)
    res: dict[str, list[dict]] = {}
    for plane, a_idx, b_idx, n_idx in [
        ("XY", 0, 1, 2),
        ("XZ", 0, 2, 1),
        ("YZ", 1, 2, 0),
    ]:
        # Gather edges lying in planes perpendicular to n_idx
        adj: dict[tuple[int, int], set[tuple[int, int]]] = defaultdict(set)
        pt_map: dict[tuple[int, int], tuple[float, float]] = {}

        def key2d(x: float, y: float) -> tuple[int, int]:
            return (int(round(x * 50)), int(round(y * 50)))

        for n, v1, v2, v3 in tris:
            nn = n
            if nn == (0.0, 0.0, 0.0):
                nn = compute_normal(v1, v2, v3)
            if abs(nn[n_idx]) < 0.2:
                pts = [v1, v2, v3]
                for i in range(3):
                    p1, p2 = pts[i], pts[(i + 1) % 3]
                    if abs(p1[n_idx] - p2[n_idx]) < 0.1:
                        d = math.hypot(p1[a_idx] - p2[a_idx], p1[b_idx] - p2[b_idx])
                        if 0.05 < d < 6.0:
                            k1 = key2d(p1[a_idx], p1[b_idx])
                            k2 = key2d(p2[a_idx], p2[b_idx])
                            if k1 != k2:
                                adj[k1].add(k2)
                                adj[k2].add(k1)
                                pt_map[k1] = (p1[a_idx], p1[b_idx])
                                pt_map[k2] = (p2[a_idx], p2[b_idx])

        visited: set[tuple[int, int]] = set()
        found: list[dict] = []
        for node in list(adj.keys()):
            if node in visited:
                continue
            comp = []
            stack = [node]
            visited.add(node)
            while stack:
                cur = stack.pop()
                comp.append(cur)
                for nb in adj[cur]:
                    if nb not in visited:
                        visited.add(nb)
                        stack.append(nb)
            if len(comp) < 8:
                continue
            pts = [pt_map[k] for k in comp]
            us = [p[0] for p in pts]
            vs = [p[1] for p in pts]
            du, dv = max(us) - min(us), max(vs) - min(vs)
            if du < 1.5 or dv < 1.5 or max(du, dv) > 30.0:
                continue
            cu = (min(us) + max(us)) * 0.5
            cv = (min(vs) + max(vs)) * 0.5
            radii = [math.hypot(p[0] - cu, p[1] - cv) for p in pts]
            rm = sum(radii) / len(radii)
            rs = math.sqrt(sum((r - rm) ** 2 for r in radii) / len(radii))
            if min(du, dv) / max(du, dv) > 0.78 and rs / rm < 0.16:
                found.append({
                    "c": [round(cu, 2), round(cv, 2)],
                    "d": round(rm * 2.0, 2),
                    "n": len(comp),
                })

        # Deduplicate
        found.sort(key=lambda x: (-x["n"], -x["d"]))
        dedup: list[dict] = []
        for f in found:
            if not any(math.hypot(f["c"][0] - g["c"][0], f["c"][1] - g["c"][1]) < 1.5 and abs(f["d"] - g["d"]) < 1.0 for g in dedup):
                dedup.append(f)
        res[plane] = sorted(dedup, key=lambda x: -x["d"])[:20]

    # Distance between two biggest holes in each plane with diameter >= 4mm (likely pivots/bearings)
    pivot_candidates: dict[str, list[dict]] = {}
    for plane, holes in res.items():
        big = [h for h in holes if h["d"] >= 4.0]
        pairs = []
        for i in range(len(big)):
            for j in range(i + 1, len(big)):
                dist = math.hypot(big[i]["c"][0] - big[j]["c"][0], big[i]["c"][1] - big[j]["c"][1])
                if dist > 20.0:
                    pairs.append({
                        "a": big[i],
                        "b": big[j],
                        "distance_mm": round(dist, 2),
                    })
        pairs.sort(key=lambda p: -p["distance_mm"])
        pivot_candidates[plane] = pairs[:8]

    return {
        "holes_by_plane": res,
        "pivot_pair_candidates": pivot_candidates,
        "bbox_min": round3(bmin),
        "bbox_max": round3(bmax),
    }


def main() -> int:
    repo_root = Path(__file__).resolve().parents[2]
    workspace_root = repo_root.parent
    stl_root = workspace_root / "antdroid-hardware-master" / "stl"

    out_dirs = [
        repo_root / "hardware" / "meshes",
        repo_root / "simulator" / "public" / "meshes",
        repo_root / "ros2_ws" / "src" / "antdroid_description" / "meshes",
    ]
    for d in out_dirs:
        d.mkdir(parents=True, exist_ok=True)

    manifest: dict = {
        "source_dir": str(stl_root),
        "output_dirs": [str(d.relative_to(repo_root)).replace("\\", "/") for d in out_dirs],
        "reference_configuration_h": {
            "CoxaLength": 54,
            "FemurLength": 70,
            "TibiaLength": 155,
            "CoxaOffsetX": 78,
            "CoxaOffsetY": 55,
            "MiddleCoxaOffsetY": 78,
        },
        "meshes": {},
        "geometry_analysis": {},
    }

    total_src_bytes = 0
    total_bin_bytes = 0

    for rel_src, dst_name in STL_MAP:
        src_path = stl_root / rel_src
        if not src_path.exists():
            print(f"ERROR: Missing source STL: {src_path}", file=sys.stderr)
            return 1
        data = src_path.read_bytes()
        src_size = len(data)
        total_src_bytes += src_size

        if is_binary_stl(data):
            src_format = "binary"
            tris = parse_binary_stl(data)
            primary_out = out_dirs[0] / dst_name
            primary_out.write_bytes(data)
            bin_size = len(data)
        else:
            src_format = "ascii"
            tris = parse_ascii_stl(data)
            primary_out = out_dirs[0] / dst_name
            bin_size = write_binary_stl(primary_out, f"AntDroid {dst_name} binary STL", tris)

        expected_size = 84 + 50 * len(tris)
        assert bin_size == expected_size, f"Size mismatch for {dst_name}: {bin_size} != {expected_size}"
        total_bin_bytes += bin_size

        # Copy to simulator and ros2_ws
        for extra_dir in out_dirs[1:]:
            shutil.copy2(primary_out, extra_dir / dst_name)

        verts = unique_vertices(tris, decimals=3)
        bmin, bmax = bbox(verts)
        center = tuple((bmin[i] + bmax[i]) * 0.5 for i in range(3))
        size = tuple(bmax[i] - bmin[i] for i in range(3))

        manifest["meshes"][dst_name] = {
            "source_rel": rel_src,
            "source_format": src_format,
            "source_size_bytes": src_size,
            "binary_size_bytes": bin_size,
            "triangle_count": len(tris),
            "unique_vertex_count": len(verts),
            "bbox_min_mm": round3(bmin),
            "bbox_max_mm": round3(bmax),
            "center_mm": round3(center),
            "size_mm": round3(size),
        }

        if dst_name in ("base_inferior.stl", "base_superior_rpi2.stl"):
            manifest["geometry_analysis"][dst_name] = analyze_plate_geometry(dst_name, tris, verts)
        elif dst_name in ("coxa.stl", "femur.stl", "femur_simetria.stl", "tibia.stl", "separador_cuerpo.stl"):
            manifest["geometry_analysis"][dst_name] = analyze_circles_3d(tris, verts)

        print(
            f"[OK] {dst_name:24s} | {src_format:6s} | {len(tris):6d} tris | "
            f"{src_size:9d} -> {bin_size:9d} B | size=({size[0]:.2f}, {size[1]:.2f}, {size[2]:.2f}) mm"
        )

    manifest["totals"] = {
        "mesh_count": len(STL_MAP),
        "total_source_bytes": total_src_bytes,
        "total_binary_bytes": total_bin_bytes,
        "compression_ratio": round(total_src_bytes / total_bin_bytes, 2) if total_bin_bytes else 0.0,
    }

    manifest_path = out_dirs[0] / "mesh_manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2), encoding="utf-8")

    # Final verification across all 3 directories
    for d in out_dirs:
        for _, dst_name in STL_MAP:
            p = d / dst_name
            assert p.exists(), f"Missing output {p}"
            raw = p.read_bytes()
            assert is_binary_stl(raw), f"Invalid binary STL header/size: {p}"

    print(
        f"\nTOTAL: {len(STL_MAP)} meshes | {total_src_bytes:,} -> {total_bin_bytes:,} bytes "
        f"({manifest['totals']['compression_ratio']}x smaller)"
    )
    print(f"Manifest saved: {manifest_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
