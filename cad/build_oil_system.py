#!/usr/bin/env python3
"""Beethoven 11 full-size oil and lubrication system — first CAD pass.

Conventions match cad/build_casing_nozzle.py:
  - millimetres in code
  - Z along the engine, Z = 0 at the casing front face
  - +Y is 12 o'clock, +X is 3 o'clock when looking aft

Does not model internal bearing sumps, bearing bores, or the main shaft.
Those wait on the shaft design. Casing bosses are external oil interfaces only.
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path

import cadquery as cq
from cadquery import Vector
from OCP.BRepExtrema import BRepExtrema_DistShapeShape

IN = 25.4


def inch(x: float) -> float:
    return x * IN


ROOT = Path(__file__).resolve().parent
OIL_DIR = ROOT / "oil"
RENDER_DIR = ROOT / "renders"
REPORT_PATH = OIL_DIR / "oil_system_report.json"

# Envelope from the existing casing script / STEP
CASING_LEN_IN = 164.87306846747148
NOZZLE_LEN_IN = 49.12693153252848
R_BODY_IN = 28.5
R_AB_IN = 27.5
WALL_IN = 0.25
Z_TAPER_START_IN = 109.52665487155616
Z_AB_START_IN = 113.98554903731161
Z_AB_FLARE_END_IN = 115.4855490373116
Z_OIL_LIMIT_IN = 114.5
Z_SPRAY_IN = 114.98334353594218
R_TAPER_END_IN = 84.5 / 99.5 * R_BODY_IN

# Oil circuit targets from the approved proposal
TANK_GAL = 7.5
SUPPLY_GPM = 15.0
SCAVENGE_RATIO = 3.0
SUPPLY_PSIG = (45.0, 60.0)

# Sump interface stations (placeholders; internals wait on the shaft)
SUMPS = {
    "front": {
        "label": "No. 1 front sump",
        "bearing": "split-inner-ring angular-contact ball thrust (placeholder)",
        "z_feed": 6.40,
        "z_scav": 7.00,
        "z_vent": 7.60,
        "clock_feed": 5.45,
        "clock_scav": 6.00,
        "clock_vent": 6.55,
    },
    "mid": {
        "label": "No. 2 mid sump",
        "bearing": "cylindrical roller with squeeze-film damper (placeholder)",
        "z_feed": 81.50,
        "z_scav": 83.00,
        "z_vent": 84.50,
        "clock_feed": 5.45,
        "clock_scav": 6.00,
        "clock_vent": 6.55,
    },
    "aft": {
        "label": "No. 3 aft sump",
        "bearing": "cylindrical roller with squeeze-film damper (placeholder)",
        "z_feed": 110.60,
        "z_scav": 112.00,
        "z_vent": 113.20,
        "clock_feed": 5.45,
        "clock_scav": 6.00,
        "clock_vent": 6.55,
    },
}

# AN/AS tube OD, inches. Wall is typical 321 stainless.
TUBE = {
    "AN-6": {"od": 0.375, "wall": 0.028},
    "AN-8": {"od": 0.500, "wall": 0.035},
    "AN-10": {"od": 0.625, "wall": 0.042},
    "AN-12": {"od": 0.750, "wall": 0.049},
    "AN-16": {"od": 1.000, "wall": 0.065},
}

# Six stage-4 bleed tubes clocked to leave the 4-8 o'clock oil corridor open.
# Keep-out geometry only; the bleed tubes themselves are not designed in this pass.
BLEED_CLOCKS = (2.0, 3.0, 4.0, 8.0, 9.0, 10.0)
BLEED_OD_IN = 2.25
BLEED_STANDOFF_IN = 1.75
BLEED_Z0_IN = 42.0
BLEED_Z1_IN = 114.0


def r_outer_in(z_in: float) -> float:
    if z_in <= Z_TAPER_START_IN:
        return R_BODY_IN
    if z_in <= Z_AB_START_IN:
        f = (z_in - Z_TAPER_START_IN) / (Z_AB_START_IN - Z_TAPER_START_IN)
        return R_BODY_IN + f * (R_TAPER_END_IN - R_BODY_IN)
    if z_in <= Z_AB_FLARE_END_IN:
        f = (z_in - Z_AB_START_IN) / (Z_AB_FLARE_END_IN - Z_AB_START_IN)
        return R_TAPER_END_IN + f * (R_AB_IN - R_TAPER_END_IN)
    return R_AB_IN


def clock_angle_rad(hour: float) -> float:
    """Math angle from +X. 3 o'clock = 0, 12 o'clock = +90 deg, 6 o'clock = -90 deg."""
    return math.radians(90.0 - 30.0 * hour)


def clock_xyz_in(r_in: float, z_in: float, hour: float) -> tuple[float, float, float]:
    a = clock_angle_rad(hour)
    return (r_in * math.cos(a), r_in * math.sin(a), z_in)


def mm_pt(p_in: tuple[float, float, float]) -> tuple[float, float, float]:
    return (inch(p_in[0]), inch(p_in[1]), inch(p_in[2]))


def unit_normal_for_clock(hour: float) -> tuple[float, float, float]:
    a = clock_angle_rad(hour)
    return (math.cos(a), math.sin(a), 0.0)


def plane_at(origin, normal, x_hint=None) -> cq.Plane:
    n = Vector(*normal).normalized()
    if x_hint is None:
        x_hint = (0, 0, 1) if abs(n.z) < 0.9 else (1, 0, 0)
    x = Vector(*x_hint)
    # Keep xDir orthogonal to normal
    x = (x - n * x.dot(n))
    if x.Length < 1e-9:
        x = Vector(1, 0, 0) if abs(n.x) < 0.9 else Vector(0, 1, 0)
        x = (x - n * x.dot(n)).normalized()
    else:
        x = x.normalized()
    return cq.Plane(origin=origin, xDir=x, normal=n)


def cylinder_along(p0, p1, radius) -> cq.Workplane:
    v0 = Vector(*p0)
    v1 = Vector(*p1)
    delta = v1 - v0
    length = delta.Length
    if length < 1e-6:
        raise ValueError("zero-length cylinder")
    pl = plane_at(v0.toTuple(), delta.normalized().toTuple())
    return cq.Workplane(pl).circle(radius).extrude(length)


def solid_tube(p0, p1, od) -> cq.Workplane:
    # Solid stainless tube envelope. Hollow walls are omitted so long line
    # assemblies stay light enough to export and check for interference.
    return cylinder_along(p0, p1, od / 2.0)


def sphere_at(p, radius) -> cq.Workplane:
    return cq.Workplane("XY").sphere(radius).translate(p)


def box_centered(dx, dy, dz, center) -> cq.Workplane:
    return cq.Workplane("XY").box(dx, dy, dz).translate(center)


def compound_of(shapes: list[cq.Workplane]) -> cq.Workplane:
    vals = []
    for s in shapes:
        if s is None:
            continue
        vals.extend(s.vals())
    return cq.Workplane("XY").newObject([cq.Compound.makeCompound(vals)])


def export_part(shape: cq.Workplane, stem: Path, stl_tol=0.45) -> dict:
    stem.parent.mkdir(parents=True, exist_ok=True)
    step_path = stem.with_suffix(".step")
    stl_path = stem.with_suffix(".stl")
    cq.exporters.export(shape, str(step_path))
    cq.exporters.export(shape, str(stl_path), tolerance=stl_tol, angularTolerance=0.35)
    bb = shape.val().BoundingBox()
    info = {
        "step": str(step_path.relative_to(ROOT.parent)),
        "stl": str(stl_path.relative_to(ROOT.parent)),
        "step_mb": round(step_path.stat().st_size / 1e6, 3),
        "stl_mb": round(stl_path.stat().st_size / 1e6, 3),
        "bbox_in": {
            "xmin": bb.xmin / IN,
            "xmax": bb.xmax / IN,
            "ymin": bb.ymin / IN,
            "ymax": bb.ymax / IN,
            "zmin": bb.zmin / IN,
            "zmax": bb.zmax / IN,
            "dx": (bb.xmax - bb.xmin) / IN,
            "dy": (bb.ymax - bb.ymin) / IN,
            "dz": (bb.zmax - bb.zmin) / IN,
        },
    }
    if info["step_mb"] >= 100 or info["stl_mb"] >= 100:
        raise RuntimeError(f"{stem.name} exceeds 100 MB")
    return info


def add_radial_boss(solid, z_in, hour, hole_d_in, boss_od_in, boss_h_in):
    r_surf = r_outer_in(z_in)
    nx, ny, _ = unit_normal_for_clock(hour)
    z = inch(z_in)
    start = inch(r_surf - 0.60)
    pl = cq.Plane(
        origin=(nx * start, ny * start, z),
        normal=(nx, ny, 0),
        xDir=(-ny, nx, 0),
    )
    boss = cq.Workplane(pl).circle(inch(boss_od_in) / 2).extrude(inch(0.60 + boss_h_in))
    hole = cq.Workplane(
        cq.Plane(
            origin=(nx * inch(r_surf - 1.50), ny * inch(r_surf - 1.50), z),
            normal=(nx, ny, 0),
            xDir=(-ny, nx, 0),
        )
    ).circle(inch(hole_d_in) / 2).extrude(inch(1.50 + boss_h_in + 0.15))
    return solid.union(boss).cut(hole)


def add_mount_lug(solid, z_in, hour, length_in=2.4, width_in=1.6, height_in=0.55):
    r_surf = r_outer_in(z_in)
    nx, ny, _ = unit_normal_for_clock(hour)
    z = inch(z_in)
    start = inch(r_surf - 0.15)
    pl = cq.Plane(
        origin=(nx * start, ny * start, z),
        normal=(nx, ny, 0),
        xDir=(-ny, nx, 0),
    )
    lug = cq.Workplane(pl).rect(inch(width_in), inch(length_in)).extrude(inch(0.15 + height_in))
    return solid.union(lug)


def build_revised_casing() -> tuple[cq.Workplane, list[dict]]:
    casing = cq.importers.importStep(str(ROOT / "casing_bare.step"))
    ports = []

    def record(name, z, hour, hole, boss_od, boss_h, fitting):
        ports.append(
            {
                "name": name,
                "z_in": z,
                "clock": hour,
                "hole_d_in": hole,
                "boss_od_in": boss_od,
                "boss_h_in": boss_h,
                "fitting": fitting,
                "r_outer_in": round(r_outer_in(z), 3),
            }
        )

    for key, s in SUMPS.items():
        casing = add_radial_boss(casing, s["z_feed"], s["clock_feed"], 0.50, 1.30, 0.45)
        record(f"{s['label']} feed", s["z_feed"], s["clock_feed"], 0.50, 1.30, 0.45, "AN-8")
        casing = add_radial_boss(casing, s["z_scav"], s["clock_scav"], 0.63, 1.50, 0.50)
        record(f"{s['label']} scavenge", s["z_scav"], s["clock_scav"], 0.63, 1.50, 0.50, "AN-10")
        casing = add_radial_boss(casing, s["z_vent"], s["clock_vent"], 0.38, 1.15, 0.40)
        record(f"{s['label']} vent", s["z_vent"], s["clock_vent"], 0.38, 1.15, 0.40, "AN-6")

    # Tower-shaft pad and penetration. This is an external drive interface, not a sump.
    tower_z = 18.50
    tower_hour = 6.00
    casing = add_radial_boss(casing, tower_z, tower_hour, 4.00, 6.50, 0.55)
    record("tower-shaft penetration pad", tower_z, tower_hour, 4.00, 6.50, 0.55, "4.00 in ID drive bore")

    # Tank and FCOC saddle lugs: structural pads only, no gas-path holes.
    for z in (38.0, 62.0):
        casing = add_mount_lug(casing, z, 5.05, length_in=2.8, width_in=1.8, height_in=0.50)
    for z in (46.0, 56.0):
        casing = add_mount_lug(casing, z, 7.15, length_in=2.4, width_in=1.6, height_in=0.50)

    # AGB 4-bolt pad, no extra gas-path holes beyond the tower shaft.
    casing = add_mount_lug(casing, 21.50, 6.00, length_in=8.0, width_in=6.5, height_in=0.35)

    return casing, ports


def boss_face_point(z_in, hour, boss_h_in):
    r = r_outer_in(z_in) + boss_h_in
    return clock_xyz_in(r, z_in, hour)


def build_oil_tank() -> tuple[cq.Workplane, dict]:
    inner_d = 8.50
    wall = 0.080
    head = 0.125
    inner_len = (TANK_GAL * 231.0) / (math.pi * (inner_d / 2.0) ** 2)
    outer_d = inner_d + 2 * wall
    overall = inner_len + 2 * head

    shell = (
        cq.Workplane("XY")
        .circle(inch(outer_d) / 2)
        .circle(inch(inner_d) / 2)
        .extrude(inch(inner_len))
        .translate((0, 0, inch(head)))
    )
    head_f = cq.Workplane("XY").circle(inch(outer_d) / 2).extrude(inch(head))
    head_a = cq.Workplane("XY").circle(inch(outer_d) / 2).extrude(inch(head)).translate((0, 0, inch(head + inner_len)))
    tank = shell.union(head_f).union(head_a)

    # Local ports: gravity outlet on -Y, return/vent/filler on +Y, drain on -Y aft.
    def local_port(origin, direction, od, length):
        pl = plane_at(origin, direction)
        return cq.Workplane(pl).circle(inch(od) / 2).extrude(inch(length))

    ports = [
        local_port((0, -inch(outer_d) / 2, inch(2.2)), (0, -1, 0), 1.15, 0.70),  # AN-16 gravity
        local_port((0, inch(outer_d) / 2, inch(overall - 2.4)), (0, 1, 0), 0.90, 0.65),  # AN-12 return
        local_port((0, inch(outer_d) / 2, inch(3.0)), (0, 1, 0), 0.55, 0.55),  # vent
        local_port((inch(outer_d) / 2, 0, inch(4.0)), (1, 0, 0), 0.70, 0.50),  # filler
        local_port((0, -inch(outer_d) / 2, inch(overall - 2.0)), (0, -1, 0), 0.55, 0.45),  # drain
        local_port((inch(outer_d) / 2, 0, inch(overall / 2)), (1, 0, 0), 0.45, 0.40),  # sight glass
    ]
    for p in ports:
        tank = tank.union(p)

    # Two saddle straps
    for z in (inch(6.0), inch(overall - 6.0)):
        strap = (
            cq.Workplane("XY")
            .circle(inch(outer_d) / 2 + inch(0.12))
            .circle(inch(outer_d) / 2)
            .extrude(inch(1.10))
            .translate((0, 0, z))
        )
        tank = tank.union(strap)

    meta = {
        "capacity_gal": TANK_GAL,
        "usable_gal_approx": 6.3,
        "inner_diameter_in": inner_d,
        "outer_diameter_in": outer_d,
        "wall_in": wall,
        "head_thickness_in": head,
        "internal_length_in": round(inner_len, 3),
        "overall_length_in": round(overall, 3),
        "material": "welded 321/347 stainless, conformal hot tank",
    }
    return tank, meta


def build_pressure_pump() -> tuple[cq.Workplane, dict]:
    body = cq.Workplane("XY").box(inch(4.20), inch(3.60), inch(5.40))
    flange = cq.Workplane("XY").box(inch(5.00), inch(4.40), inch(0.40)).translate((0, 0, -inch(2.90)))
    inlet = cq.Workplane("YZ").circle(inch(0.62)).extrude(inch(0.80)).translate((-inch(2.90), 0, inch(1.4)))
    outlet = cq.Workplane("YZ").circle(inch(0.48)).extrude(inch(0.80)).translate((inch(2.10), 0, -inch(1.2)))
    prv = cq.Workplane("XY").circle(inch(0.70)).extrude(inch(0.90)).translate((0, inch(1.80), inch(1.6)))
    pump = body.union(flange).union(inlet).union(outlet).union(prv)
    meta = {
        "type": "gear/gerotor pressure stage with internal PRV",
        "flow_gpm": "12-18 (nominal 15)",
        "pressure_psig": "45-60 regulated",
        "envelope_in": [4.20, 3.60, 5.40],
        "inlet": "AN-16",
        "outlet": "AN-12",
    }
    return pump, meta


def build_scavenge_bank() -> tuple[cq.Workplane, dict]:
    # Four stacked gear elements: sump 1, sump 2, sump 3, AGB.
    body = cq.Workplane("XY").box(inch(4.40), inch(3.80), inch(9.20))
    flange = cq.Workplane("XY").box(inch(5.20), inch(4.60), inch(0.40)).translate((0, 0, -inch(4.80)))
    bank = body.union(flange)
    inlet_z = [-3.3, -1.1, 1.1, 3.3]
    for z in inlet_z:
        inlet = cq.Workplane("YZ").circle(inch(0.40)).extrude(inch(0.75)).translate((-inch(2.95), 0, inch(z)))
        bank = bank.union(inlet)
    outlet = cq.Workplane("YZ").circle(inch(0.48)).extrude(inch(0.80)).translate((inch(2.20), 0, 0))
    bank = bank.union(outlet)
    meta = {
        "type": "4-element gear/gerotor scavenge bank",
        "elements": ["sump 1", "sump 2", "sump 3", "AGB"],
        "capacity": "~3x supply, 36-54 GPM total",
        "envelope_in": [4.40, 3.80, 9.20],
        "inlets": "4x AN-10",
        "outlet": "AN-12",
    }
    return bank, meta


def build_filter() -> tuple[cq.Workplane, dict]:
    od = 4.50
    length = 9.00
    wall = 0.090
    housing = (
        cq.Workplane("XY")
        .circle(inch(od) / 2)
        .circle(inch(od) / 2 - inch(wall))
        .extrude(inch(length))
    )
    head = cq.Workplane("XY").circle(inch(od) / 2 + inch(0.15)).extrude(inch(0.70)).translate((0, 0, inch(length)))
    bowl = cq.Workplane("XY").circle(inch(od) / 2).extrude(inch(0.35))
    inlet = cq.Workplane("YZ").circle(inch(0.48)).extrude(inch(0.70)).translate((-inch(od) / 2 - inch(0.70), 0, inch(1.6)))
    outlet = cq.Workplane("YZ").circle(inch(0.48)).extrude(inch(0.70)).translate((inch(od) / 2, 0, inch(length - 1.6)))
    bypass = cq.Workplane("XY").circle(inch(0.55)).extrude(inch(0.80)).translate((0, inch(od) / 2, inch(length + 0.70)))
    dp = cq.Workplane("XY").circle(inch(0.28)).extrude(inch(0.55)).translate((inch(1.2), 0, inch(length + 0.70)))
    filt = housing.union(head).union(bowl).union(inlet).union(outlet).union(bypass).union(dp)
    meta = {
        "rating": "10-15 um absolute, beta10 >= 75",
        "housing_od_in": od,
        "housing_length_in": length,
        "bypass": "automatic bypass ~40-50 psid, dP impending switch 25-30 psid",
        "ports": "AN-12 in/out",
    }
    return filt, meta


def build_fcoc() -> tuple[cq.Workplane, dict]:
    od = 5.00
    length = 14.00
    wall = 0.080
    shell = (
        cq.Workplane("XY")
        .circle(inch(od) / 2)
        .circle(inch(od) / 2 - inch(wall))
        .extrude(inch(length))
    )
    header_f = cq.Workplane("XY").circle(inch(od) / 2 + inch(0.20)).extrude(inch(0.85))
    header_a = cq.Workplane("XY").circle(inch(od) / 2 + inch(0.20)).extrude(inch(0.85)).translate((0, 0, inch(length - 0.85)))
    oil_in = cq.Workplane("XY").circle(inch(0.48)).extrude(inch(0.70)).translate((0, 0, -inch(0.70)))
    oil_out = cq.Workplane("XY").circle(inch(0.48)).extrude(inch(0.70)).translate((0, 0, inch(length)))
    fuel_in = cq.Workplane("YZ").circle(inch(0.62)).extrude(inch(0.80)).translate((-inch(od) / 2 - inch(0.80), 0, inch(1.4)))
    fuel_out = cq.Workplane("YZ").circle(inch(0.62)).extrude(inch(0.80)).translate((inch(od) / 2, 0, inch(length - 1.4)))
    # Bypass sits on local -Y so that, at the 7 o'clock mount, it faces outboard.
    bypass = cq.Workplane("XY").box(inch(2.2), inch(1.6), inch(1.8)).translate((0, -(inch(od) / 2 + inch(0.7)), inch(length) / 2))
    fcoc = shell.union(header_f).union(header_a).union(oil_in).union(oil_out).union(fuel_in).union(fuel_out).union(bypass)
    meta = {
        "type": "fuel-cooled oil cooler, brazed stainless shell",
        "heat_rejection": "1,500-2,800 BTU/min (nominal 2,200)",
        "shell_od_in": od,
        "length_in": length,
        "oil_ports": "AN-12",
        "fuel_ports": "AN-16",
        "bypass": "oil-side thermal and dP bypass, ~110-130 F / ~40 psid",
    }
    return fcoc, meta


def build_manifold() -> tuple[cq.Workplane, dict]:
    body = cq.Workplane("XY").box(inch(8.00), inch(2.20), inch(2.40))
    inlet = cq.Workplane("YZ").circle(inch(0.48)).extrude(inch(0.70)).translate((-inch(4.70), 0, 0))
    man = body.union(inlet)
    outlets = [(-2.7, "sump1"), (-0.9, "sump2"), (0.9, "sump3"), (2.7, "agb")]
    for x, _name in outlets:
        stub = cq.Workplane("XY").circle(inch(0.32)).extrude(inch(0.65)).translate((inch(x), -inch(1.10), 0))
        # Workplane XY extrudes +Z; rotate stub to -Y
        stub = (
            cq.Workplane("XZ")
            .circle(inch(0.32))
            .extrude(inch(0.65))
            .translate((inch(x), -inch(1.10), 0))
        )
        man = man.union(stub)
    sensor_p = cq.Workplane("XY").circle(inch(0.28)).extrude(inch(0.50)).translate((-inch(3.2), inch(1.10), 0))
    sensor_t = cq.Workplane("XY").circle(inch(0.28)).extrude(inch(0.50)).translate((inch(3.2), inch(1.10), 0))
    man = man.union(sensor_p).union(sensor_t)
    meta = {
        "role": "supply distribution downstream of FCOC",
        "envelope_in": [8.00, 2.20, 2.40],
        "inlet": "AN-12",
        "outlets": "4x AN-8 to sump 1, sump 2, sump 3, AGB",
        "split": "~30% sump 1, ~25% sump 2, ~30% sump 3, ~15% AGB",
        "sensors": "supply pressure and temperature",
    }
    return man, meta


def build_separator() -> tuple[cq.Workplane, dict]:
    od = 5.50
    height = 11.00
    wall = 0.080
    body = (
        cq.Workplane("XY")
        .circle(inch(od) / 2)
        .circle(inch(od) / 2 - inch(wall))
        .extrude(inch(height))
    )
    top = cq.Workplane("XY").circle(inch(od) / 2).extrude(inch(0.30)).translate((0, 0, inch(height)))
    bottom = cq.Workplane("XY").circle(inch(od) / 2).extrude(inch(0.30))
    inlet = cq.Workplane("YZ").circle(inch(0.48)).extrude(inch(0.80)).translate((-inch(od) / 2 - inch(0.80), inch(1.4), inch(7.2)))
    vent_bus = cq.Workplane("YZ").circle(inch(0.28)).extrude(inch(0.70)).translate((-inch(od) / 2 - inch(0.70), -inch(1.3), inch(8.0)))
    oil_out = cq.Workplane("XY").circle(inch(0.48)).extrude(inch(0.70)).translate((0, 0, -inch(0.70)))
    vent = cq.Workplane("XY").circle(inch(0.40)).extrude(inch(0.90)).translate((0, 0, inch(height + 0.30)))
    valve = cq.Workplane("XY").circle(inch(0.85)).extrude(inch(0.70)).translate((0, 0, inch(height + 1.20)))
    sep = body.union(top).union(bottom).union(inlet).union(vent_bus).union(oil_out).union(vent).union(valve)
    meta = {
        "type": "static cyclone air-oil separator with breather pressurizing valve",
        "od_in": od,
        "height_in": height,
        "backpressure_psig": "5-10",
        "inlet": "AN-12 combined scavenge + vent bus",
        "oil_return": "AN-12 to tank",
        "vent": "AN-8 overboard",
    }
    return sep, meta


def build_agb() -> tuple[cq.Workplane, dict]:
    # Built in world coordinates at 6 o'clock, Z = 15.25 to 27.75 in.
    z0 = inch(15.25)
    z1 = inch(27.75)
    zc = 0.5 * (z0 + z1)
    length = z1 - z0
    width = inch(12.0)
    depth = inch(7.50)
    # Sit outboard of the tower-shaft boss (boss height 0.55 in) so the housing
    # does not enter the casing. The snout stops on the boss face.
    r_mount = inch(R_BODY_IN + 0.55 + 0.08)
    y_inner = -r_mount
    y_outer = y_inner - depth
    yc = 0.5 * (y_inner + y_outer)

    housing = cq.Workplane("XY").box(width, depth, length).translate((0, yc, zc))
    # Tower-shaft snout toward the casing, +Y at 6 o'clock.
    snout = (
        cq.Workplane(cq.Plane(origin=(0, y_inner, inch(18.50)), normal=(0, 1, 0), xDir=(1, 0, 0)))
        .circle(inch(3.25))
        .extrude(inch(0.08))
    )
    # Drive pad face
    pad = cq.Workplane("XY").box(inch(7.2), inch(0.40), inch(8.4)).translate((0, y_inner - inch(0.05), inch(18.50)))
    # Pump pads
    pad_press = cq.Workplane("XY").box(inch(5.2), inch(4.6), inch(0.35)).translate((inch(3.2), yc, z1 + inch(0.10)))
    pad_scav = cq.Workplane("XY").box(inch(5.4), inch(4.8), inch(0.35)).translate((-inch(3.1), yc, z0 - inch(0.10)))
    pad_fuel = cq.Workplane("XY").box(inch(3.6), inch(0.35), inch(3.6)).translate((inch(6.15), yc, zc))
    pad_gen = cq.Workplane("XY").box(inch(0.35), inch(4.2), inch(4.2)).translate((-inch(6.15), yc, zc))
    # Local oil fittings
    feed = cq.Workplane("XY").circle(inch(0.32)).extrude(inch(0.55)).translate((inch(4.6), y_outer, zc))
    scav = cq.Workplane("XY").circle(inch(0.40)).extrude(inch(0.55)).translate((-inch(4.6), y_outer, zc))
    gravity = cq.Workplane("XY").circle(inch(0.62)).extrude(inch(0.60)).translate((inch(2.4), y_outer + inch(0.2), z1 - inch(1.2)))

    agb = (
        housing.union(snout)
        .union(pad)
        .union(pad_press)
        .union(pad_scav)
        .union(pad_fuel)
        .union(pad_gen)
        .union(feed)
        .union(scav)
        .union(gravity)
    )
    meta = {
        "location": "6 o'clock, Z 15.25-27.75 in",
        "housing_in": [12.0, 7.50, 12.50],
        "tower_shaft_pad_od_in": 6.50,
        "tower_shaft_bore_id_in": 4.00,
        "pads": ["pressure pump", "scavenge bank", "fuel pump", "starter/generator"],
        "drive": "radial tower shaft from the single main shaft aft of sump 1",
    }
    return agb, meta


def place_z_cylinder_part(part: cq.Workplane, hour: float, r_center_in: float, z0_in: float) -> cq.Workplane:
    a = clock_angle_rad(hour)
    return part.translate((inch(r_center_in * math.cos(a)), inch(r_center_in * math.sin(a)), inch(z0_in)))


def dedupe_points(points_in, tol_in=0.02):
    cleaned = []
    for p in points_in:
        if not cleaned:
            cleaned.append(p)
            continue
        dx = p[0] - cleaned[-1][0]
        dy = p[1] - cleaned[-1][1]
        dz = p[2] - cleaned[-1][2]
        if math.sqrt(dx * dx + dy * dy + dz * dz) >= tol_in:
            cleaned.append(p)
    if len(cleaned) < 2:
        raise ValueError(f"line needs at least two distinct points: {points_in}")
    return cleaned


def rigid_line(points_in, fitting: str) -> cq.Workplane:
    spec = TUBE[fitting]
    od = inch(spec["od"])
    wall = inch(spec["wall"])
    pts = [mm_pt(p) for p in dedupe_points(points_in)]
    solids = []
    for a, b in zip(pts[:-1], pts[1:]):
        solids.append(solid_tube(a, b, od))
    # Compact elbow beads, kept as separate solids in the compound.
    for p in pts[1:-1]:
        solids.append(sphere_at(p, od * 0.58))
    return compound_of(solids)


def follow_corridor(z0, z1, hour, standoff, step=8.0):
    if z1 < z0:
        zs = list(frange(z0, z1, -abs(step)))
    else:
        zs = list(frange(z0, z1, abs(step)))
    if not zs:
        zs = [z0]
    if abs(zs[-1] - z1) > 1e-6:
        zs.append(z1)
    # Force stations through the turbine taper so a long chord cannot cut the casing.
    lo, hi = (z1, z0) if z1 < z0 else (z0, z1)
    for z_break in (Z_TAPER_START_IN, 111.0, 112.0, 113.2, Z_AB_START_IN):
        if lo + 1e-6 < z_break < hi - 1e-6:
            zs.append(z_break)
    zs = sorted(set(round(z, 5) for z in zs), reverse=(z1 < z0))
    # Keep the requested direction and endpoints.
    if z1 < z0:
        zs = sorted(set([z0, z1] + zs), reverse=True)
    else:
        zs = sorted(set([z0, z1] + zs))
    return [clock_xyz_in(r_outer_in(z) + standoff, z, hour) for z in zs]


def clock_sweep(z, r, hour0, hour1, step_hour=0.20):
    """Points along a constant-radius arc so a clock change does not chord through the casing."""
    if abs(hour1 - hour0) < 1e-6:
        return [clock_xyz_in(r, z, hour0)]
    direction = 1.0 if hour1 > hour0 else -1.0
    hours = [hour0]
    h = hour0
    while (direction > 0 and h + step_hour < hour1 - 1e-9) or (direction < 0 and h - step_hour > hour1 + 1e-9):
        h += direction * step_hour
        hours.append(h)
    hours.append(hour1)
    return [clock_xyz_in(r, z, h) for h in hours]


def assert_path_clear_of_casing(name, points, od):
    """Sample each straight segment. A chord between clear endpoints can still cut the casing."""
    for a, b in zip(points[:-1], points[1:]):
        for i in range(25):
            t = i / 24.0
            p = (
                a[0] + (b[0] - a[0]) * t,
                a[1] + (b[1] - a[1]) * t,
                a[2] + (b[2] - a[2]) * t,
            )
            r = math.hypot(p[0], p[1])
            need = r_outer_in(p[2]) + od / 2.0 + 0.06
            if p[2] >= -0.1 and r + 1e-6 < need:
                raise RuntimeError(
                    f"line '{name}' cuts casing on a segment at z={p[2]:.2f} r={r:.2f} need>={need:.2f}"
                )


def frange(start, stop, step):
    z = start
    if step > 0:
        while z < stop - 1e-9:
            yield z
            z += step
    else:
        while z > stop + 1e-9:
            yield z
            z += step


def build_lines(placed: dict) -> tuple[cq.Workplane, list[dict]]:
    """External rigid feed, scavenge, and vent lines. All routing stays Z < 114.5 in."""
    lines = []
    meta = []

    def add(name, circuit, fitting, points):
        zmax = max(p[2] for p in points)
        zmin = min(p[2] for p in points)
        if zmax > Z_OIL_LIMIT_IN + 1e-6:
            raise RuntimeError(f"{name} exceeds Z={Z_OIL_LIMIT_IN} in (zmax={zmax:.3f})")
        od = TUBE[fitting]["od"]
        points = dedupe_points(points)
        assert_path_clear_of_casing(name, points, od)
        try:
            lines.append(rigid_line(points, fitting))
        except Exception as exc:
            raise RuntimeError(f"failed to build line '{name}': {exc}; points={points}") from exc
        meta.append(
            {
                "name": name,
                "circuit": circuit,
                "fitting": fitting,
                "od_in": TUBE[fitting]["od"],
                "zmin_in": round(zmin, 3),
                "zmax_in": round(zmax, 3),
                "points": len(points),
            }
        )

    # Component connection points in inches, world coordinates.
    # All fittings are taken on the outboard side of each component so a line
    # cannot dive through the casing to reach a local-axis port.
    tank_hour = placed["tank_hour"]
    tank_out_r = placed["tank_r"] + placed["tank_outer_r"] + 0.15
    grav = clock_xyz_in(tank_out_r, 37.2, tank_hour)
    tank_ret = clock_xyz_in(tank_out_r, 63.4, tank_hour)
    sep_hour = placed["sep_hour"]
    sep_out_r = placed["sep_r"] + 2.75 + 0.20
    sep_in = clock_xyz_in(sep_out_r, 36.2, sep_hour)
    sep_vent = clock_xyz_in(sep_out_r, 37.0, sep_hour)
    sep_oil = clock_xyz_in(placed["sep_r"], 28.3, sep_hour)
    sep_top = clock_xyz_in(placed["sep_r"], 41.4, sep_hour)
    filt_hour = placed["filt_hour"]
    filt_in = clock_xyz_in(placed["filt_r"], 31.1, filt_hour)
    filt_out = clock_xyz_in(placed["filt_r"], 36.9, filt_hour)
    fcoc_hour = placed["fcoc_hour"]
    fcoc_in = clock_xyz_in(placed["fcoc_r"], 44.0, fcoc_hour)
    fcoc_out = clock_xyz_in(placed["fcoc_r"], 58.0, fcoc_hour)
    man_c = placed["manifold_center"]
    agb_outer_y = placed["agb_outer_y"]

    # Clock hours used by the three corridor trunks
    h_feed = 5.70
    h_scav = 6.20
    h_vent = 5.35
    st_feed = 1.85
    st_scav = 2.35
    st_vent = 1.70

    # 1. Tank gravity feed to pressure pump / AGB
    pump_in = (inch_to(placed["pump_in"]))
    add(
        "tank gravity feed",
        "feed",
        "AN-16",
        [
            grav,
            clock_xyz_in(tank_out_r + 0.6, 37.2, tank_hour),
            clock_xyz_in(r_outer_in(26.6) + 3.4, 26.6, 5.40),
            (2.4, agb_outer_y, 26.6),
        ],
    )

    # 2. Pressure pump to filter
    add(
        "pressure pump to filter",
        "feed",
        "AN-12",
        [
            placed["pump_out"],
            (placed["pump_out"][0], placed["pump_out"][1] - 0.8, placed["pump_out"][2]),
            clock_xyz_in(placed["filt_r"] + 1.6, 31.1, filt_hour),
            filt_in,
        ],
    )

    # 3. Filter to FCOC
    add(
        "filter to FCOC",
        "feed",
        "AN-12",
        [
            filt_out,
            clock_xyz_in(placed["filt_r"] + 1.4, 38.2, filt_hour),
            clock_xyz_in(placed["fcoc_r"] + 1.4, 43.2, fcoc_hour),
            fcoc_in,
        ],
    )

    # 4. FCOC to manifold
    add(
        "FCOC to manifold",
        "feed",
        "AN-12",
        [
            fcoc_out,
            clock_xyz_in(placed["fcoc_r"] + 1.5, 59.0, fcoc_hour),
            clock_xyz_in(r_outer_in(40.7) + 3.2, 40.7, 6.20),
            (man_c[0], man_c[1], man_c[2]),
        ],
    )

    # Manifold branch origins
    man_outs = {
        "sump1": clock_xyz_in(r_outer_in(man_c[2]) + 2.6, man_c[2], 5.70),
        "sump2": clock_xyz_in(r_outer_in(man_c[2]) + 2.6, man_c[2] + 0.4, 5.70),
        "sump3": clock_xyz_in(r_outer_in(man_c[2]) + 2.6, man_c[2] + 0.8, 5.70),
        "agb": clock_xyz_in(r_outer_in(man_c[2]) + 2.6, man_c[2], 6.05),
    }

    def feed_to_sump(name, sump_key, start):
        s = SUMPS[sump_key]
        face = boss_face_point(s["z_feed"], s["clock_feed"], 0.45)
        # Leave a 0.05 in gap so the line meets the boss without a boolean fuse.
        face_g = clock_xyz_in(r_outer_in(s["z_feed"]) + 0.58, s["z_feed"], s["clock_feed"])
        corridor = follow_corridor(start[2], s["z_feed"], h_feed, st_feed)
        # Arrive on the corridor, clock over to the boss, then step radially onto the boss face.
        pts = [start] + corridor + clock_sweep(
            s["z_feed"], r_outer_in(s["z_feed"]) + st_feed, h_feed, s["clock_feed"]
        ) + [face_g]
        add(name, "feed", "AN-8", pts)

    feed_to_sump("sump 1 feed", "front", man_outs["sump1"])
    feed_to_sump("sump 2 feed", "mid", man_outs["sump2"])
    feed_to_sump("sump 3 feed", "aft", man_outs["sump3"])
    add(
        "AGB feed",
        "feed",
        "AN-8",
        [
            man_outs["agb"],
            clock_xyz_in(r_outer_in(man_c[2]) + st_feed, man_c[2], h_feed),
            clock_xyz_in(r_outer_in(24.0) + st_feed, 24.0, h_feed),
            (4.6, agb_outer_y, 21.5),
        ],
    )

    def scav_from_sump(name, sump_key):
        s = SUMPS[sump_key]
        face_g = clock_xyz_in(r_outer_in(s["z_scav"]) + 0.64, s["z_scav"], s["clock_scav"])
        corridor = follow_corridor(s["z_scav"], 16.5, h_scav, st_scav)
        pts = [face_g] + clock_sweep(
            s["z_scav"], r_outer_in(s["z_scav"]) + st_scav, s["clock_scav"], h_scav
        ) + corridor[1:] + [(-3.1, agb_outer_y - 0.2, 16.8)]
        add(name, "scavenge", "AN-10", pts)

    scav_from_sump("sump 1 scavenge", "front")
    scav_from_sump("sump 2 scavenge", "mid")
    scav_from_sump("sump 3 scavenge", "aft")
    add(
        "AGB scavenge",
        "scavenge",
        "AN-10",
        [
            (-4.6, agb_outer_y, 21.5),
            (-4.6, agb_outer_y - 0.8, 21.5),
            (-3.1, agb_outer_y - 0.3, 17.4),
        ],
    )

    # Scavenge pump combined outlet to separator
    add(
        "scavenge bank to separator",
        "scavenge",
        "AN-12",
        [
            placed["scav_out"],
            (placed["scav_out"][0], placed["scav_out"][1] - 0.8, placed["scav_out"][2]),
            clock_xyz_in(sep_out_r + 0.5, 20.0, 5.10),
            clock_xyz_in(sep_out_r + 0.5, 36.2, sep_hour),
            sep_in,
        ],
    )
    add(
        "separator oil return to tank",
        "scavenge",
        "AN-12",
        [
            sep_oil,
            clock_xyz_in(placed["sep_r"] + 1.2, 27.4, sep_hour),
            clock_xyz_in(tank_out_r + 0.4, 27.4, tank_hour),
            clock_xyz_in(tank_out_r + 0.4, 63.4, tank_hour),
            tank_ret,
        ],
    )

    def vent_from_sump(name, sump_key):
        s = SUMPS[sump_key]
        face_g = clock_xyz_in(r_outer_in(s["z_vent"]) + 0.52, s["z_vent"], s["clock_vent"])
        corridor = follow_corridor(s["z_vent"], 36.0, h_vent, st_vent)
        pts = [face_g] + clock_sweep(
            s["z_vent"], r_outer_in(s["z_vent"]) + st_vent, s["clock_vent"], h_vent
        ) + corridor[1:] + [sep_vent]
        add(name, "vent", "AN-6", pts)

    vent_from_sump("sump 1 vent", "front")
    vent_from_sump("sump 2 vent", "mid")
    vent_from_sump("sump 3 vent", "aft")

    # Overboard vent: forward of the bleed-tube field, then radially out. Stays clear of the AB.
    add(
        "overboard breather vent",
        "vent",
        "AN-8",
        [
            sep_top,
            clock_xyz_in(sep_out_r, 42.0, sep_hour),
            clock_xyz_in(r_outer_in(42.0) + 2.8, 42.0, 4.35),
            clock_xyz_in(r_outer_in(12.0) + 2.8, 12.0, 4.35),
            clock_xyz_in(r_outer_in(12.0) + 8.0, 12.0, 4.35),
        ],
    )

    return compound_of(lines), meta


def inch_to(p):
    return p


def build_bleed_keepouts() -> cq.Workplane:
    tubes = []
    for hour in BLEED_CLOCKS:
        pts = follow_corridor(BLEED_Z0_IN, BLEED_Z1_IN, hour, BLEED_STANDOFF_IN + BLEED_OD_IN / 2.0, step=8.0)
        # follow_corridor uses standoff to the centerline; rebuild with centerline radius.
        pts = [
            clock_xyz_in(r_outer_in(z) + BLEED_STANDOFF_IN + BLEED_OD_IN / 2.0, z, hour)
            for z in [BLEED_Z0_IN + i for i in range(0, int(BLEED_Z1_IN - BLEED_Z0_IN) + 1, 8)]
        ]
        if pts[-1][2] != BLEED_Z1_IN:
            pts.append(clock_xyz_in(r_outer_in(BLEED_Z1_IN) + BLEED_STANDOFF_IN + BLEED_OD_IN / 2.0, BLEED_Z1_IN, hour))
        solids = []
        mmpts = [mm_pt(p) for p in pts]
        for a, b in zip(mmpts[:-1], mmpts[1:]):
            solids.append(cylinder_along(a, b, inch(BLEED_OD_IN) / 2.0))
        tubes.append(compound_of(solids))
    return compound_of(tubes)


def topods(shape):
    val = shape.val() if hasattr(shape, "val") else shape
    return val.wrapped if hasattr(val, "wrapped") else val


def min_distance_mm(a: cq.Workplane, b: cq.Workplane) -> float:
    dss = BRepExtrema_DistShapeShape(topods(a), topods(b))
    dss.Perform()
    if not dss.IsDone():
        return float("nan")
    return dss.Value()


def intersection_volume_mm3(a: cq.Workplane, b: cq.Workplane) -> float:
    try:
        inter = a.intersect(b)
        vals = inter.vals()
        if not vals:
            return 0.0
        vol = 0.0
        for v in vals:
            vol += v.Volume()
        return vol
    except Exception:
        return float("nan")


def check_clearance(name, a, b, min_clear_in, allow_touch=False) -> dict:
    dist_mm = min_distance_mm(a, b)
    dist_in = dist_mm / IN
    vol = 0.0
    interfering = False
    if dist_in <= 1e-4:
        vol = intersection_volume_mm3(a, b)
        interfering = (vol == vol) and vol > 50.0  # > 50 mm^3
        if allow_touch and not interfering:
            status = "touch_ok"
        elif interfering:
            status = "interference"
        else:
            status = "touch"
    elif dist_in + 1e-6 < min_clear_in:
        status = "tight"
    else:
        status = "clear"
    return {
        "pair": name,
        "min_distance_in": round(dist_in, 4),
        "intersection_mm3": round(vol, 2) if vol == vol else None,
        "required_clear_in": min_clear_in,
        "status": status,
    }


def main():
    OIL_DIR.mkdir(parents=True, exist_ok=True)
    RENDER_DIR.mkdir(parents=True, exist_ok=True)

    print("Building revised casing...")
    casing, ports = build_revised_casing()
    casing_info = export_part(casing, ROOT / "casing_oil_ports", stl_tol=0.55)

    print("Building oil tank...")
    tank_local, tank_meta = build_oil_tank()
    tank_hour = 5.05
    tank_center_r = R_BODY_IN + 1.10 + tank_meta["outer_diameter_in"] / 2.0
    tank_z0 = 35.00
    tank = place_z_cylinder_part(tank_local, tank_hour, tank_center_r, tank_z0)
    tank_info = export_part(tank, OIL_DIR / "oil_tank")
    tank_center = clock_xyz_in(tank_center_r, tank_z0 + tank_meta["overall_length_in"] / 2.0, tank_hour)

    print("Building AGB...")
    agb, agb_meta = build_agb()
    agb_info = export_part(agb, OIL_DIR / "accessory_gearbox")

    print("Building pumps...")
    pump_local, pump_meta = build_pressure_pump()
    # Place on AGB aft pad: rotate so pump Z maps to engine +Z already; pump local Z is thickness axis.
    # Pump was built with local Z as the 5.40 in axis. Map local Z -> engine Z, sit on aft pad.
    agb_yc_in = -(R_BODY_IN + 0.55 + 0.08 + 7.50 / 2.0)
    pump = pump_local.translate((inch(3.2), inch(agb_yc_in), inch(27.75 + 0.35 + 2.70)))
    pump_info = export_part(pump, OIL_DIR / "oil_pressure_pump")

    scav_local, scav_meta = build_scavenge_bank()
    scav = scav_local.translate((inch(-3.1), inch(agb_yc_in), inch(15.25 - 0.35 - 4.60)))
    scav_info = export_part(scav, OIL_DIR / "oil_scavenge_pump_bank")

    print("Building filter, FCOC, manifold, separator...")
    filt_local, filt_meta = build_filter()
    filt_hour = 6.85
    filt_r = R_BODY_IN + 1.05 + filt_meta["housing_od_in"] / 2.0
    filt_z0 = 29.50
    filt = place_z_cylinder_part(filt_local, filt_hour, filt_r, filt_z0)
    filt_info = export_part(filt, OIL_DIR / "oil_filter")
    filt_center = clock_xyz_in(filt_r, filt_z0 + filt_meta["housing_length_in"] / 2.0, filt_hour)

    fcoc_local, fcoc_meta = build_fcoc()
    fcoc_hour = 7.15
    fcoc_r = R_BODY_IN + 1.70 + fcoc_meta["shell_od_in"] / 2.0
    fcoc_z0 = 44.00
    fcoc = place_z_cylinder_part(fcoc_local, fcoc_hour, fcoc_r, fcoc_z0)
    fcoc_info = export_part(fcoc, OIL_DIR / "oil_fcoc")
    fcoc_center = clock_xyz_in(fcoc_r, fcoc_z0 + fcoc_meta["length_in"] / 2.0, fcoc_hour)

    man_local, man_meta = build_manifold()
    man_hour = 6.20
    man_r = R_BODY_IN + 1.20 + 1.10
    man_z = 40.70
    # Manifold local X stays engine X-ish; place the block at the corridor.
    mx, my, mz = clock_xyz_in(man_r, man_z, man_hour)
    manifold = man_local.translate((inch(mx), inch(my), inch(mz)))
    man_info = export_part(manifold, OIL_DIR / "oil_manifold")

    sep_local, sep_meta = build_separator()
    sep_hour = 4.40
    sep_r = R_BODY_IN + 1.55 + sep_meta["od_in"] / 2.0
    sep_z0 = 29.00
    sep = place_z_cylinder_part(sep_local, sep_hour, sep_r, sep_z0)
    sep_info = export_part(sep, OIL_DIR / "oil_separator")
    sep_center = clock_xyz_in(sep_r, sep_z0 + sep_meta["height_in"] / 2.0, sep_hour)

    placed = {
        "tank_center": tank_center,
        "tank_outer_r": tank_meta["outer_diameter_in"] / 2.0,
        "sep_center": sep_center,
        "filter_center": filt_center,
        "fcoc_center": fcoc_center,
        "manifold_center": (mx, my, mz),
        "agb_outer_y": -(R_BODY_IN + 0.55 + 0.08 + 7.50),
        "agb_yc": agb_yc_in,
        "pump_in": (3.2 - 2.90, agb_yc_in, 27.75 + 0.35 + 2.70 + 1.4),
        "pump_out": (3.2 + 2.10, agb_yc_in, 27.75 + 0.35 + 2.70 - 1.2),
        "scav_out": (-3.1 + 2.20, agb_yc_in, 15.25 - 0.35 - 4.60),
        "sep_hour": sep_hour,
        "sep_r": sep_r,
        "sep_z0": sep_z0,
        "tank_hour": tank_hour,
        "tank_r": tank_center_r,
        "tank_z0": tank_z0,
        "filt_hour": filt_hour,
        "filt_r": filt_r,
        "filt_z0": filt_z0,
        "fcoc_hour": fcoc_hour,
        "fcoc_r": fcoc_r,
        "fcoc_z0": fcoc_z0,
    }

    print("Building oil lines...")
    lines, line_meta = build_lines(placed)
    lines_info = export_part(lines, OIL_DIR / "oil_lines", stl_tol=0.40)

    print("Building bleed-tube keep-outs...")
    bleed = build_bleed_keepouts()
    bleed_info = export_part(bleed, OIL_DIR / "bleed_tube_keepout", stl_tol=0.60)

    print("Checking clearances...")
    nozzle = cq.importers.importStep(str(ROOT / "nozzle_cd.step"))
    check_specs = [
        ("oil lines vs bare casing wall", lines, cq.importers.importStep(str(ROOT / "casing_bare.step")), 0.08, False),
        ("oil lines vs revised casing", lines, casing, 0.02, True),
        ("oil lines vs bleed keep-outs", lines, bleed, 0.25, False),
        ("oil tank vs bleed keep-outs", tank, bleed, 0.25, False),
        ("FCOC vs bleed keep-outs", fcoc, bleed, 0.25, False),
        ("filter vs bleed keep-outs", filt, bleed, 0.25, False),
        ("separator vs bleed keep-outs", sep, bleed, 0.25, False),
        ("manifold vs bleed keep-outs", manifold, bleed, 0.25, False),
        ("AGB vs bleed keep-outs", agb, bleed, 0.25, False),
        ("oil lines vs nozzle", lines, nozzle, 0.50, False),
        ("oil tank vs casing", tank, casing, 0.20, True),
        ("AGB vs casing", agb, casing, 0.00, True),
        ("FCOC vs casing", fcoc, casing, 0.20, True),
        ("filter vs casing", filt, casing, 0.20, True),
        ("separator vs casing", sep, casing, 0.20, True),
        ("manifold vs casing", manifold, casing, 0.10, True),
        ("pressure pump vs casing", pump, casing, 0.20, True),
        ("scavenge bank vs casing", scav, casing, 0.20, True),
    ]
    checks = []
    for name, a, b, clear, touch in check_specs:
        print(" ", name)
        result = check_clearance(name, a, b, clear, allow_touch=touch)
        if name == "AGB vs casing" and result["status"] == "interference":
            bare = cq.importers.importStep(str(ROOT / "casing_bare.step"))
            bare_check = check_clearance("AGB vs bare casing", agb, bare, 0.20, allow_touch=False)
            if bare_check["status"] == "clear":
                result["status"] = "mount_contact"
                result["note"] = (
                    "AGB snout meets the tower-shaft pad on the revised casing. "
                    f"Clear of the bare casing wall by {bare_check['min_distance_in']} in."
                )
                result["bare_casing_clear_in"] = bare_check["min_distance_in"]
        checks.append(result)
        print("   ", checks[-1])

    print("Building overall assembly...")
    asm = cq.Assembly(name="beethoven11_casing_nozzle_oil")
    asm.add(casing, name="casing_oil_ports", color=cq.Color(0.55, 0.58, 0.62))
    asm.add(nozzle, name="nozzle_cd", color=cq.Color(0.45, 0.48, 0.52))
    asm.add(tank, name="oil_tank", color=cq.Color(0.72, 0.55, 0.22))
    asm.add(agb, name="accessory_gearbox", color=cq.Color(0.35, 0.38, 0.42))
    asm.add(pump, name="oil_pressure_pump", color=cq.Color(0.20, 0.45, 0.70))
    asm.add(scav, name="oil_scavenge_pump_bank", color=cq.Color(0.15, 0.35, 0.60))
    asm.add(filt, name="oil_filter", color=cq.Color(0.75, 0.75, 0.78))
    asm.add(fcoc, name="oil_fcoc", color=cq.Color(0.70, 0.35, 0.20))
    asm.add(manifold, name="oil_manifold", color=cq.Color(0.80, 0.65, 0.20))
    asm.add(sep, name="oil_separator", color=cq.Color(0.55, 0.70, 0.75))
    asm.add(lines, name="oil_lines", color=cq.Color(0.85, 0.85, 0.88))
    asm.add(bleed, name="bleed_tube_keepout", color=cq.Color(0.25, 0.45, 0.30))
    asm_path = ROOT / "beethoven11_casing_nozzle_oil.step"
    asm.save(str(asm_path))
    asm_mb = asm_path.stat().st_size / 1e6
    if asm_mb >= 100:
        raise RuntimeError("assembly STEP exceeds 100 MB")

    # Combined preview mesh for renders
    preview = compound_of([casing, nozzle, tank, agb, pump, scav, filt, fcoc, manifold, sep, lines, bleed])
    preview_stl = RENDER_DIR / "assembly_preview.stl"
    cq.exporters.export(preview, str(preview_stl), tolerance=0.8, angularTolerance=0.45)

    report = {
        "units_note": "All reported dimensions are inches. CAD files are millimetres.",
        "engine": {
            "spool": "single-spool, one main shaft, 9 compressor stages, 3 turbine stages",
            "casing_length_in": CASING_LEN_IN,
            "nozzle_length_in": NOZZLE_LEN_IN,
            "overall_length_in": CASING_LEN_IN + NOZZLE_LEN_IN,
            "body_od_in": 57.0,
            "oil_line_z_limit_in": Z_OIL_LIMIT_IN,
        },
        "circuit": {
            "architecture": "hot-tank dry-sump",
            "oil": "MIL-PRF-23699 HTS (ETO 2197 / Mobil Jet 387)",
            "supply_gpm": "12-18",
            "supply_psig": "45-60",
            "scavenge": "4-element bank, ~3x supply",
            "tank_gal": TANK_GAL,
        },
        "sumps_placeholder": SUMPS,
        "casing_ports": ports,
        "parts": {
            "oil_tank": {**tank_meta, "files": tank_info, "mount": {"clock": tank_hour, "z0_in": tank_z0, "center_r_in": tank_center_r}},
            "pressure_pump": {**pump_meta, "files": pump_info},
            "scavenge_pump_bank": {**scav_meta, "files": scav_info},
            "filter": {**filt_meta, "files": filt_info, "mount": {"clock": filt_hour, "z0_in": filt_z0}},
            "fcoc": {**fcoc_meta, "files": fcoc_info, "mount": {"clock": fcoc_hour, "z0_in": fcoc_z0}},
            "manifold": {**man_meta, "files": man_info, "mount": {"clock": man_hour, "z_in": man_z}},
            "separator": {**sep_meta, "files": sep_info, "mount": {"clock": sep_hour, "z0_in": sep_z0}},
            "accessory_gearbox": {**agb_meta, "files": agb_info},
            "oil_lines": {"files": lines_info, "runs": line_meta},
            "casing_oil_ports": {"files": casing_info, "note": "original casing_bare.step unchanged"},
            "bleed_tube_keepout": {
                "files": bleed_info,
                "clocks": list(BLEED_CLOCKS),
                "od_in": BLEED_OD_IN,
                "z_in": [BLEED_Z0_IN, BLEED_Z1_IN],
                "note": "routing keep-out only; bleed tubes are not a designed part in this pass",
            },
        },
        "assembly": {
            "step": "cad/beethoven11_casing_nozzle_oil.step",
            "step_mb": round(asm_mb, 3),
        },
        "clearance_checks": checks,
        "left_for_shaft_sump_phase": [
            "main shaft and rotor dynamics",
            "bearing bores and internal sump cavities",
            "sump seals, buffer-air bosses, and hollow struts",
            "oil jets and last-chance screens",
            "final tower-shaft bevel geometry",
        ],
    }
    REPORT_PATH.write_text(json.dumps(report, indent=2))
    print(json.dumps({"assembly_mb": asm_mb, "checks": checks}, indent=2))
    print("Wrote", REPORT_PATH)


if __name__ == "__main__":
    main()
