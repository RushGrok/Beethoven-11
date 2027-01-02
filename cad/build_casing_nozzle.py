
# Beethoven 11 - full-size bare casing + completed variable C-D nozzle
# Reference: Beethoven No. 8 turbojet_complete_assembly_fixed.stl (read-only), rebuilt at J58 size.
import math, json
import cadquery as cq

IN = 25.4
def inch(x): return x * IN

# ---------------- envelope ----------------
ENGINE_LEN = inch(214.0)        # J58 length 17 ft 10 in, front flange face to nozzle exit
MAX_DIA    = inch(57.0)         # J58 diameter 4 ft 9 in = compressor casing OD
WALL       = inch(0.25)         # real-size casing wall
R_OUT_C    = MAX_DIA / 2        # 28.5 in
R_IN_C     = R_OUT_C - WALL     # 28.25 in

# No. 8 reference stations (mm), casing front face at Z = -20.2
N8_FRONT = -20.2
def n8(z): return z - N8_FRONT   # distance aft of casing front, mm

# axial layout (No. 8 distances, mm from casing front)
D_COMP_END   = n8(301.4)    # stage 5 end / combustor casing start (No. 8, 5 stages)
D_COMB_FUEL  = n8(355.0)
D_IGN_MAIN   = n8(351.5)
D_CUT        = n8(365.3)
D_AB_START   = n8(498.6)
D_SPRAY      = n8(505.0)
D_IGN_AB     = n8(530.0)
D_AB_END     = n8(825.0)    # nozzle mounting plane
D_NOZ_END    = n8(885.0)

# 9-stage compressor: keep No. 8 stage pitch, 5 -> 9 stages
stage_pitch = (n8(301.4) - n8(36.0)) / 5.0
COMP_EXTRA = 4 * stage_pitch

# nozzle sizing (max-area afterburning position)
# No. 8: AB throat R 78.0 on AB casing outer R 96.0 -> ratio 0.8125
R_AB_OUT = inch(27.5)                 # AB duct OD 55.0 in (No. 8 AB OD 192 / compressor OD 199 x 57)
R_AB_IN  = R_AB_OUT - inch(0.20)      # AB wall 0.20 in (No. 8 AB wall 4 mm vs 3.5 mm compressor, kept slightly thinner)
THR_RATIO = 78.0 / 96.0
R_THROAT = THR_RATIO * R_AB_OUT
AREA_RATIO = 1.70
R_EXIT = R_THROAT * math.sqrt(AREA_RATIO)
DIV_HALF_ANGLE = 12.0
L_DIV = (R_EXIT - R_THROAT) / math.tan(math.radians(DIV_HALF_ANGLE))
L_CONV = inch(60.0 / 192.0 * 55.0)    # No. 8 nozzle length 60 mm on 192 mm AB OD, same proportion
NOZ_LEN = L_CONV + L_DIV

CASING_LEN = ENGINE_LEN - NOZ_LEN     # front flange face to nozzle mounting flange face

# axial scale for the hot section (everything aft of compressor), compressor gets the 9-stage extra
hot_n8 = D_AB_END - D_COMP_END
hot_full = CASING_LEN - (D_COMP_END + COMP_EXTRA) * (CASING_LEN / (D_AB_END + COMP_EXTRA))
# simpler: scale = CASING_LEN / (D_AB_END + COMP_EXTRA); compressor stretched by COMP_EXTRA before scaling
S = CASING_LEN / (D_AB_END + COMP_EXTRA)
def Z(d_n8):
    """map a No. 8 distance-from-front (mm) to full-size z (mm); adds 4 stage pitches after the compressor"""
    d = d_n8 + (COMP_EXTRA if d_n8 > D_COMP_END else 0.0)
    if D_COMP_END < d_n8 <= D_COMP_END:
        pass
    return d * S
def Zc(d_n8, inside_compressor_fraction=None):
    return d_n8 * S

# compressor stations scale with S too, but the compressor is lengthened: points inside compressor
# are placed by stage. Use: z = d*S for d <= comp start; linear within compressor.
D_COMP_START = n8(36.0)
def Zmap(d):
    if d <= D_COMP_START:
        return d * S
    if d <= D_COMP_END:
        f = (d - D_COMP_START) / (D_COMP_END - D_COMP_START)
        return (D_COMP_START + f * (D_COMP_END - D_COMP_START + COMP_EXTRA)) * S
    return (d + COMP_EXTRA) * S

z_comp_end = Zmap(D_COMP_END)
z_ab_start = Zmap(D_AB_START)
z_noz = CASING_LEN

# ---------------- casing outer profile ----------------
# No. 8 outer radii (mm): compressor/combustor casing 99.5 from front to ~470,
# turbine rear transition down to 84.5 by ~500, outer ring ends 569.8;
# revised AB casing outer 96.0 from 498.6 to 825.
k = R_OUT_C / 99.5   # diameter proportion only used for SHAPE ratios of the outer line
prof_out = [
    (0.0,               99.5 * k),
    (Zmap(n8(470.0)),   99.5 * k),
    (z_ab_start,        84.5 * k),
    (z_ab_start + inch(1.5), R_AB_OUT),
    (z_noz,             R_AB_OUT),
]
# front flange (inlet / spike-inlet flange) and nozzle mounting flange: plain rings, no bolt holes
FL_T = inch(0.75)
FRONT_FL_RO = R_OUT_C + inch(1.75)
NOZ_FL_RO   = R_AB_OUT + inch(2.0)

def revolve_shell(outer, wall_func):
    pts_o = [(r, z) for z, r in outer]
    # inner line offset inward
    inner = []
    for z, r in outer:
        inner.append((r - wall_func(z), z))
    pts = [(r, z) for z, r in outer] + [(r, z) for r, z in reversed(inner)]
    wp = cq.Workplane("XZ").polyline(pts).close()
    return wp.revolve(360, (0, 0), (0, 1))

def wall_at(z):
    # 0.25 in over compressor/combustor/turbine, 0.20 in on AB duct
    if z < z_ab_start:
        return WALL
    if z > z_ab_start + inch(1.5):
        return inch(0.20)
    f = (z - z_ab_start) / inch(1.5)
    return WALL + f * (inch(0.20) - WALL)

casing = revolve_shell(prof_out, wall_at)

front_fl = (cq.Workplane("XY").circle(FRONT_FL_RO).circle(R_IN_C).extrude(FL_T))
casing = casing.union(front_fl)
noz_fl = (cq.Workplane("XY").workplane(offset=z_noz - FL_T).circle(NOZ_FL_RO).circle(R_AB_IN).extrude(FL_T))
casing = casing.union(noz_fl)

# ---------------- ports carried over from No. 8 ----------------
# radial proportion for hole diameters: No. 8 compressor OD 199 mm -> 57 in
kd = 57.0 / (199.0 / 25.4)   # full-size inches per No. 8 inch
def dia_from_n8(mm): return mm / 25.4 * kd

ports = []
def add_port(name, z, ang_deg, hole_d, boss_od, boss_h, r_surf):
    a = math.radians(ang_deg)
    nx, ny = math.cos(a), math.sin(a)
    # boss: cylinder from inside the wall to boss_h outside surface
    start = r_surf - inch(0.6)
    pl = cq.Plane(origin=(nx * start, ny * start, z), normal=(nx, ny, 0), xDir=(-ny, nx, 0))
    boss = cq.Workplane(pl).circle(boss_od / 2).extrude(inch(0.6) + boss_h)
    hole = cq.Workplane(pl).circle(hole_d / 2).extrude(inch(0.6) + boss_h + inch(0.1))
    # cut through wall: extend hole inward
    hole_in = cq.Workplane(cq.Plane(origin=(nx * (r_surf - inch(1.5)), ny * (r_surf - inch(1.5)), z), normal=(nx, ny, 0), xDir=(-ny, nx, 0))).circle(hole_d / 2).extrude(inch(1.5) + boss_h + inch(0.1))
    global casing
    casing = casing.union(boss).cut(hole_in)
    ports.append(dict(name=name, z_in=z / IN, angle=ang_deg, hole_d_in=hole_d / IN, boss_od_in=boss_od / IN))

def r_outer_at(z):
    for (z0, r0), (z1, r1) in zip(prof_out[:-1], prof_out[1:]):
        if z0 - 1e-6 <= z <= z1 + 1e-6:
            if z1 == z0: return r1
            return r0 + (r1 - r0) * (z - z0) / (z1 - z0)
    return prof_out[-1][1]

# (a) main combustor fuel: No. 8 has ONE side feed port at -157.5 deg, Z 355 (the 8 nozzles are on an internal ring)
z = Zmap(D_COMB_FUEL)
d = dia_from_n8(5.0)
add_port("main fuel side-feed", z, -157.5, inch(d), inch(d + 0.8), inch(0.35), r_outer_at(z))
# 90 deg opening where the peace-sign upper bar passes through the casing (support penetration, not fuel)
d90 = dia_from_n8(8.0)
add_port("peace-sign support penetration (90 deg)", z, 90.0, inch(d90), inch(d90 + 0.8), inch(0.25), r_outer_at(z))

# (b) 2 main combustor igniter ports, 150 and 330 deg, Z 351.5, 6.6 mm
z = Zmap(D_IGN_MAIN)
d = dia_from_n8(6.6)
for ang in (150.0, -30.0):
    add_port("main combustor igniter", z, ang, inch(d), inch(d + 0.9), inch(0.40), r_outer_at(z))

# (c) 12 AB spray-bar ports, every 30 deg starting at 0, Z 505, 3.4 mm
z = Zmap(D_SPRAY)
d = dia_from_n8(3.4)
for i in range(12):
    add_port("AB spray bar", z, 30.0 * i, inch(d), inch(d + 0.6), inch(0.30), r_outer_at(z))

# (d) 2 AB igniter ports, -30 and 150 deg, Z 530, 6.6 mm
z = Zmap(D_IGN_AB)
d = dia_from_n8(6.6)
for ang in (-30.0, 150.0):
    add_port("AB igniter", z, ang, inch(d), inch(d + 0.9), inch(0.40), r_outer_at(z))

cq.exporters.export(casing, "casing_bare.step")

# ---------------- nozzle ----------------
zn0 = z_noz                      # mounting flange front face
fl_t = inch(0.9)
noz_fl_ro = NOZ_FL_RO
mount = cq.Workplane("XY").workplane(offset=zn0).circle(noz_fl_ro).circle(R_AB_IN).extrude(fl_t)
# bolt holes on nozzle mounting flange (completing the mount) - 36 holes
bc_r = (noz_fl_ro + R_AB_OUT) / 2 + inch(0.2)
bolt_d = inch(0.5)
holes = []
for i in range(36):
    a = math.radians(i * 10.0)
    holes.append((bc_r * math.cos(a), bc_r * math.sin(a)))
mount = mount.faces(">Z").workplane().pushPoints(holes).hole(bolt_d)

z_hinge = zn0 + fl_t + inch(0.6)
z_throat = zn0 + L_CONV
z_exit = z_throat + L_DIV
PET_T = inch(0.30)
N = 14
pitch = 360.0 / N

def conical_sector(z_a, r_a, z_b, r_b, t, a0, a1):
    # shell between two radii, conical, angular sector a0..a1 (deg), built as revolve of quad then cut
    outer = [(r_a, z_a), (r_b, z_b)]
    # thickness measured radially
    pts = [(r_a, z_a), (r_b, z_b), (r_b - t, z_b), (r_a - t, z_a)]
    solid = cq.Workplane("XZ").polyline(pts).close().revolve(a1 - a0, (0, 0), (0, 1))
    solid = solid.rotate((0, 0, 0), (0, 0, 1), a0)
    return solid

# petal radii: hinge radius at casing inner line area, throat radius at throat
r_pet_hinge = R_AB_IN - inch(0.1)
petals = []
seals = []
lugs = []
pins = []
links_c = []
flaps = []
fseals = []
links_d = []

petal_span = pitch * 0.78
seal_span = pitch * 0.46

for i in range(N):
    c = i * pitch
    pet = conical_sector(z_hinge, r_pet_hinge, z_throat, R_THROAT + PET_T, PET_T, c - petal_span / 2, c + petal_span / 2)
    petals.append(pet)
    # seal between petal i and i+1, sitting just outside petals
    cs = c + pitch / 2
    seal = conical_sector(z_hinge + inch(0.3), r_pet_hinge + inch(0.12), z_throat - inch(0.2), R_THROAT + PET_T + inch(0.12), inch(0.12), cs - seal_span / 2, cs + seal_span / 2)
    seals.append(seal)
    # hinge lug on the mounting ring, outside
    a = math.radians(c)
    lug_w = inch(1.2)
    lug = cq.Workplane("XY").box(inch(2.2), lug_w, inch(2.4), centered=(False, True, False))
    lug = lug.translate((R_AB_OUT - inch(0.2), 0, z_hinge - inch(1.2)))
    lug = lug.rotate((0, 0, 0), (0, 0, 1), c)
    lugs.append(lug)
    # hinge pin tangential
    pin_len = inch(2.0)
    pin = cq.Workplane("YZ").circle(inch(0.30)).extrude(pin_len).translate((-pin_len / 2, 0, 0))
    # orient tangential: default along X; rotate about Z by c+90 so axis is tangential, placed at lug
    pin = pin.rotate((0, 0, 0), (0, 0, 1), 90)
    pin = pin.translate((R_AB_OUT + inch(1.0), 0, z_hinge))
    pin = pin.rotate((0, 0, 0), (0, 0, 1), c)
    pins.append(pin)
    # divergent flap hinged at throat, opening to exit at 12 deg
    flap = conical_sector(z_throat, R_THROAT + PET_T, z_exit, R_EXIT + PET_T, PET_T, c - petal_span / 2, c + petal_span / 2)
    flaps.append(flap)
    fseal = conical_sector(z_throat + inch(0.3), R_THROAT + PET_T + inch(0.12), z_exit, R_EXIT + PET_T + inch(0.12), inch(0.12), cs - seal_span / 2, cs + seal_span / 2)
    fseals.append(fseal)

# actuation ring: translates axially; at max-area position it sits aft. Links from ring to petals and to flaps.
ring_z = z_throat - inch(1.0)
ring_ri = R_AB_OUT + inch(3.2)
ring_ro = ring_ri + inch(0.6)
ring_w = inch(2.0)
act_ring = cq.Workplane("XY").workplane(offset=ring_z - ring_w / 2).circle(ring_ro).circle(ring_ri).extrude(ring_w)

def link(p0, p1, w, t):
    # rectangular link between two points in a radial plane, then rotate around Z
    (r0, z0), (r1, z1) = p0, p1
    dx, dz = r1 - r0, z1 - z0
    L = math.hypot(dx, dz)
    ux, uz = dx / L, dz / L
    nx, nz = -uz, ux
    hw = w / 2
    pts = [(r0 + nx * hw, z0 + nz * hw), (r1 + nx * hw, z1 + nz * hw), (r1 - nx * hw, z1 - nz * hw), (r0 - nx * hw, z0 - nz * hw)]
    b = cq.Workplane("XZ").polyline(pts).close().extrude(t).translate((0, t / 2, 0))
    return b

for i in range(N):
    c = i * pitch
    a = math.radians(c)
    # convergent link: from ring to petal outer surface about 60% along petal
    zp = z_hinge + 0.6 * (z_throat - z_hinge)
    rp = r_pet_hinge + 0.6 * (R_THROAT + PET_T - r_pet_hinge)
    lk = link((ring_ri + inch(0.1), ring_z), (rp + inch(0.05), zp), inch(0.8), inch(0.35))
    links_c.append(lk.rotate((0, 0, 0), (0, 0, 1), c))
    # divergent link: from ring to flap about mid length
    zf = z_throat + 0.5 * L_DIV
    rf = (R_THROAT + PET_T) + 0.5 * (R_EXIT - R_THROAT)
    lk2 = link((ring_ri + inch(0.1), ring_z), (rf + inch(0.05), zf), inch(0.8), inch(0.35))
    links_d.append(lk2.rotate((0, 0, 0), (0, 0, 1), c + pitch / 2))

asm = cq.Assembly(name="nozzle_cd")
asm.add(mount, name="mounting_flange")
for i, p in enumerate(petals): asm.add(p, name=f"convergent_petal_{i+1:02d}")
for i, p in enumerate(seals): asm.add(p, name=f"convergent_seal_{i+1:02d}")
for i, p in enumerate(lugs): asm.add(p, name=f"hinge_lug_{i+1:02d}")
for i, p in enumerate(pins): asm.add(p, name=f"hinge_pin_{i+1:02d}")
for i, p in enumerate(flaps): asm.add(p, name=f"divergent_flap_{i+1:02d}")
for i, p in enumerate(fseals): asm.add(p, name=f"divergent_seal_{i+1:02d}")
asm.add(act_ring, name="actuation_ring")
for i, p in enumerate(links_c): asm.add(p, name=f"throat_link_{i+1:02d}")
for i, p in enumerate(links_d): asm.add(p, name=f"exit_link_{i+1:02d}")
asm.save("nozzle_cd.step")

report = dict(
    S=S, COMP_EXTRA_mm=COMP_EXTRA, stage_pitch_n8=stage_pitch,
    casing_len_in=CASING_LEN / IN, nozzle_len_in=NOZ_LEN / IN, conv_len_in=L_CONV / IN, div_len_in=L_DIV / IN,
    throat_dia_in=2 * R_THROAT / IN, exit_dia_in=2 * R_EXIT / IN,
    z_comp_end_in=z_comp_end / IN, z_ab_start_in=z_ab_start / IN,
    front_fl_od_in=2 * FRONT_FL_RO / IN, noz_fl_od_in=2 * NOZ_FL_RO / IN,
    ports=ports,
    nozzle_z_exit_in=z_exit / IN,
)
json.dump(report, open("build_report.json", "w"), indent=1)
print(json.dumps({k: v for k, v in report.items() if k != "ports"}, indent=1))
for p in ports:
    print(p)
