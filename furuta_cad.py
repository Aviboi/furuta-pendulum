"""Desk Furuta pendulum, v4 build model (mm).  Z up = motor axis, arm along +x, pendulum hangs down (-z).
Run:  python furuta_cad.py   (needs cadquery)  ->  furuta_assembly.step, parts/<name>.step, parts/<name>.stl
Source tags:  DATASHEET = vendor page/datasheet;  COMMUNITY = SimpleFOC GM4108 bracket STEP (csunwc/simpleFOC-test);
              ASSUMED = not published, measure on arrival and edit the number below.
"""
import math, os
import cadquery as cq

# ---------------- motor: iPower GM4108H-120T with AS5048A (iFlight 'encoder' version) ----------------
mot_r, mot_h, mot_bore = 23.5, 32.3, 8.0      # DATASHEET: OD 47, height 32.3 incl. encoder housing, hollow shaft ID 8
mot_bc = 38.0                                 # COMMUNITY: 4 slots on r=19.1 at 0/90/180/270 deg; forum: 27 mm square = 38.2 BC
stator_hole_r, stator_hole_depth = 1.5, 5.0   # ASSUMED: M3 tapped, depth
rotor_hole_cc = 12.0                          # DATASHEET (RobotShop): top mounting holes 12 mm c-c; M2 and axis=y ASSUMED
# ---------------- structure ----------------
disc_r, disc_h = 60.0, 8.0
ped_ro, ped_ri, ped_h, ped_top = 36.0, 33.0, 45.0, 5.0
ped_relief_r = 12.0                           # v4: cable relief hole in the top plate (was r=7); motor lead exit not published
plate_t, axis_dz, L, Lp = 4.0, 13.0, 62.0, 85.0
rod_d, spindle_d = 5.0, 3.0
# ---------------- MT6701 module (ASSUMED 20x20x1.6, chip face towards magnet) ----------------
pcb_x, pcb_size, pcb_t = 32.0, 20.0, 1.6
# ---------------- boards ----------------
esp_l, esp_w = 54.4, 27.9                     # DATASHEET: ESP32-DevKitC-32E
drv_l, drv_w, drv_t = 26.0, 20.0, 1.6         # DATASHEET: SimpleFOCMini v1.1 (components modelled as envelopes)

z_ped = disc_h
z_mot = z_ped + ped_h
z_arm = z_mot + mot_h
zs = z_arm + axis_dz                          # pendulum hinge height
z_drv_top = z_mot - 9.0
z_drv_bot = z_drv_top - drv_t
z_esp = z_ped + 11.0                          # v4: ESP32 PCB underside; the headers hang 8.5 mm below it (was +8, pins collided with the old rails)

def cyl_z(r, h, z0, x=0, y=0):
    return cq.Workplane("XY").center(x, y).circle(r).extrude(h).translate((0, 0, z0))
def cyl_x(r, x0, x1, z=None):
    z = zs if z is None else z
    return cq.Workplane("YZ", origin=(x0, 0, 0)).center(0, z).circle(r).extrude(x1 - x0)
def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))
def screw(x, y, z_under_head, length, d, hd, hh, up=True):
    if up:
        return cyl_z(d/2, length, z_under_head, x, y).union(cyl_z(hd/2, hh, z_under_head - hh, x, y))
    return cyl_z(d/2, length, z_under_head - length, x, y).union(cyl_z(hd/2, hh, z_under_head, x, y))
def bearing_x(x0, w=4.0):                      # 623ZZ: 3 x 10 x 4, rings + shields as one solid (balls omitted)
    inner = cyl_x(2.65, x0, x0 + w).cut(cyl_x(1.5, x0 - 1, x0 + w + 1))
    outer = cyl_x(5.0, x0, x0 + w).cut(cyl_x(4.1, x0 - 1, x0 + w + 1))
    sh = lambda a: cyl_x(4.6, x0 + a, x0 + a + 0.3).cut(cyl_x(2.5, x0 + a - 1, x0 + a + 2))
    return inner.union(outer).union(sh(0.1)).union(sh(w - 0.4))

mot_xy = [(mot_bc/2, 0), (-mot_bc/2, 0), (0, mot_bc/2), (0, -mot_bc/2)]
boss_xy = [(29.5*math.cos(math.radians(a)), 29.5*math.sin(math.radians(a))) for a in (90, 225, 315)]

# ---------------- base disc (6061 Al, lathe + mill; or laser-cut acrylic from base_disc.dxf) ----------------
disc = cyl_z(disc_r, disc_h, 0)
for x, y in boss_xy:
    disc = disc.cut(cyl_z(1.7, disc_h, 0, x, y)).cut(cyl_z(3.1, 3.2, 0, x, y))

# ---------------- pedestal (3D print) ----------------
ped = cyl_z(ped_ro, ped_h, z_ped).cut(cyl_z(ped_ri, ped_h - ped_top, z_ped))
ped = ped.cut(cyl_z(ped_relief_r, ped_top, z_mot - ped_top))
for x, y in mot_xy:
    ped = ped.cut(cyl_z(1.7, ped_top, z_mot - ped_top, x, y))
for x, y in boss_xy:
    ped = ped.union(cyl_z(4.0, 8.0, z_ped, x, y)).cut(cyl_z(2.0, 8.0, z_ped, x, y))
for sx in (-1, 1):                              # four posts hang the SimpleFOCMini under the top plate
    for sy in (-1, 1):
        ex = lambda a, b: (min(sx*a, sx*b), max(sx*a, sx*b))
        ey = lambda a, b: (min(sy*a, sy*b), max(sy*a, sy*b))
        post = box(*ex(13, 16), *ey(10, 13), z_drv_bot - 1.2, z_mot - ped_top)
        lip = box(*ex(11.8, 16), *ey(8.8, 13), z_drv_bot - 1.2, z_drv_bot)
        ped = ped.union(post).union(lip)
ped = ped.intersect(cyl_z(ped_ro, ped_h, z_ped).union(cyl_z(ped_ri, ped_h, z_ped)))
ped = ped.cut(box(-ped_ro - 1, -ped_ri + 4, -6, 6, z_ped + 9, z_ped + 19))           # USB slot
ped = ped.cut(cyl_x(4.2, 29.0, ped_ro + 1, z_ped + 12))                               # DC jack hole

cradle = box(-29, 29, -16.5, 16.5, z_ped, z_ped + 2).intersect(cyl_z(32.5, 2, z_ped))
for sy in (-1, 1):                                                                    # v4 cradle: two support rails under the PCB, between the header rows
    cradle = cradle.union(box(-26, 26, min(sy*6.5, sy*8.5), max(sy*6.5, sy*8.5), z_ped + 2, z_esp))
    for sx in (-1, 1):                                                                # side guides outside the PCB edge (0.35 mm clearance)
        cradle = cradle.union(box(min(sx*17, sx*22), max(sx*17, sx*22), min(sy*14.3, sy*16.0), max(sy*14.3, sy*16.0), z_ped + 2, z_esp + 1.6))
    cradle = cradle.union(box(27.4, 29.0, min(sy*0, sy*10), max(sy*0, sy*10), z_ped + 2, z_esp + 1.6))       # antenna-end stop
    cradle = cradle.union(box(-29.0, -27.4, min(sy*5.5, sy*12), max(sy*5.5, sy*12), z_ped + 2, z_esp + 1.6))   # USB-end stops, clear of the connector

# ---------------- electronics (envelopes with real outline dimensions) ----------------
hx = esp_l/2
esp = box(-hx, hx, -esp_w/2, esp_w/2, z_esp, z_esp + 1.6)
esp = esp.union(box(1.7, hx, -9, 9, z_esp + 1.6, z_esp + 4.7))                       # WROOM-32E module 18 x 25.5 x 3.1
for sy in (-1, 1):                                                                    # v4: header bodies and pins are BELOW the PCB (DevKitC pins point down)
    esp = esp.union(box(-24.13, 24.13, min(sy*11.43, sy*13.97), max(sy*11.43, sy*13.97), z_esp - 2.5, z_esp))
    esp = esp.union(box(-24.13, 24.13, min(sy*12.38, sy*13.02), max(sy*12.38, sy*13.02), z_esp - 8.5, z_esp - 2.5))
esp = esp.union(box(-hx - 1.2, -23.0, -3.75, 3.75, z_esp + 1.6, z_esp + 4.1))         # micro-USB
drv = box(-drv_l/2, drv_l/2, -drv_w/2, drv_w/2, z_drv_bot, z_drv_top)
drv = drv.union(box(-5, 5, -3.2, 3.2, z_drv_bot - 1.2, z_drv_bot))                   # DRV8313
drv = drv.union(box(7, 11, -4, 4, z_drv_bot - 2.0, z_drv_bot)).union(box(-11, -7, -4, 4, z_drv_bot - 2.0, z_drv_bot))
dc_jack = cyl_x(3.9, 29.5, ped_ro + 1.5, z_ped + 12).union(cyl_x(5.5, ped_ro, ped_ro + 1.5, z_ped + 12))

# ---------------- motor, slip ring ----------------
stator = cyl_z(mot_r, 11.0, z_mot).cut(cyl_z(mot_bore/2, 11.0, z_mot))
for x, y in mot_xy:
    stator = stator.cut(cyl_z(stator_hole_r, stator_hole_depth, z_mot, x, y))
rotor = cyl_z(mot_r, mot_h - 12.0, z_mot + 12.0).cut(cyl_z(mot_bore/2, mot_h, z_mot))
for s in (-1, 1):
    rotor = rotor.cut(cyl_z(1.0, 5, z_arm - 5, 0, s*rotor_hole_cc/2))
slip_ring = cyl_z(3.95, 25.0, z_arm - 25.5)                                           # DATASHEET: OD 7.9 x 25, 8 wires; v4: top end 0.5 mm below the rotor face so it cannot rub the arm

# ---------------- arm (one 3D print) + encoder cover ----------------
plate = cyl_z(mot_r, plate_t, z_arm).union(
    cq.Workplane("XY").polyline([(0, mot_r), (54, 9), (54, -9), (0, -mot_r)]).close()
    .extrude(plate_t).translate((0, 0, z_arm)))
arm = plate.union(box(40, 54, -8, 8, z_arm + plate_t, zs + 8))
arm_hole_r = 3.0                                                          # v4: wire exit only (was r=4.25, left a 0.65 mm web to the M2 holes)
arm = arm.cut(cyl_z(arm_hole_r, plate_t, z_arm))
for s in (-1, 1):
    arm = arm.cut(cyl_z(1.1, plate_t, z_arm, 0, s*rotor_hole_cc/2))
arm = arm.cut(box(0, pcb_x, -2, 2, z_arm + plate_t - 2, z_arm + plate_t))
arm = arm.cut(box(pcb_x - 0.1, pcb_x + pcb_t + 0.1, -pcb_size/2 - 0.1, pcb_size/2 + 0.1, zs - pcb_size/2 - 0.1, z_arm + plate_t))
arm = arm.cut(cyl_x(5.0, 40, 44)).cut(cyl_x(5.0, 50, 54)).cut(cyl_x(3.5, 44, 50))
cover = box(28.5, 39.8, -13, 13, z_arm + plate_t, zs + 13)
cover = cover.cut(box(30.0, 38.3, -11.5, 11.5, z_arm + plate_t, zs + 11.5)).cut(cyl_x(4.0, 38.0, 40.0))
# v4: clamp ribs hold the MT6701 board (0.1 mm clearance each face); rib A is split at y=+-2.5 for the wire exit, rib B stays clear of the chip (y +-2.5, z +-2)
for sy in (-1, 1):
    cover = cover.union(box(pcb_x - 2.0, pcb_x - 0.1, min(sy*2.5, sy*9.5), max(sy*2.5, sy*9.5), z_arm + plate_t, zs + 9.5))
    cover = cover.union(box(pcb_x + pcb_t + 0.1, pcb_x + pcb_t + 2.3, min(sy*4.0, sy*9.5), max(sy*4.0, sy*9.5), z_arm + plate_t, zs + 9.5))
enc_pcb = box(pcb_x, pcb_x + pcb_t, -pcb_size/2, pcb_size/2, zs - pcb_size/2, zs + pcb_size/2)
enc_pcb = enc_pcb.union(box(pcb_x + pcb_t, pcb_x + pcb_t + 1.75, -2.5, 2.5, zs - 2, zs + 2))

# ---------------- pendulum ----------------
magnet = cyl_x(3.0, 36.35, 38.85)                                                     # DATASHEET: 6 x 2.5 diametric (Radial Magnets 9042)
spindle = cyl_x(spindle_d/2, 38.85, L - 2.5)                                          # turned: 3 mm drill rod
hub = box(55, L + 5, -5, 5, zs - 6, zs + 6).union(cyl_x(2.5, 54, 55)).cut(cyl_x(spindle_d/2, 54, L - 2.5))
hub = hub.cut(cyl_z(rod_d/2, 10.5, zs - 6, L, 0)).cut(cyl_z(0.8, 6.0, zs, 57.25, 0)).cut(cyl_x(0.8, L + 2.5, L + 5, zs - 2))
rod = cyl_z(rod_d/2, Lp + 4.5, zs - Lp, L, 0)

# ---------------- fasteners ----------------
motor_screws = None
for x, y in mot_xy:                                      # M3x10 socket head from below the pedestal top plate
    s = screw(x, y, z_mot - ped_top, 10, 3.0, 5.5, 3.0, up=True)
    motor_screws = s if motor_screws is None else motor_screws.union(s)
base_screws = None
for x, y in boss_xy:                                     # M3x10 from under the disc into the heat-set insert
    s = screw(x, y, 3.2, 10, 3.0, 5.5, 3.0, up=True)
    base_screws = s if base_screws is None else base_screws.union(s)
inserts = None
for x, y in boss_xy:                                     # M3 heat-set insert, 5.7 long
    t = cyl_z(2.0, 5.7, z_ped, x, y).cut(cyl_z(1.5, 5.7, z_ped, x, y))
    inserts = t if inserts is None else inserts.union(t)
arm_screws = None
for s_ in (-1, 1):                                       # M2x8 through the arm plate into the rotor
    s = screw(0, s_*rotor_hole_cc/2, z_arm + plate_t, 8, 2.0, 3.8, 2.0, up=False)
    arm_screws = s if arm_screws is None else arm_screws.union(s)

# name -> (shape, group, material, density g/cm3 or None, mass_g or None, rgb)
PARTS = {
 "base_disc":    (disc,    "base", "6061 Al",          2.70, None, (0.75, 0.75, 0.78)),
 "pedestal":     (ped,     "base", "PLA",              1.24, None, (0.25, 0.45, 0.80)),
 "cradle":       (cradle,  "base", "PLA",              1.24, None, (0.25, 0.45, 0.80)),
 "esp32":        (esp,     "base", "ESP32-DevKitC-32E", None, 9.6, (0.10, 0.45, 0.20)),
 "driver":       (drv,     "base", "SimpleFOCMini",     None, 3.0, (0.55, 0.10, 0.10)),
 "dc_jack":      (dc_jack, "base", "panel DC jack",     None, 3.0, (0.15, 0.15, 0.15)),
 "motor_stator": (stator,  "base", "GM4108H stator",    None, 82.0, (0.30, 0.30, 0.32)),
 "slip_ring":    (slip_ring, "base", "7.9 mm slip ring", None, 4.3, (0.80, 0.65, 0.20)),
 "motor_screws": (motor_screws, "base", "steel",        7.85, None, (0.5, 0.5, 0.5)),
 "base_screws":  (base_screws, "base", "steel",         7.85, None, (0.5, 0.5, 0.5)),
 "inserts":      (inserts, "base", "brass",             8.50, None, (0.8, 0.6, 0.2)),
 "motor_rotor":  (rotor,   "arm",  "GM4108H rotor",     None, 55.0, (0.20, 0.20, 0.22)),
 "arm":          (arm,     "arm",  "PLA",               1.24, None, (0.90, 0.45, 0.10)),
 "encoder_cover":(cover,   "arm",  "PLA",               1.24, None, (0.90, 0.45, 0.10)),
 "encoder_pcb":  (enc_pcb, "arm",  "MT6701 module",     1.90, None, (0.10, 0.50, 0.25)),
 "bearing_in":   (bearing_x(40), "arm", "623ZZ",        None, 1.66, (0.7, 0.7, 0.75)),
 "bearing_out":  (bearing_x(50), "arm", "623ZZ",        None, 1.66, (0.7, 0.7, 0.75)),
 "arm_screws":   (arm_screws, "arm", "steel",           7.85, None, (0.5, 0.5, 0.5)),
 "magnet":       (magnet,  "pend", "N35 NdFeB",         7.50, None, (0.4, 0.4, 0.45)),
 "spindle":      (spindle, "pend", "304 stainless",     7.93, None, (0.7, 0.7, 0.72)),
 "hub":          (hub,     "pend", "6061 Al",           2.70, None, (0.75, 0.75, 0.78)),
 "rod":          (rod,     "pend", "steel / CF rod",    7.85, None, (0.85, 0.85, 0.2)),
}

def assembly():
    a = cq.Assembly(name="furuta")
    for n, (s, g, m, d, ms, c) in PARTS.items():
        a.add(s, name=n, color=cq.Color(*c))
    return a

def export_all(outdir="."):
    os.makedirs(os.path.join(outdir, "parts"), exist_ok=True)
    for n, (s, *_r) in PARTS.items():
        cq.exporters.export(s, os.path.join(outdir, "parts", n + ".step"))
        cq.exporters.export(s, os.path.join(outdir, "parts", n + ".stl"), tolerance=0.02, angularTolerance=0.1)
    assembly().export(os.path.join(outdir, "furuta_assembly.step"))

if __name__ == "__main__":
    export_all()
