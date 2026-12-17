"""Generate the Furuta pendulum drawing set (DXF + DWG R2000) from the parametric CadQuery model (design v4).
Run via build_drawings(). Parts come from furuta_cad.PARTS (mm)."""
import math, os, glob, subprocess, runpy, sys
import numpy as np
import cadquery as cq
sys.path.insert(0, os.getcwd())
import drawlib
from drawlib import Sheet, View, TXT

ns = runpy.run_path("furuta_cad.py", run_name="furuta_cad")
PARTS = ns["PARTS"]
zs, z_arm, z_ped, z_mot = ns["zs"], ns["z_arm"], ns["z_ped"], ns["z_mot"]
SH = {n: PARTS[n][0].val() for n in PARTS}
DENS = {n: PARTS[n] for n in PARTS}


def mass_g(n):
    sh, g, m, d, ms, c = PARTS[n]
    return ms if ms else sh.val().Volume() * d / 1000.0


def fmt(x, nd=2):
    s = ("%." + str(nd) + "f") % x
    s = s.rstrip("0").rstrip(".") if "." in s else s
    return s


# ---------------------------------------------------------------- sections
def section_solid(shape, axis, val, keep):
    """Remove the half on the camera side of an axis-aligned plane. keep='gt' keeps coord>=val, 'lt' keeps coord<=val.
    Returns (kept_shape, [cut faces])."""
    big = 1000.0
    lo = [-big, -big, -big]; ext = [2 * big] * 3
    i = "xyz".index(axis)
    if keep == "gt":
        lo[i] = val - big; ext[i] = big
    else:
        lo[i] = val; ext[i] = big
    cutter = cq.Solid.makeBox(ext[0], ext[1], ext[2], cq.Vector(*lo))
    kept = shape.cut(cutter)
    faces = []
    for f in kept.Faces():
        if f.geomType() != "PLANE":
            continue
        bb = f.BoundingBox()
        lo_, hi_ = [(bb.xmin, bb.xmax), (bb.ymin, bb.ymax), (bb.zmin, bb.zmax)][i]
        if hi_ - lo_ < 1e-4 and abs(lo_ - val) < 1e-4:
            faces.append(f)
    return kept, faces


def hatch(S, V, faces, spacing=1.8, ang=45.0):
    tri = []
    for f in faces:
        vs, ts = f.tessellate(0.03, 0.15)
        P = [np.array(V.pt((v.x, v.y, v.z))) for v in vs]
        for t in ts:
            tri.append((P[t[0]], P[t[1]], P[t[2]]))
    if not tri:
        return
    a = math.radians(ang)
    d = np.array([math.cos(a), math.sin(a)]); nn = np.array([-d[1], d[0]])
    A = np.array([[p for p in t] for t in tri])           # (n,3,2)
    D = A @ nn                                              # (n,3)
    cmin, cmax = D.min(), D.max()
    c = math.ceil(cmin / spacing) * spacing + spacing * 0.37
    while c < cmax:
        iv = []
        Dc = D - c
        for k in range(len(tri)):
            dd = Dc[k]
            if dd.min() > 0 or dd.max() < 0:
                continue
            pts = []
            for i0, i1 in ((0, 1), (1, 2), (2, 0)):
                dp, dq = dd[i0], dd[i1]
                if (dp < 0) != (dq < 0):
                    t = dp / (dp - dq)
                    pts.append((A[k, i0] + t * (A[k, i1] - A[k, i0])) @ d)
            if len(pts) == 2:
                iv.append((min(pts), max(pts)))
        iv.sort()
        cur = None
        for lo, hi in iv:
            if cur is None:
                cur = [lo, hi]
            elif lo <= cur[1] + 1e-6:
                cur[1] = max(cur[1], hi)
            else:
                S.line(c * nn + cur[0] * d, c * nn + cur[1] * d, "HATCH"); cur = [lo, hi]
        if cur:
            S.line(c * nn + cur[0] * d, c * nn + cur[1] * d, "HATCH")
        c += spacing


def draw_section(S, shape, V, axis, val, keep, spacing=1.8, ang=45.0, skip=None):
    kept, faces = section_solid(shape, axis, val, keep)
    S.draw_shape(kept, V, hidden=False, skip=skip)
    hatch(S, V, faces, spacing, ang)
    return kept


# ---------------------------------------------------------------- small helpers
def dh(S, V, p, q, off, txt, side=1):
    return S.dim_lin(V.pt(p), V.pt(q), off, txt, "h", side)


def dv(S, V, p, q, off, txt, side=1):
    return S.dim_lin(V.pt(p), V.pt(q), off, txt, "v", side)


def ldr(S, V, p, lab_off, lines, ang_pt=None):
    tip = np.array(V.pt(p), float)
    lab = tip + np.array(lab_off, float)
    S.leader(tip, lab, lines)


def dim_ang(S, c, r, a0, a1, text):
    c = np.array(c, float)
    S.arc(c, r, math.radians(a0), math.radians(a1), "DIM")
    for a, sgn in ((a0, -1), (a1, 1)):
        ar = math.radians(a)
        P = c + r * np.array([math.cos(ar), math.sin(ar)])
        t = np.array([-math.sin(ar), math.cos(ar)]) * sgn
        S.arrow(P, t)
    am = math.radians((a0 + a1) / 2)
    S.text(text, c + (r + 4) * np.array([math.cos(am), math.sin(am)]), align="MC")



def keynotes(S, x, y, items, h=2.8, gap=5.4, title="KEYED NOTES"):
    S.text(title, (x, y), h=3.2)
    for i, (k, t) in enumerate(items):
        yy = y - 7.5 - i * gap
        S.balloon((x + 3, yy), k, None, r=2.7)
        S.text(t, (x + 9, yy), h=h)
    return y - 7.5 - len(items) * gap


def key(S, V, p, pos, n):
    S.balloon(pos, n, V.pt(p), r=3.0)


def boxlines(S, x0, y0, x1, y1, layer="OUTLINE"):
    S.rect(x0, y0, x1, y1, layer)


def meta_for(n, title, dwg_no, scale, sheet="1 of 1", finish="", notes=None, material=None, mass=True):
    mat = material or PARTS[n][2]
    m = "%.1f g" % mass_g(n) if (mass and n in PARTS) else "-"
    return dict(title=title, dwg_no=dwg_no, material=mat, finish=finish, mass=m, scale=scale, sheet=sheet,
                notes=notes or [])


STD_NOTES_M = ["1. ALL DIMENSIONS IN mm. THIRD-ANGLE PROJECTION.",
               "2. GENERAL TOLERANCES ISO 2768-mK UNLESS STATED.",
               "3. BREAK ALL SHARP EDGES 0.2 MAX. DEBURR.",
               "4. DO NOT SCALE THE DRAWING."]
STD_NOTES_P = ["1. ALL DIMENSIONS IN mm. THIRD-ANGLE PROJECTION.",
               "2. 3D-PRINTED PART, FDM. GENERAL TOLERANCE +/-0.2 (ISO 2768-c).",
               "3. 0.2 mm LAYER, 0.4 mm NOZZLE, 4 WALLS, 40 % GYROID INFILL.",
               "4. DO NOT SCALE THE DRAWING."]


def add_view_title(S, p, text, scale):
    S.text(text, p, h=4.0, align="MC")
    S.text("SCALE " + scale, (p[0], p[1] - 5), h=2.8, align="MC")


# ================================================================= SHEET: base disc
def sheet_base_disc():
    n = "base_disc"; S = Sheet(); sh = SH[n]
    S.frame(meta_for(n, "BASE DISC", "FUR-100", "1:1", finish="Turn/mill, clear anodise or bare",
                     notes=STD_NOTES_M + ["5. COUNTERBORES ON THE BOTTOM FACE (z=0)."]))
    c = (95.0, 175.0); V = View("top", 1.0, (0, 0, 0), c)
    S.draw_shape(sh, V)
    S.center_mark(c, 64); S.circle(c, 29.5, "CENTER")
    holes = [(0, 29.5), (-20.86, -20.86), (20.86, -20.86)]
    for (x, y) in holes:
        S.center_mark(V.pt((x, y, 0)), 5.5)
    for a in (90, 225, 315):
        ar = math.radians(a); S.line(c, (c[0] + 40 * math.cos(ar), c[1] + 40 * math.sin(ar)), "CENTER")
    dim_ang(S, c, 38, 90, 225, "135")
    dim_ang(S, c, 38, 225, 315, "90")
    dh(S, V, (-60, -60, 0), (60, -60, 0), 12, "Ø120 h11".replace(" h11", ""), side=-1)
    dv(S, V, (0, 0, 0), (0, 29.5, 0), 16, "29.5", side=1)
    ldr(S, V, (0, 29.5 + 3.1 * math.sin(math.radians(60)), 0), (28, 24), ["3x Ø3.4 THRU", "CBORE Ø6.2 x 3.2 DEEP", "(BOTTOM FACE)"])
    S.text("Ø59 BC", (c[0] + 26, c[1] - 6), h=3.0)
    add_view_title(S, (c[0], 92), "TOP VIEW", "1:1")
    S.line((c[0], c[1] - 66), (c[0], c[1] + 66), "CUTLINE")
    S.cut_marks((c[0], c[1] - 66), (c[0], c[1] + 66), "A", (-1, 0))
    # section A-A (x=0, viewed from +x side keeps x<=0): camera 'right'
    Vs = View("right", 1.0, (0, 0, 0), (270.0, 225.0))
    draw_section(S, sh, Vs, "x", 0.0, "lt")
    S.center_mark(Vs.pt((0, 0, 4)), 0.001) if False else None
    S.line(Vs.pt((0, 0, -3)), Vs.pt((0, 0, 11)), "CENTER")
    dh(S, Vs, (0, -60, 8), (0, 60, 8), 14, "Ø120", side=1)
    dv(S, Vs, (0, 60, 0), (0, 60, 8), 10, "8", side=1)
    add_view_title(S, (270, 250), "SECTION A-A", "1:1")
    # detail B around hole at y=29.5 (5:1): partial solid
    clip = cq.Solid.makeBox(40, 40, 20, cq.Vector(-20, 10, -5))     # y 10..50 region (x -20..20)
    cut_win = (23.0, 36.0)
    part = sh.intersect(cq.Solid.makeBox(16, 20, 20, cq.Vector(-8, 21.0, -5)))
    Vd = View("right", 6.0, (0, 29.5, 0), (270.0, 135.0))
    skip = lambda e: (abs(e.startPoint().x - 21.0) < 1e-3 and abs(e.endPoint().x - 21.0) < 1e-3) or \
                     (abs(e.startPoint().x - 41.0) < 1e-3 and abs(e.endPoint().x - 41.0) < 1e-3)
    kept, faces = section_solid(part, "x", 0.0, "lt")
    S.draw_shape(kept, Vd, hidden=False, skip=skip)
    hatch(S, Vd, faces, 1.8)
    S.line(Vd.pt((0, 29.5, -1.2)), Vd.pt((0, 29.5, 9.5)), "CENTER")
    dv(S, Vd, (0, 29.5 + 3.1, 3.2), (0, 29.5 + 3.1, 0), 10, "3.2", side=1)
    dv(S, Vd, (0, 29.5 + 3.1, 8), (0, 29.5 + 3.1, 0), 24, "8", side=1)
    dh(S, Vd, (0, 29.5 - 3.1, 0), (0, 29.5 + 3.1, 0), 8, "Ø6.2", side=-1)
    dh(S, Vd, (0, 29.5 - 1.7, 8), (0, 29.5 + 1.7, 8), 8, "Ø3.4", side=1)
    add_view_title(S, (270, 92), "DETAIL B (SECTION A-A)", "6:1")
    S.text("B", (c[0] + 0, c[1] + 29.5 + 12), h=3.0, align="MC", layer="TEXT") if False else None
    S.circle(V.pt((0, 29.5, 0)), 7.5, "CUTLINE"); S.text("B", (V.pt((0, 29.5, 0))[0] - 11, V.pt((0, 29.5, 0))[1] + 9), h=4)
    S.fcf((40, 40), "flat", "0.05")
    S.text("TOP FACE (z=8)", (62, 40), h=2.6, align="ML")
    return S


# ================================================================= SHEET: spindle
def sheet_spindle():
    n = "spindle"; S = Sheet(); sh = SH[n]
    S.frame(meta_for(n, "SPINDLE", "FUR-300", "10:1", finish="Ground / turned, Ra 0.8",
                     notes=STD_NOTES_M + ["5. MATERIAL 304 (NON-MAGNETIC) - DO NOT SUBSTITUTE STEEL.", "6. MAGNET Ø6 x 2.5 BONDED TO LEFT END FACE (CA / EPOXY)."]))
    V = View("front", 10.0, (38.85, 0, 98.3), (45.0, 190.0))
    S.draw_shape(sh, V, hidden=False)
    L = 59.5 - 38.85
    S.line(V.pt((38.85 - 1, 0, 98.3)), V.pt((59.5 + 1, 0, 98.3)), "CENTER")
    dh(S, V, (38.85, 0, 96.8), (59.5, 0, 96.8), 14, fmt(L) + " +/-0.1", side=-1)
    dv(S, V, (59.5, 0, 96.8), (59.5, 0, 99.8), 14, "Ø3 h6", side=1)
    ldr(S, V, (50.0, 0, 99.8), (10, 22), ["SURFACE Ra 0.8", "SLIDING FIT IN 623 BORE"])
    S.text("MAGNET END FACE (LEFT): FLAT, SQUARE TO AXIS WITHIN 0.02", (45, 150), h=3.0)
    S.text("(Ø3 SURFACE TO ITSELF - NO FEATURE IS A DATUM AXIS HERE)", (88, 120), h=2.6) if False else None
    add_view_title(S, (150, 225), "SIDE VIEW", "10:1")
    Ve = View("right", 10.0, (0, 0, 98.3), (270.0, 190.0))
    S.draw_shape(sh, Ve, hidden=False)
    S.center_mark(Ve.pt((0, 0, 98.3)), 2.5 * 1.0 * 3.2)
    S.leader(np.array(Ve.pt((0, 1.06, 98.3 + 1.06))), np.array([300.0, 210.0]), ["Ø3 h6"])
    add_view_title(S, (270, 225), "END VIEW", "10:1")
    return S


# ================================================================= SHEET: rod
def sheet_rod():
    n = "rod"; S = Sheet(); sh = SH[n]
    S.frame(meta_for(n, "PENDULUM ROD", "FUR-320", "3:1", finish="As supplied, deburr",
                     notes=STD_NOTES_M + ["5. CUT FROM Ø5 DRILL ROD / SILVER STEEL (OR Ø5 CARBON ROD).", "6. CUT ENDS SQUARE, BREAK EDGES 0.3 x 45."]))
    s = 3.0; L = 89.5; x0, y0 = 45.0, 190.0
    S.rect(x0, y0 - 2.5 * s, x0 + L * s, y0 + 2.5 * s)
    S.line((x0 + 0.3 * s, y0 - 2.5 * s), (x0 + 0.3 * s, y0 + 2.5 * s)); S.line((x0 + (L - 0.3) * s, y0 - 2.5 * s), (x0 + (L - 0.3) * s, y0 + 2.5 * s))
    S.line((x0 - 6, y0), (x0 + L * s + 6, y0), "CENTER")
    S.dim_lin((x0, y0 - 2.5 * s), (x0 + L * s, y0 - 2.5 * s), 14, "89.5 +/-0.2", "h", -1)
    S.dim_lin((x0 + L * s, y0 - 2.5 * s), (x0 + L * s, y0 + 2.5 * s), 14, "Ø5 h7", "v", 1)
    S.leader((x0 + 0.15 * s, y0 + 2.5 * s), (x0 + 28, y0 + 25), ["0.3 x 45 DEG (BOTH ENDS)"])
    S.text("SIDE VIEW", (x0 + L * s / 2, y0 + 40), h=4.0, align="MC"); S.text("SCALE 3:1", (x0 + L * s / 2, y0 + 35), h=2.8, align="MC")
    S.text("TOP END (z=102.8) SEATS ON THE BOTTOM OF THE Ø5 HUB BORE", (x0, y0 - 40), h=3.0)
    S.text("DETAIL AT HUB: Ø5 H7 BORE, 10.5 DEEP, M2 SET SCREW", (x0, y0 - 46), h=3.0)
    return S


# ================================================================= SHEET: hub
def sheet_hub():
    n = "hub"; S = Sheet(); sh = SH[n]
    S.frame(meta_for(n, "PENDULUM HUB", "FUR-310", "6:1", finish="Machined, deburr",
                     notes=STD_NOTES_M + ["5. STOCK: 6061 FLAT BAR 12 x 10 mm.", "6. M2 HOLES: Ø1.6 TAP DRILL, TAP M2 x 0.4 (6H).",
                                          "7. SPINDLE BORE Ø3 H7 / ROD BORE Ø5 H7."]))
    s = 6.0
    ax_, ay_ = 125.0, 130.0                    # sheet position of (x=54, z=zs) in the front section
    Vf = View("front", s, (54, 0, zs), (ax_, ay_))
    draw_section(S, sh, Vf, "y", 0.0, "gt", spacing=1.6)
    P = lambda x, z: Vf.pt((x, 0, z))
    S.line(P(52.5, zs), P(60.5, zs), "CENTER")
    S.line(P(62, 91.3), P(62, 105.3), "CENTER")
    S.line(P(57.25, 102.0), P(57.25, 105.3), "CENTER")
    S.line(P(60, 96.3), P(68.5, 96.3), "CENTER")
    # dimensions (outside views)
    dh(S, Vf, (54, 0, zs - 6), (67, 0, zs - 6), 8, "13", side=-1)
    dh(S, Vf, (55, 0, zs + 6), (62, 0, zs + 6), 20, "7", side=1)
    dv(S, Vf, (67, 0, zs - 6), (67, 0, zs + 6), 10, "12", side=1)
    dv(S, Vf, (67, 0, zs - 2), (67, 0, zs), 20, "2", side=1)
    dv(S, Vf, (54, 0, zs - 2.5), (54, 0, zs + 2.5), 16, "Ø5", side=-1)
    dh(S, Vf, (54, 0, zs + 6), (57.25, 0, zs + 6), 8, "3.25", side=1)
    # callouts: leader tip (sheet) -> label point
    S.leader(np.array(P(54.8, zs - 1.0)), np.array([108.0, 112.0]), ["Ø3 H7, 5.5 DEEP"])
    S.leader(np.array(P(58.0, zs + 4.2)), np.array([108.0, 176.0]), ["M2 x 0.4 TAP, THROUGH TO", "SPINDLE BORE (Ø1.6 DRILL)"])
    S.leader(np.array(P(61.0, zs - 5.0)), np.array([100.0, 80.0]), ["Ø5 H7, 10.5 DEEP, BLIND FROM BOTTOM"], textside=1)
    S.leader(np.array(P(65.8, 96.3)), np.array([100.0, 66.0]), ["M2 x 0.4 TAP, 2.5 DEEP INTO ROD BORE"], textside=1)
    S.datum_flag(P(52.5, zs), "A", (-1, 0), 8)
    add_view_title(S, (ax_ + 40, 52), "SECTION A-A", "6:1")
    # top view
    Vt = View("top", s, (54, 0, 0), (ax_, 236.0))
    S.draw_shape(sh, Vt, hidden=True)
    S.line(Vt.pt((52.5, 0, 0)), Vt.pt((60.5, 0, 0)), "CENTER"); S.line(Vt.pt((62, -6.5, 0)), Vt.pt((62, 6.5, 0)), "CENTER")
    dv(S, Vt, (67, -5, 0), (67, 5, 0), 10, "10", side=1)
    S.cut_marks(Vt.pt((51.5, 0, 0)), Vt.pt((68.5, 0, 0)), "A", (0, 1))
    S.text("TOP VIEW  6:1", (ax_ + 60, 272), h=3.5, align="MC")
    # right view
    Vr = View("right", s, (0, 0, zs), (255.0, ay_))
    S.draw_shape(sh, Vr, hidden=True)
    S.line(Vr.pt((0, 0, 91.3)), Vr.pt((0, 0, 105.3))); S.line(Vr.pt((0, 0, 91.3)), Vr.pt((0, 0, 105.3)), "CENTER") if False else None
    S.line(Vr.pt((0, -7, zs)), Vr.pt((0, 7, zs)), "CENTER") if False else None
    dh(S, Vr, (0, -5, zs - 6), (0, 5, zs - 6), 8, "10", side=-1)
    add_view_title(S, (255, 184), "RIGHT VIEW", "6:1")
    S.fcf((270, 240), "perp", "0.05", "A")
    S.text("ROD BORE AXIS TO SPINDLE BORE AXIS (A)", (270, 231), h=2.8)
    return S


# ================================================================= SHEET: pedestal
def sheet_pedestal():
    n = "pedestal"; S = Sheet(); sh = SH[n]
    S.frame(meta_for(n, "PEDESTAL", "FUR-110", "1:1 / 2:1", finish="FDM PLA, print inverted",
                     notes=STD_NOTES_P + ["5. PRINT UPSIDE DOWN (z=53 FACE ON BED), NO SUPPORTS.", "6. HEAT-SET INSERTS M3 x 5.7 FROM BOTTOM FACE (z=8).",
                                          "7. DRILL/REAM Ø3.4 HOLES IF TIGHT AFTER PRINTING."]))
    # bottom view
    cb = (65.0, 195.0); Vb = View("bottom", 1.0, (0, 0, 0), cb)
    S.draw_shape(sh, Vb, hidden=False)
    S.center_mark(cb, 38); S.circle(cb, 29.5, "CENTER")
    for (x, y) in [(0, 29.5), (-20.86, -20.86), (20.86, -20.86)]:
        S.center_mark(Vb.pt((x, y, 8)), 6)
    S.dim_lin((cb[0] - 36, cb[1] + 36), (cb[0] + 36, cb[1] + 36), 8, "Ø72", "h", 1)
    key(S, Vb, (0, 29.5 + 4.0, 8), (cb[0] + 20, 150.0), 1)
    key(S, Vb, (14.5, 11.5, 8), (cb[0] + 48, 170.0), 2)
    S.text("BOTTOM VIEW  1:1", (cb[0], 142), h=3.5, align="MC")
    # top view
    ct = (160.0, 195.0); Vt = View("top", 1.0, (0, 0, 0), ct)
    S.draw_shape(sh, Vt, hidden=False)
    S.center_mark(ct, 38); S.circle(ct, 19, "CENTER")
    for (x, y) in [(19, 0), (-19, 0), (0, 19), (0, -19)]:
        S.center_mark(Vt.pt((x, y, 53)), 4)
    S.dim_lin((ct[0] - 36, ct[1] + 36), (ct[0] + 36, ct[1] + 36), 8, "Ø72", "h", 1)
    key(S, Vt, (8.5, -8.5, 53), (ct[0] + 14, 150.0), 3)
    key(S, Vt, (19 + 1.7, 0, 53), (ct[0] + 42, 160.0), 4)
    S.text("TOP VIEW  1:1", (ct[0], 142), h=3.5, align="MC")
    S.line((ct[0] - 42, ct[1]), (ct[0] + 42, ct[1]), "CUTLINE")
    S.cut_marks((ct[0] - 42, ct[1]), (ct[0] + 42, ct[1]), "A", (0, 1))
    # section A-A (2:1)
    s = 2.0
    Vs = View("front", s, (0, 0, 8), (300.0, 135.0))
    draw_section(S, sh, Vs, "y", 0.0, "gt", spacing=1.7)
    S.line(Vs.pt((0, 0, 4)), Vs.pt((0, 0, 56)), "CENTER")
    dv(S, Vs, (-36, 0, 8), (-36, 0, 17), 12, "9", side=-1)
    dv(S, Vs, (-36, 0, 17), (-36, 0, 27), 12, "10", side=-1)
    dv(S, Vs, (-36, 0, 8), (-36, 0, 53), 24, "45", side=-1)
    dh(S, Vs, (-36, 0, 8), (-33, 0, 8), 8, "3", side=-1)
    dv(S, Vs, (36, 0, 48), (36, 0, 53), 10, "5", side=1)
    dv(S, Vs, (36, 0, 8), (36, 0, 20), 24, "12", side=1)
    dh(S, Vs, (-12, 0, 53), (12, 0, 53), 10, "Ø24", side=1)
    dh(S, Vs, (-33, 0, 8), (33, 0, 8), 14, "Ø66", side=-1)
    key(S, Vs, (-33, 0, 22), (Vs.pt((-20, 0, 22))[0], 85.0), 5)
    key(S, Vs, (36, 0, 20), (Vs.pt((20, 0, 8))[0] + 30, 85.0), 6)
    S.text("SECTION A-A  2:1", (300, 100), h=3.8, align="MC")
    end = keynotes(S, 28.0, 126.0, [
        (1, "3x BOSS Ø8 x 8, HOLE Ø4 x 8 DEEP (M3 INSERT), Ø59 BC AT 90/225/315 DEG"),
        (2, "4x DRIVER POST 3 x 3, X +/-(13..16), Y +/-(10..13), WITH 1.2 LIP"),
        (3, "CENTRE RELIEF Ø24 THRU TOP PLATE (MOTOR LEADS, SLIP RING WIRES)"),
        (4, "4x Ø3.4 THRU ON Ø38 BC AT 0/90/180/270 DEG (MOTOR M3 SCREWS)"),
        (5, "USB SLOT 12 WIDE (Y +/-6) x 10 HIGH, OPEN TO -X FROM Ø66 BORE"),
        (6, "DC JACK HOLE Ø8.4 AT +X, 12 ABOVE BOTTOM FACE")])
    S.fcf((28, end - 6), "flat", "0.3")
    S.text("BOTTOM FACE (z=8) - MATES WITH BASE DISC", (62, end - 6), h=2.8)
    S.fcf((28, end - 15), "perp", "0.4", "A")
    S.text("TOP PLATE FACE (z=53) TO BORE AXIS A (CENTRE AXIS OF Ø66 BORE)", (62, end - 15), h=2.8)
    return S


# ================================================================= SHEET: cradle
def sheet_cradle():
    n = "cradle"; S = Sheet(); sh = SH[n]
    S.frame(meta_for(n, "ESP32 CRADLE", "FUR-120", "3:1", finish="FDM PLA, no supports",
                     notes=STD_NOTES_P + ["5. CA-GLUE TO THE PEDESTAL BOTTOM OPENING (SITS ON BASE DISC).", "6. ESP32 BOARD RESTS ON RAILS, HEADERS BETWEEN RAILS."]))
    s = 3.0
    Vt = View("top", s, (0, 0, 0), (120.0, 212.0))
    S.draw_shape(sh, Vt, hidden=False)
    S.line(Vt.pt((-32, 0, 0)), Vt.pt((32, 0, 0)), "CENTER"); S.line(Vt.pt((0, -19, 0)), Vt.pt((0, 19, 0)), "CENTER")
    dh(S, Vt, (-29, 16.5, 0), (29, 16.5, 0), 10, "58", side=1)
    dv(S, Vt, (29, -16.5, 0), (29, 16.5, 0), 12, "33", side=1)
    dh(S, Vt, (-26, -8.5, 0), (26, -8.5, 0), 20, "52 (RAILS)", side=-1)
    S.text("TOP VIEW  3:1", (120, 150), h=3.5, align="MC")
    S.text("FEATURES", (228, 262), h=3.2)
    for i, t in enumerate(["2x RAIL 2 WIDE: |Y| 6.5..8.5, X +/-26, TOP z=19",
                           "4x SIDE GUIDE: X +/-(17..22), |Y| 14.3..16.0, TOP z=20.6",
                           "ANTENNA STOP: X 27.4..29, Y +/-10, TOP z=20.6",
                           "2x USB STOP: X -29..-27.4, |Y| 5.5..12, TOP z=20.6",
                           "BASE PAD 2 THICK, CORNERS CLIPPED BY R32.5"]):
        S.text(t, (228, 254 - i * 5.5), h=2.8)
    Vf = View("front", s, (0, 0, 8), (120.0, 108.0))
    S.draw_shape(sh, Vf, hidden=True)
    dv(S, Vf, (29, 0, 8), (29, 0, 20.6), 12, "12.6", side=1)
    dv(S, Vf, (-29, 0, 8), (-29, 0, 10), 12, "2", side=-1)
    dh(S, Vf, (-29, 0, 8), (29, 0, 8), 12, "58", side=-1)
    S.text("FRONT VIEW  3:1", (120, 80), h=3.5, align="MC")
    Vr = View("right", s, (0, 0, 8), (320.0, 118.0))
    S.draw_shape(sh, Vr, hidden=True)
    dh(S, Vr, (0, -16.5, 8), (0, 16.5, 8), 12, "33", side=-1)
    dh(S, Vr, (0, -8.5, 19), (0, 8.5, 19), 10, "17 OVER RAILS", side=1)
    S.text("RIGHT VIEW  3:1", (320, 92), h=3.5, align="MC")
    S.fcf((240, 215), "flat", "0.2")
    S.text("RAIL TOP SURFACES (TOGETHER)", (270, 215), h=2.8)
    return S


# ================================================================= SHEET: arm
def sheet_arm():
    n = "arm"; S = Sheet(); sh = SH[n]
    S.frame(meta_for(n, "ROTOR ARM", "FUR-200", "2:1", finish="FDM PLA, print upright",
                     notes=STD_NOTES_P + ["5. BEARING SEATS Ø10: PRINT Ø9.8, REAM TO Ø10 H8.", "6. FIX TO MOTOR ROTOR WITH 2x M2 x 8."]))
    s = 2.0
    Vt = View("top", s, (0, 0, 0), (90.0, 218.0))
    S.draw_shape(sh, Vt, hidden=True)
    S.center_mark(Vt.pt((0, 0, 0)), 26)
    S.line(Vt.pt((-26, 0, 0)), Vt.pt((58, 0, 0)), "CENTER")
    dh(S, Vt, (-23.5, -23.5, 0), (54, -23.5, 0), 8, "77.5", side=-1)
    dh(S, Vt, (0, -23.5, 0), (54, -23.5, 0), 18, "54", side=-1)
    dv(S, Vt, (54, -9, 0), (54, 9, 0), 12, "18", side=1)
    dv(S, Vt, (-23.5, -23.5, 0), (-23.5, 23.5, 0), 8, "47", side=-1)
    key(S, Vt, (0, 3, 0), (100.0, 273.0), 1)
    key(S, Vt, (0, 6.9, 0), (112.0, 273.0), 2)
    key(S, Vt, (20, 2, 0), (128.0, 273.0), 3)
    key(S, Vt, (32.8, 10.1, 0), (150.0, 273.0), 4)
    key(S, Vt, (42, 8, 0), (172.0, 273.0), 5)
    key(S, Vt, (54, 8, 0), (190.0, 273.0), 6)
    S.text("TOP VIEW  2:1", (200, 175), h=3.5, align="ML")
    S.cut_marks(Vt.pt((-28, 0, 0)), Vt.pt((58, 0, 0)), "A", (0, 1))
    S.cut_marks(Vt.pt((42, -27, 0)), Vt.pt((42, 27, 0)), "B", (-1, 0))
    # section A-A
    Vf = View("front", s, (0, 0, z_arm), (90.0, 92.0))
    draw_section(S, sh, Vf, "y", 0.0, "gt", spacing=1.6)
    S.line(Vf.pt((-26, 0, zs)), Vf.pt((58, 0, zs)), "CENTER")
    dv(S, Vf, (-23.5, 0, z_arm), (-23.5, 0, z_arm + 4), 8, "4", side=-1)
    dv(S, Vf, (54, 0, z_arm), (54, 0, zs + 8), 12, "21", side=1)
    dv(S, Vf, (54, 0, z_arm), (54, 0, zs), 26, "13", side=1)
    dh(S, Vf, (40, 0, z_arm), (44, 0, z_arm), 8, "4", side=-1)
    dh(S, Vf, (44, 0, z_arm), (50, 0, z_arm), 8, "6", side=-1)
    dh(S, Vf, (50, 0, z_arm), (54, 0, z_arm), 8, "4", side=-1)
    S.text("SECTION A-A  2:1", (90, 52), h=3.8, align="MC")
    # section B-B (x=42)
    Vr = View("right", s, (0, 0, z_arm), (300.0, 172.0))
    draw_section(S, sh, Vr, "x", 42.0, "lt", spacing=1.6)
    S.line(Vr.pt((0, 0, z_arm - 2)), Vr.pt((0, 0, zs + 10)), "CENTER"); S.line(Vr.pt((0, -12, zs)), Vr.pt((0, 12, zs)), "CENTER")
    dh(S, Vr, (0, -8, zs + 8), (0, 8, zs + 8), 8, "16", side=1)
    dh(S, Vr, (0, -23.5, z_arm), (0, 23.5, z_arm), 8, "47", side=-1)
    key(S, Vr, (0, 3.5, zs + 3.5), (Vr.pt((0, 14, zs + 10))[0], Vr.pt((0, 14, zs + 10))[1]), 5)
    S.text("SECTION B-B  2:1", (300, 140), h=3.8, align="MC")
    keynotes(S, 232.0, 128.0, [
        (1, "Ø6 THRU AT CENTRE (WIRE EXIT)"),
        (2, "2x Ø2.2 THRU, Y +/-6 (M2 ROTOR SCREWS)"),
        (3, "WIRE CHANNEL 4 WIDE x 2 DEEP, X 0..32, IN TOP FACE"),
        (4, "PCB SLOT 1.8 x 20.2 x 1.1 DEEP, X 31.9..33.7"),
        (5, "2x BEARING SEAT Ø10 x 4 DEEP, Ø7 RELIEF BETWEEN"),
        (6, "TOWER X 40..54, Y +/-8, TOP z=106.3 (21 ABOVE BOTTOM)")], h=2.7)
    S.fcf((240, 247), "conc", "0.15", "A")
    S.text("SEAT Ø10 (EACH) TO COMMON AXIS A OF BOTH SEATS", (270, 247), h=2.8)
    return S


# ================================================================= SHEET: encoder cover
def sheet_cover():
    n = "encoder_cover"; S = Sheet(); sh = SH[n]
    S.frame(meta_for(n, "ENCODER COVER", "FUR-210", "3:1", finish="FDM PLA, print closed top down",
                     notes=STD_NOTES_P + ["5. BOND (CA) TO ARM TOP FACE. OPEN BOTTOM FACES THE ARM.", "6. RIBS CLAMP THE MT6701 BOARD (0.1 mm CLEARANCE PER FACE)."]))
    s = 3.0
    Vt = View("top", s, (28.5, 0, 0), (60.0, 225.0))
    S.draw_shape(sh, Vt, hidden=True)
    S.line(Vt.pt((27, 0, 0)), Vt.pt((41, 0, 0)), "CENTER")
    dh(S, Vt, (28.5, 13, 0), (39.8, 13, 0), 8, "11.3", side=1)
    dv(S, Vt, (39.8, -13, 0), (39.8, 13, 0), 10, "26", side=1)
    dv(S, Vt, (28.5, -11.5, 0), (28.5, 11.5, 0), 10, "23", side=-1)
    S.cut_marks(Vt.pt((26, 0, 0)), Vt.pt((43, 0, 0)), "A", (0, 1))
    S.text("TOP VIEW  3:1", (60, 175), h=3.5, align="MC")
    Vf = View("front", s, (28.5, 0, 89.3), (180.0, 110.0))
    draw_section(S, sh, Vf, "y", 0.0, "gt", spacing=1.5)
    S.line(Vf.pt((27, 0, zs)), Vf.pt((41, 0, zs)), "CENTER")
    dv(S, Vf, (28.5, 0, 89.3), (28.5, 0, 111.3), 10, "22", side=-1)
    dh(S, Vf, (28.5, 0, 89.3), (39.8, 0, 89.3), 10, "11.3", side=-1)
    dv(S, Vf, (39.8, 0, zs - 4), (39.8, 0, zs + 4), 10, "Ø8 THRU", side=1)
    dh(S, Vf, (38.3, 0, 111.3), (39.8, 0, 111.3), 8, "1.5", side=1)
    S.text("SECTION A-A  3:1", (180, 82), h=3.8, align="MC")
    Vr = View("right", s, (0, 0, 89.3), (310.0, 110.0))
    S.draw_shape(sh, Vr, hidden=True)
    dh(S, Vr, (0, -13, 89.3), (0, 13, 89.3), 10, "26", side=-1)
    S.text("RIGHT VIEW  3:1", (310, 82), h=3.8, align="MC")
    S.text("RIBS (PCB CLAMP):", (230, 262), h=3.0)
    for i, t in enumerate(["A: X 30.0..31.9, |Y| 2.5..9.5 (SPLIT AT Y +/-2.5 FOR WIRES)",
                           "B: X 33.75..35.95, |Y| 4..9.5",
                           "RIB TOPS AT z=107.8 (AXIS + 9.5)",
                           "WALLS 1.5; INNER CAVITY 8.3 x 23 x 20.5"]):
        S.text(t, (230, 255 - i * 5.5), h=2.7)
    return S


# ================================================================= assembly sheets
BOM = [  # item, part name(s), qty, description, material, drawing/part no.
    (1, ["base_disc"], 1, "Base disc Ø120 x 8", "6061-T6 Al", "FUR-100"),
    (2, ["pedestal"], 1, "Pedestal", "PLA", "FUR-110"),
    (3, ["cradle"], 1, "ESP32 cradle", "PLA", "FUR-120"),
    (4, ["arm"], 1, "Rotor arm", "PLA", "FUR-200"),
    (5, ["encoder_cover"], 1, "Encoder cover", "PLA", "FUR-210"),
    (6, ["spindle"], 1, "Spindle Ø3", "304 stainless", "FUR-300"),
    (7, ["hub"], 1, "Pendulum hub", "6061 Al", "FUR-310"),
    (8, ["rod"], 1, "Pendulum rod Ø5 x 89.5", "steel / CF", "FUR-320"),
    (9, ["motor_stator", "motor_rotor"], 1, "Gimbal motor GM4108H (hollow shaft)", "-", "GM4108H"),
    (10, ["slip_ring"], 1, "Slip ring 7.9 x 25, 8 wires", "-", "iFlight 8-wire"),
    (11, ["esp32"], 1, "ESP32-DevKitC-32E", "-", "ESP32-DevKitC-32E"),
    (12, ["driver"], 1, "SimpleFOCMini v1.1", "-", "SimpleFOCMini"),
    (13, ["encoder_pcb"], 1, "MT6701 magnetic encoder board", "-", "MT6701 module"),
    (14, ["magnet"], 1, "Diametral magnet Ø6 x 2.5 N35", "NdFeB", "-"),
    (15, ["bearing_in", "bearing_out"], 2, "Bearing 623ZZ (3x10x4)", "chrome steel", "623ZZ"),
    (16, ["dc_jack"], 1, "Panel DC jack", "-", "5.5/2.1 panel"),
    (17, ["motor_screws"], 4, "Screw M3 x 10, ISO 4762", "steel", "M3x10"),
    (18, ["base_screws"], 3, "Screw M3 x 10, ISO 4762", "steel", "M3x10"),
    (19, ["inserts"], 3, "Heat-set insert M3 (5.7 long)", "brass", "M3 insert"),
    (20, ["arm_screws"], 2, "Screw M2 x 8, ISO 4762", "steel", "M2x8"),
]
ITEM_OF = {nm: it for it, names, *_ in BOM for nm in names}


def sheet_assembly():
    S = Sheet()
    S.frame(dict(title="PENDULUM ASSEMBLY", dwg_no="FUR-000", material="-", finish="-",
                 mass="%.0f g" % sum(mass_g(k) for k in PARTS), scale="1:1", sheet="1 of 2",
                 notes=["1. ALL DIMENSIONS IN mm. THIRD-ANGLE PROJECTION.", "2. ITEM NUMBERS REFER TO THE BILL OF MATERIALS ON SHEET 2.",
                        "3. SECTION A-A SHOWN WITH THE PENDULUM HANGING DOWN (ROD ANGLE 180 deg).", "4. RODS/BEARINGS SEATS TO BE REAMED AS PER PART DRAWINGS."]))
    names = list(PARTS)
    keep = {}
    faces_by = {}
    Vf = View("front", 1.0, (0, 0, 0), (110.0, 70.0))
    comp_parts = []
    for nme in names:
        kept, faces = section_solid(SH[nme], "y", 0.0, "gt")
        if kept.Volume() < 1e-6 and not faces:
            continue
        comp_parts.append(kept); faces_by[nme] = faces
    comp = cq.Compound.makeCompound(comp_parts)
    S.draw_shape(comp, Vf, hidden=False)
    for i, nme in enumerate(names):
        if nme in faces_by:
            hatch(S, Vf, faces_by[nme], spacing=1.4 + 0.2 * (i % 3), ang=45 if i % 2 == 0 else 135)
    S.line(Vf.pt((0, 0, -4)), Vf.pt((0, 0, 118)), "CENTER")
    S.line(Vf.pt((-62, 0, zs)), Vf.pt((70, 0, zs)), "CENTER") if False else None
    # balloons
    def bal(nme, anchor, pos):
        S.balloon(pos, ITEM_OF[nme], Vf.pt(anchor), r=3.6)
    bal("base_disc", (-52, 0, 4), (30, 60))
    bal("pedestal", (-34.5, 0, 40), (30, 118))
    bal("cradle", (-27, 0, 9.5), (30, 100))
    bal("esp32", (-20, 0, 12), (30, 76))
    bal("inserts", (-22.86, 0, 11), (60, 56)) if False else None
    bal("driver", (-12, 0, 41.5), (30, 148))
    bal("motor_stator", (-22, 0, 58), (30, 178))
    bal("motor_rotor", (-22, 0, 75), (30, 192))
    bal("arm", (-18, 0, 87), (30, 206))
    bal("slip_ring", (0, 0, 70), (62, 210)) if False else None
    bal("dc_jack", (35, 0, 20), (150, 100))
    bal("encoder_cover", (30, 0, 108), (92, 226))
    bal("encoder_pcb", (33, 0, 104), (106, 226))
    bal("magnet", (37.5, 0, 98.3), (120, 226))
    bal("bearing_in", (42, 0, 102.5), (134, 226))
    bal("spindle", (57, 0, 98.8), (148, 226))
    bal("hub", (65, 0, 103), (162, 226))
    bal("rod", (62, 0, 60), (160, 150))
    bal("slip_ring", (0, 0, 66), (30, 162))
    S.text("SECTION A-A  (1:1)", (110, 36), h=4.0, align="MC")
    S.text("THIN WALL / PRINTED PARTS HATCHED; PURCHASED PARTS ALSO SECTIONED", (110, 30), h=2.6, align="MC") if False else None
    # overall dims
    dh(S, Vf, (-60, 0, 0), (60, 0, 0), 8, "Ø120", side=-1)
    dv(S, Vf, (-60, 0, 0), (-60, 0, 111.3), 12, "111.3", side=-1)
    dv(S, Vf, (67, 0, 13.3), (67, 0, 111.3), 12, "98 (ROD)", side=1) if False else None
    dh(S, Vf, (-60, 0, 8), (67, 0, 8), 0, "", side=1) if False else None
    dv(S, Vf, (67, 0, zs), (67, 0, 0), 22, "98.3 (SPINDLE AXIS HEIGHT)", side=1) if False else dv(S, Vf, (67, 0, 0), (67, 0, zs), 22, "98.3", side=1)
    cut = "A"
    # top view (1:1)
    Vt = View("top", 1.0, (0, 0, 0), (300.0, 185.0))
    S.draw_shape(cq.Compound.makeCompound([SH[k] for k in names]), Vt, hidden=False)
    S.center_mark(Vt.pt((0, 0, 0)), 64)
    dh(S, Vt, (-60, -60, 0), (67, -60, 0), 12, "127", side=-1)
    S.line(Vt.pt((-65, 0, 0)), Vt.pt((70, 0, 0)), "CUTLINE")
    S.cut_marks(Vt.pt((-65, 0, 0)), Vt.pt((70, 0, 0)), "A", (0, 1))
    S.text("TOP VIEW  (1:1)", (300, 105), h=4.0, align="MC")
    # pendulum position notes
    S.text("PENDULUM ROD SHOWN IN TOP VIEW AT ANGLE 0 (ALONG +X ARM)", (205, 99), h=2.5) if False else None
    return S


def sheet_assembly_bom():
    S = Sheet()
    tot = sum(mass_g(k) for k in PARTS)
    S.frame(dict(title="PENDULUM ASSEMBLY - BOM", dwg_no="FUR-000", material="-", finish="-", mass="%.0f g" % tot,
                 scale="NTS", sheet="2 of 2", notes=["1. QUANTITIES PER ASSEMBLY.", "2. MASSES FROM THE CAD MODEL; VENDOR PARTS USE NOMINAL DATASHEET MASS."]))
    x0, y0 = 28.0, 262.0
    cols = [("ITEM", 14), ("QTY", 12), ("DESCRIPTION", 78), ("MATERIAL", 34), ("PART / DWG NO.", 40), ("MASS (g)", 22)]
    W = sum(w for _, w in cols); rh = 7.0
    S.rect(x0, y0 - rh * (len(BOM) + 1), x0 + W, y0)
    xx = x0
    for nm, w in cols:
        S.text(nm, (xx + w / 2, y0 - rh / 2), h=2.8, align="MC"); xx += w
        if xx < x0 + W:
            S.line((xx, y0), (xx, y0 - rh * (len(BOM) + 1)))
    S.line((x0, y0 - rh), (x0 + W, y0 - rh))
    for i, (it, names, q, desc, mat, no) in enumerate(BOM):
        y = y0 - rh * (i + 1)
        S.line((x0, y - rh), (x0 + W, y - rh), "TITLE")
        m = sum(mass_g(k) for k in names)
        vals = [str(it), str(q), desc, mat, no, "%.1f" % m]
        xx = x0
        for (nm, w), v in zip(cols, vals):
            S.text(v, (xx + (w / 2 if nm in ("ITEM", "QTY", "MASS (g)") else 1.5), y - rh / 2), h=2.7, align="MC" if nm in ("ITEM", "QTY", "MASS (g)") else "ML")
            xx += w
    return S


# ---------------------------------------------------------------- build
SHEETS = [("FUR-000-1_assembly", sheet_assembly), ("FUR-000-2_assembly_bom", sheet_assembly_bom),
          ("FUR-100_base_disc", sheet_base_disc), ("FUR-110_pedestal", sheet_pedestal), ("FUR-120_cradle", sheet_cradle),
          ("FUR-200_arm", sheet_arm), ("FUR-210_encoder_cover", sheet_cover),
          ("FUR-300_spindle", sheet_spindle), ("FUR-310_hub", sheet_hub), ("FUR-320_rod", sheet_rod)]


def build(outdir="drawings", which=None):
    os.makedirs(outdir, exist_ok=True)
    out = []
    for name, fn in SHEETS:
        if which and name not in which:
            continue
        S = fn()
        dxf = os.path.join(outdir, name + ".dxf"); dwg = os.path.join(outdir, name + ".dwg")
        S.save(dxf)
        r = subprocess.run(["dxf2dwg", "-y", "--as", "r2000", "-o", dwg, dxf], capture_output=True, text=True)
        out.append((name, os.path.exists(dwg), r.stderr[-200:]))
    return out
