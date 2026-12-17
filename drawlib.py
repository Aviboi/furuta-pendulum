"""drawlib: small 2D drafting layer on top of ezdxf + CadQuery/OCC hidden-line removal.
Everything is written as plain LINE / ARC / CIRCLE / TEXT / LWPOLYLINE / SOLID entities (dimensions are
exploded geometry) so the DXF converts cleanly to DWG R2000 with LibreDWG.
Units: mm on the sheet (plot at 1:1).  Views are drawn at the stated scale; dimension text shows the true size.
Third-angle projection (ASME Y14.3)."""
import math
import numpy as np
import ezdxf
from ezdxf.enums import TextEntityAlignment as TA
import cadquery as cq
from OCP.HLRBRep import HLRBRep_Algo, HLRBRep_HLRToShape
from OCP.HLRAlgo import HLRAlgo_Projector
from OCP.gp import gp_Ax2, gp_Pnt, gp_Dir

ARROW_L, ARROW_W = 3.0, 0.5
TXT = 3.5
SMALL = 2.5

# camera: (towards-camera normal, screen-right direction)
CAMS = {
    "front": ((0, -1, 0), (1, 0, 0)),     # screen up = +z
    "back":  ((0, 1, 0), (-1, 0, 0)),
    "top":   ((0, 0, 1), (1, 0, 0)),      # screen up = +y
    "bottom": ((0, 0, -1), (1, 0, 0)),    # screen up = -y
    "right": ((1, 0, 0), (0, 1, 0)),      # screen up = +z, right = +y
    "left":  ((-1, 0, 0), (0, -1, 0)),
}


def project(shape, cam, hidden=True):
    """Hidden-line projection of a cq.Shape. Returns (visible_edges, hidden_edges) as cq.Edge in view (u,v)."""
    n, xd = CAMS[cam]
    algo = HLRBRep_Algo()
    algo.Add(shape.wrapped)
    algo.Projector(HLRAlgo_Projector(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(*n), gp_Dir(*xd))))
    algo.Update()
    algo.Hide()
    h = HLRBRep_HLRToShape(algo)
    def grab(names):
        out = []
        for nm in names:
            s = getattr(h, nm)()
            if s is not None and not s.IsNull():
                out += cq.Shape.cast(s).Edges()
        return out
    vis = grab(["VCompound", "OutLineVCompound"])
    hid = grab(["HCompound", "OutLineHCompound"]) if hidden else []
    return vis, hid


def basis(cam):
    n, xd = CAMS[cam]
    n = np.array(n, float); xd = np.array(xd, float)
    yd = np.cross(n, xd)
    return xd, yd, n


class View:
    """Maps model 3D points to sheet coordinates for one camera at one scale."""
    def __init__(self, cam, scale, anchor_model, anchor_sheet):
        self.cam, self.s = cam, scale
        self.xd, self.yd, self.n = basis(cam)
        a = np.array(anchor_model, float)
        self.u0, self.v0 = a @ self.xd, a @ self.yd
        self.ox, self.oy = anchor_sheet

    def uv(self, p):
        p = np.array(p, float)
        return p @ self.xd, p @ self.yd

    def pt(self, p):
        u, v = self.uv(p)
        return (self.ox + self.s * (u - self.u0), self.oy + self.s * (v - self.v0))

    def from_uv(self, u, v):
        return (self.ox + self.s * (u - self.u0), self.oy + self.s * (v - self.v0))


class Sheet:
    def __init__(self, size=(420.0, 297.0)):
        self.W, self.H = size
        d = ezdxf.new("R2000", setup=True)
        d.header["$LTSCALE"] = 1.0
        d.header["$INSUNITS"] = 4
        self.doc, self.m = d, d.modelspace()
        L = d.layers
        for name, color, lt, lw in [("BORDER", 7, "Continuous", 70), ("OUTLINE", 7, "Continuous", 50),
                                    ("HIDDEN", 8, "DASHED", 25), ("CENTER", 1, "CENTER", 18),
                                    ("DIM", 3, "Continuous", 18), ("HATCH", 8, "Continuous", 13),
                                    ("TEXT", 7, "Continuous", 18), ("TITLE", 7, "Continuous", 35),
                                    ("CUTLINE", 1, "DASHDOT", 35), ("BALLOON", 2, "Continuous", 25)]:
            lay = L.add(name, color=color, linetype=lt)
            lay.dxf.lineweight = lw
        for lt in ("DASHED", "CENTER", "DASHDOT"):
            pass

    # ---------- primitives ----------
    def line(self, a, b, layer="OUTLINE"):
        if abs(a[0] - b[0]) < 1e-9 and abs(a[1] - b[1]) < 1e-9:
            return
        self.m.add_line((a[0], a[1]), (b[0], b[1]), dxfattribs={"layer": layer})

    def circle(self, c, r, layer="OUTLINE"):
        self.m.add_circle((c[0], c[1]), r, dxfattribs={"layer": layer})

    def arc(self, c, r, a0, a1, layer="OUTLINE"):
        self.m.add_arc((c[0], c[1]), r, math.degrees(a0) % 360, math.degrees(a1) % 360, dxfattribs={"layer": layer})

    def poly(self, pts, closed=False, layer="OUTLINE"):
        self.m.add_lwpolyline([(p[0], p[1]) for p in pts], close=closed, dxfattribs={"layer": layer})

    def rect(self, x0, y0, x1, y1, layer="OUTLINE"):
        self.poly([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], True, layer)

    def text(self, s, p, h=TXT, rot=0.0, align="ML", layer="TEXT"):
        al = {"ML": TA.MIDDLE_LEFT, "MC": TA.MIDDLE_CENTER, "MR": TA.MIDDLE_RIGHT,
              "BL": TA.BOTTOM_LEFT, "BC": TA.BOTTOM_CENTER, "BR": TA.BOTTOM_RIGHT,
              "TL": TA.TOP_LEFT, "TC": TA.TOP_CENTER, "TR": TA.TOP_RIGHT}[align]
        t = self.m.add_text(s, height=h, rotation=rot, dxfattribs={"layer": layer})
        t.set_placement((p[0], p[1]), align=al)
        return t

    def mtext(self, lines, p, h=SMALL + 0.5, layer="TEXT", gap=1.6):
        """Left-aligned stack of TEXT lines, top line at p."""
        y = p[1]
        for ln in lines:
            self.text(ln, (p[0], y), h=h, align="ML", layer=layer)
            y -= h * gap

    def arrow(self, tip, direction, layer="DIM", length=ARROW_L, width=ARROW_W):
        d = np.array(direction, float); d /= np.linalg.norm(d)
        nrm = np.array([-d[1], d[0]])
        tip = np.array(tip, float)
        b = tip - d * length
        p = [tip, b + nrm * width, b - nrm * width, b - nrm * width]
        self.m.add_solid([(q[0], q[1]) for q in p], dxfattribs={"layer": layer})

    # ---------- geometry from OCC edges ----------
    def edge(self, e, V, layer):
        gt = e.geomType()
        if gt == "LINE":
            a, b = e.startPoint(), e.endPoint()
            self.line(V.from_uv(a.x, a.y), V.from_uv(b.x, b.y), layer)
        elif gt == "CIRCLE":
            r = e.radius() * V.s
            c = e.arcCenter()
            cc = V.from_uv(c.x, c.y)
            if e.IsClosed():
                self.circle(cc, r, layer)
            else:
                p0, p1, pm = e.startPoint(), e.endPoint(), e.positionAt(0.5)
                a0 = math.atan2(p0.y - c.y, p0.x - c.x); a1 = math.atan2(p1.y - c.y, p1.x - c.x)
                am = math.atan2(pm.y - c.y, pm.x - c.x)
                tp = 2 * math.pi
                if ((am - a0) % tp) < ((a1 - a0) % tp):
                    self.arc(cc, r, a0, a1, layer)
                else:
                    self.arc(cc, r, a1, a0, layer)
        else:
            pts = [e.positionAt(t) for t in np.linspace(0, 1, 33)]
            self.poly([V.from_uv(p.x, p.y) for p in pts], False, layer)

    def draw_shape(self, shape, V, hidden=True, hidden_layer="HIDDEN", skip=None):
        vis, hid = project(shape, V.cam, hidden)
        for e in hid:
            if skip and skip(e): continue
            self.edge(e, V, hidden_layer)
        for e in vis:
            if skip and skip(e): continue
            self.edge(e, V, "OUTLINE")
        return vis, hid

    # ---------- section hatch ----------
    def hatch_face(self, face_wires_uv, V, spacing=2.0, angle=45.0, layer="HATCH"):
        """face_wires_uv: list of polylines (list of (u,v)) forming one region, outer + holes (even-odd)."""
        polys = [[V.from_uv(u, v) for (u, v) in w] for w in face_wires_uv]
        ang = math.radians(angle)
        d = np.array([math.cos(ang), math.sin(ang)]); nn = np.array([-d[1], d[0]])
        allp = np.vstack([np.array(p) for p in polys])
        cs = allp @ nn
        c = math.ceil(cs.min() / spacing) * spacing
        while c < cs.max():
            ts = []
            for p in polys:
                P = np.array(p)
                for i in range(len(P)):
                    a, b = P[i], P[(i + 1) % len(P)]
                    ca, cb = a @ nn - c, b @ nn - c
                    if (ca < 0) != (cb < 0) and abs(ca - cb) > 1e-12:
                        t = ca / (ca - cb)
                        q = a + t * (b - a)
                        ts.append(q @ d)
            ts.sort()
            for i in range(0, len(ts) - 1, 2):
                p0 = c * nn + ts[i] * d; p1 = c * nn + ts[i + 1] * d
                self.line(p0, p1, layer)
            c += spacing

    # ---------- annotation ----------
    def centerline(self, a, b, ext=3.0):
        a = np.array(a, float); b = np.array(b, float)
        d = b - a; L = np.linalg.norm(d)
        if L < 1e-9: return
        d /= L
        self.line(a - d * ext, b + d * ext, "CENTER")

    def center_mark(self, c, r):
        self.centerline((c[0] - r, c[1]), (c[0] + r, c[1]), ext=2.5)
        self.centerline((c[0], c[1] - r), (c[0], c[1] + r), ext=2.5)

    def dim_lin(self, p1, p2, offset, text, orient="h", side=1, tpos=None):
        """Linear dimension between sheet points p1,p2. orient 'h' measures along x (dim line at y = ref + offset*side),
        'v' along y, 'a' aligned. offset in mm on paper (positive = away from the object, towards `side`)."""
        p1 = np.array(p1, float); p2 = np.array(p2, float)
        if orient == "h":
            ref = (p1[1] if side > 0 else p1[1]) if False else None
            y = (max(p1[1], p2[1]) if side > 0 else min(p1[1], p2[1])) + side * offset
            a = np.array([p1[0], y]); b = np.array([p2[0], y])
            e1 = (np.array([p1[0], p1[1]]), a); e2 = (np.array([p2[0], p2[1]]), b)
            u = np.array([1.0, 0.0]); rot = 0.0
            nrm = np.array([0.0, 1.0]) * side
        elif orient == "v":
            x = (max(p1[0], p2[0]) if side > 0 else min(p1[0], p2[0])) + side * offset
            a = np.array([x, p1[1]]); b = np.array([x, p2[1]])
            e1 = (p1, a); e2 = (p2, b)
            u = np.array([0.0, 1.0]); rot = 90.0
            nrm = np.array([1.0, 0.0]) * side
        else:
            d = p2 - p1; d /= np.linalg.norm(d); n0 = np.array([-d[1], d[0]]) * side
            a = p1 + n0 * offset; b = p2 + n0 * offset
            e1 = (p1, a); e2 = (p2, b); u = d; rot = math.degrees(math.atan2(d[1], d[0]))
            nrm = n0
        for (src, dst) in (e1, e2):
            v = dst - src; L = np.linalg.norm(v)
            if L > 1e-9:
                v /= L
                self.line(src + v * 1.0, dst + v * 2.0, "DIM")
        span = np.linalg.norm(b - a)
        if np.dot(b - a, u) < 0: u = -u
        tw = len(text) * TXT * 0.62
        if orient == "h":   off_t = np.array([0.0, 1.3]); al = "BC"
        elif orient == "v": off_t = np.array([-1.3, 0.0]); al = "BC"
        else:               off_t = nrm * 1.3 * (1 if nrm[1] >= 0 else 1); al = "BC"
        if span >= ARROW_L * 2 + 1.0:
            self.line(a, b, "DIM")
            self.arrow(a, u); self.arrow(b, -u)
            mid = (a + b) / 2
            if span < tw + 4 and tpos is None:     # text does not fit between the arrows: put it beyond the end
                self.line(b, b + u * 4, "DIM")
                self.text(text, b + u * (tw / 2 + 5) + off_t, rot=rot, align=al)
            else:
                self.text(text, (tpos if tpos is not None else mid) + off_t, rot=rot, align=al)
        else:                                            # arrows outside
            self.line(a - u * 6, b + u * 6, "DIM")
            self.arrow(a, -u); self.arrow(b, u)
            self.text(text, b + u * (tw / 2 + 7) + off_t, rot=rot, align=al)
        return (a, b)

    def leader(self, tip, label_pt, text, tip_arrow=True, layer="DIM", shoulder=4.0, align=None, textside=None):
        """Leader from `tip` (arrow) to `label_pt` with a short horizontal shoulder; text beyond."""
        tip = np.array(tip, float); lp = np.array(label_pt, float)
        d = lp - tip
        if np.linalg.norm(d) > 1e-9:
            self.line(tip, lp, layer)
            if tip_arrow: self.arrow(tip, -d)
        sgn = (1 if lp[0] >= tip[0] else -1) if textside is None else textside
        end = lp + np.array([sgn * shoulder, 0.0])
        self.line(lp, end, layer)
        lines = text if isinstance(text, (list, tuple)) else [text]
        n = len(lines)
        for i, ln in enumerate(lines):
            y = end[1] + (n - 1) * TXT * 0.9 - i * TXT * 1.8 if n > 1 else end[1]
            self.text(ln, (end[0] + sgn * 1.0, y), align="ML" if sgn > 0 else "MR")

    def dim_dia(self, c, r, angle_deg, text, outside=6.0, layer="DIM"):
        """Diameter callout on a circle (sheet coords): leader from the circle edge at angle."""
        a = math.radians(angle_deg)
        d = np.array([math.cos(a), math.sin(a)])
        tip = np.array(c, float) + d * r
        lab = tip + d * outside
        self.leader(tip, lab, text)

    def dim_dia_through(self, c, r, angle_deg, text, over=5.0):
        """Diameter dimension drawn across the circle (both arrows on the edge, line through centre)."""
        a = math.radians(angle_deg)
        d = np.array([math.cos(a), math.sin(a)])
        p0 = np.array(c, float) - d * r; p1 = np.array(c, float) + d * r
        self.line(p0 - d * over * (0 if r > 6 else 1), p1 + d * over, "DIM")
        self.arrow(p0, d); self.arrow(p1, -d)
        lab = p1 + d * over
        self.text(text, lab + d * 1.0 + np.array([0, 0]), align="ML" if d[0] >= 0 else "MR")

    def balloon(self, c, n, leader_to=None, r=4.2):
        self.circle(c, r, "BALLOON")
        self.text(str(n), c, h=min(3.5, r * 0.9), align="MC", layer="BALLOON")
        if leader_to is not None:
            c = np.array(c, float); t = np.array(leader_to, float)
            d = t - c; d /= np.linalg.norm(d)
            self.line(c + d * r, t, "BALLOON")
            self.arrow(t, d, "BALLOON", length=2.2, width=0.4)

    # ---------- GD&T ----------
    def fcf(self, p, kind, tol, datum=None, h=3.0):
        """Feature control frame at p (left-middle). kind in perp, pos, flat, runout, cyl, par, conc."""
        x, y = p
        cell = h * 1.6
        ws = [cell, max(cell, len(tol) * h * 0.62 + 3)] + ([cell] if datum else [])
        hh = cell
        xs = [x]
        for w in ws: xs.append(xs[-1] + w)
        self.line((xs[0], y - hh / 2), (xs[-1], y - hh / 2), "DIM"); self.line((xs[0], y + hh / 2), (xs[-1], y + hh / 2), "DIM")
        for xx in xs: self.line((xx, y - hh / 2), (xx, y + hh / 2), "DIM")
        cx, cy = xs[0] + cell / 2, y
        s = cell * 0.3
        if kind == "perp":
            self.line((cx - s, cy - s), (cx + s, cy - s), "DIM"); self.line((cx, cy - s), (cx, cy + s), "DIM")
        elif kind == "pos":
            self.circle((cx, cy), s, "DIM"); self.line((cx - s * 1.5, cy), (cx + s * 1.5, cy), "DIM"); self.line((cx, cy - s * 1.5), (cx, cy + s * 1.5), "DIM")
        elif kind == "flat":
            self.poly([(cx - s * 1.2, cy - s * 0.6), (cx + s * 0.6, cy - s * 0.6), (cx + s * 1.2, cy + s * 0.6), (cx - s * 0.6, cy + s * 0.6)], True, "DIM")
        elif kind == "runout":
            self.line((cx - s, cy - s), (cx + s, cy + s), "DIM"); self.arrow((cx + s, cy + s), (1, 1), "DIM", length=2.0, width=0.4)
        elif kind == "cyl":
            self.circle((cx, cy), s * 0.8, "DIM"); self.line((cx - s * 1.6, cy - s * 0.9), (cx - s * 0.6, cy + s * 0.9), "DIM"); self.line((cx + s * 0.6, cy - s * 0.9), (cx + s * 1.6, cy + s * 0.9), "DIM")
        elif kind == "par":
            self.line((cx - s, cy - s), (cx + s * 0.4, cy + s * 0.8), "DIM"); self.line((cx - s * 0.4, cy - s * 0.8), (cx + s, cy + s), "DIM")
        elif kind == "conc":
            self.circle((cx, cy), s * 0.4, "DIM"); self.circle((cx, cy), s * 0.95, "DIM")
        self.text(tol, ((xs[1] + xs[2]) / 2, y), h=h, align="MC")
        if datum:
            self.text(datum, ((xs[2] + xs[3]) / 2, y), h=h, align="MC")
        return xs[-1], y

    def datum_flag(self, p, letter, direction=(0, -1), stem=6.0):
        p = np.array(p, float); d = np.array(direction, float); d /= np.linalg.norm(d)
        b = p + d * stem
        self.line(p, b, "DIM")
        self.arrow(p, -d, length=2.5, width=1.2)
        c = b + d * 3.0
        self.rect(c[0] - 3, c[1] - 3, c[0] + 3, c[1] + 3, "DIM")
        self.text(letter, c, h=3.5, align="MC")

    # ---------- section marks ----------
    def cut_marks(self, p0, p1, letter, arrow_dir):
        p0 = np.array(p0, float); p1 = np.array(p1, float)
        d = p1 - p0; d /= np.linalg.norm(d)
        t = 6.0
        for p in (p0, p1):
            self.line(p, p + d * (t if p is p0 else -t), "CUTLINE")
        ad = np.array(arrow_dir, float); ad /= np.linalg.norm(ad)
        for p, off in ((p0, -d), (p1, d)):
            q = p + off * 0.0
            self.line(q, q + ad * 8, "CUTLINE")
            self.arrow(q + ad * 8, ad, "CUTLINE", length=3.5, width=0.9)
            self.text(letter, q + ad * 12 + off * 0.0, h=4.0, align="MC")

    def view_label(self, p, text, scale_text=None):
        self.text(text, p, h=4.0, align="BC")
        if scale_text:
            self.text(scale_text, (p[0], p[1] - 5.5), h=3.0, align="BC")

    # ---------- sheet furniture ----------
    def frame(self, meta):
        W, H = self.W, self.H
        self.rect(0, 0, W, H, "BORDER") if False else None
        self.rect(20, 10, W - 10, H - 10, "BORDER")
        self.rect(5, 5, W - 5, H - 5, "TITLE")
        # zone ticks
        for i in range(1, 8):
            x = 20 + (W - 30) * i / 8
            self.line((x, H - 10), (x, H - 5), "TITLE"); self.line((x, 10), (x, 5), "TITLE")
            self.text(str(i), (x - (W - 30) / 16, H - 7.5), h=2.5, align="MC")
        for j, ch in enumerate("ABCD"):
            y = 10 + (H - 20) * (j + 1) / 4
            self.line((5, y), (20, y), "TITLE") if j < 3 else None
        for j, ch in enumerate("DCBA"):
            self.text(ch, (12.5, 10 + (H - 20) * (j + 0.5) / 4), h=3.0, align="MC")
        # title block 180 x 42 bottom right
        x1, y0 = W - 10, 10
        x0 = x1 - 180
        top = y0 + 42
        self.rect(x0, y0, x1, top, "TITLE")
        rows = [10, 20, 31]                       # y offsets of row separators from y0
        for r in (10, 20, 31):
            self.line((x0, y0 + r), (x1, y0 + r), "TITLE")
        def cell(x, y, w, h, cap, val, vh=3.5):
            self.text(cap, (x + 1.2, y + h - 2.0), h=1.9, align="ML")
            self.text(val, (x + 2.0, y + (h - 3.0) / 2), h=vh, align="ML")
        # row 4 (top, 31..42): title | dwg no
        self.line((x0 + 110, y0 + 31), (x0 + 110, top), "TITLE")
        cell(x0, y0 + 31, 110, 11, "TITLE", meta["title"], 5.0)
        cell(x0 + 110, y0 + 31, 70, 11, "DRAWING NO.", meta["dwg_no"], 4.5)
        # row 3 (20..31): material | finish | mass
        for xx in (x0 + 70, x0 + 130):
            self.line((xx, y0 + 20), (xx, y0 + 31), "TITLE")
        cell(x0, y0 + 20, 70, 11, "MATERIAL", meta["material"], 3.2)
        cell(x0 + 70, y0 + 20, 60, 11, "FINISH / PROCESS", meta["finish"], 3.0)
        cell(x0 + 130, y0 + 20, 50, 11, "MASS (CAD)", meta["mass"], 3.2)
        # row 2 (10..20): scale | sheet | rev | units
        for xx in (x0 + 40, x0 + 90, x0 + 120):
            self.line((xx, y0 + 10), (xx, y0 + 20), "TITLE")
        cell(x0, y0 + 10, 40, 10, "SCALE", meta["scale"], 3.5)
        cell(x0 + 40, y0 + 10, 50, 10, "SHEET", meta["sheet"], 3.5)
        cell(x0 + 90, y0 + 10, 30, 10, "REV", meta.get("rev", "A"), 3.5)
        cell(x0 + 120, y0 + 10, 60, 10, "UNITS / PROJECTION", "mm / 3rd angle", 3.0)
        # row 1 (0..10): drawn | date | checked | company
        for xx in (x0 + 40, x0 + 90, x0 + 120):
            self.line((xx, y0), (xx, y0 + 10), "TITLE")
        cell(x0, y0, 40, 10, "DRAWN", "Claude", 3.2)
        cell(x0 + 40, y0, 50, 10, "DATE", "2026-12-17", 3.2)
        cell(x0 + 90, y0, 30, 10, "CHECKED", "-", 3.2)
        cell(x0 + 120, y0, 60, 10, "PROJECT", "Desk Furuta pendulum", 3.0)
        # projection symbol (third angle) left of title block
        cx, cy = x0 - 28, y0 + 14
        self.poly([(cx - 14, cy - 5), (cx - 14, cy + 5), (cx - 4, cy + 3), (cx - 4, cy - 3)], True, "TITLE")
        self.line((cx - 4, cy - 3), (cx - 14, cy - 5), "TITLE") if False else None
        self.circle((cx + 8, cy), 5, "TITLE"); self.circle((cx + 8, cy), 3, "TITLE")
        self.line((cx - 17, cy), (cx + 14, cy), "CENTER")
        self.text("THIRD ANGLE", (cx - 3, cy - 11), h=2.2, align="MC")
        # revision table top right
        rx1, ry1 = W - 10, H - 10
        rx0 = rx1 - 120
        self.rect(rx0, ry1 - 22, rx1, ry1, "TITLE")
        self.line((rx0, ry1 - 6), (rx1, ry1 - 6), "TITLE"); self.line((rx0, ry1 - 14), (rx1, ry1 - 14), "TITLE")
        self.line((rx0 + 12, ry1 - 22), (rx0 + 12, ry1), "TITLE"); self.line((rx1 - 28, ry1 - 22), (rx1 - 28, ry1), "TITLE")
        self.text("REV", (rx0 + 6, ry1 - 3), h=2.4, align="MC"); self.text("DESCRIPTION", (rx0 + 50, ry1 - 3), h=2.4, align="MC"); self.text("DATE", (rx1 - 14, ry1 - 3), h=2.4, align="MC")
        self.text("A", (rx0 + 6, ry1 - 10), h=2.8, align="MC"); self.text("First release (design v4)", (rx0 + 14, ry1 - 10), h=2.6, align="ML"); self.text("2026-12-17", (rx1 - 26, ry1 - 10), h=2.6, align="ML")
        # general notes above title block
        notes = meta.get("notes", [])
        gx, gy = x0, top + 4 + 3.3 * (len(notes) - 1)
        if notes:
            self.text("NOTES", (x0, top + 4 + 3.3 * len(notes) + 2.5), h=2.8, align="ML")
        for i, ln in enumerate(notes):
            self.text(ln, (x0, top + 4 + 3.3 * (len(notes) - 1 - i)), h=2.5, align="ML")

    def save(self, path):
        self.doc.saveas(path)
