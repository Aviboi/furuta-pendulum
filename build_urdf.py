"""Build furuta_urdf/ (URDF + STL meshes) from furuta_cad.py.  Run: python build_urdf.py   (needs cadquery, numpy)
Masses come from the PARTS table (CAD volume x density, or a stated mass); inertias are integrated from the CAD solids.
Motor rotor: mass 55 g and Izz 2.9e-5 kg m^2 are ESTIMATES (thin-shell, Ixx=Iyy from the same shell); everything else from the CAD."""
import os, shutil, runpy
import numpy as np, cadquery as cq
import xml.etree.ElementTree as ET
ns = runpy.run_path("furuta_cad.py", run_name="furuta_cad")
PARTS, z_arm, zs = ns["PARTS"], ns["z_arm"], ns["zs"]
ns["export_all"](".")
shp = {n: (v[0].val() if hasattr(v[0], "val") else v[0]) for n, v in PARTS.items()}
mp = {}
for n, (s, g, mat, d, ms, col) in PARTS.items():
    sh = shp[n]; V = sh.Volume(); m = (ms if ms else d * V / 1000.0) / 1000.0
    c = sh.centerOfMass(sh)
    I = (m / V) * np.array(cq.Shape.matrixOfInertia(sh)) * 1e-6
    mp[n] = dict(group=g, m=m, com=np.array([c.x, c.y, c.z]) * 1e-3, I=I)
m_r, h_r = mp["motor_rotor"]["m"], (ns["mot_h"] - 12.0) * 1e-3
mp["motor_rotor"]["I"] = np.diag([2.9e-5/2 + m_r*h_r**2/12, 2.9e-5/2 + m_r*h_r**2/12, 2.9e-5])
origins = {"base": np.zeros(3), "arm": np.array([0, 0, z_arm*1e-3]), "pend": np.array([0, 0, zs*1e-3])}
def link_inertial(group):
    ps = [p for p in mp.values() if p["group"] == group]
    M = sum(p["m"] for p in ps); C = sum(p["m"]*p["com"] for p in ps) / M; I = np.zeros((3, 3))
    for p in ps:
        r = p["com"] - C; I += p["I"] + p["m"] * (np.dot(r, r) * np.eye(3) - np.outer(r, r))
    return M, C - origins[group], I
os.makedirs("furuta_urdf/meshes", exist_ok=True)
for n in PARTS: shutil.copy(f"parts/{n}.stl", f"furuta_urdf/meshes/{n}.stl")
coll = {"base": ["base_disc", "pedestal"], "arm": ["arm"], "pend": ["spindle", "hub", "rod"]}
links = {"base": "base_link", "arm": "arm_link", "pend": "pendulum_link"}
f = lambda x: f"{x:.9g}"
robot = ET.Element("robot", name="furuta_pendulum")
ET.SubElement(ET.SubElement(robot, "mujoco"), "compiler", meshdir=".", balanceinertia="false", discardvisual="false", fusestatic="false")
ET.SubElement(robot, "link", name="world")
for g, ln in links.items():
    M, C, I = link_inertial(g)
    L_ = ET.SubElement(robot, "link", name=ln); inn = ET.SubElement(L_, "inertial")
    ET.SubElement(inn, "origin", xyz=" ".join(f(x) for x in C), rpy="0 0 0"); ET.SubElement(inn, "mass", value=f(M))
    ET.SubElement(inn, "inertia", ixx=f(I[0,0]), ixy=f(I[0,1]), ixz=f(I[0,2]), iyy=f(I[1,1]), iyz=f(I[1,2]), izz=f(I[2,2]))
    for n in mp:
        if mp[n]["group"] != g: continue
        col = PARTS[n][5]
        for tag in ("visual", "collision"):
            if tag == "collision" and n not in coll[g]: continue
            e = ET.SubElement(L_, tag, name=f"{n}_{tag}")
            ET.SubElement(e, "origin", xyz=" ".join(f(-x) for x in origins[g]), rpy="0 0 0")
            ET.SubElement(ET.SubElement(e, "geometry"), "mesh", filename=f"meshes/{n}.stl", scale="0.001 0.001 0.001")
            if tag == "visual":
                mt = ET.SubElement(e, "material", name=f"{n}_mat"); ET.SubElement(mt, "color", rgba=f"{col[0]:.2f} {col[1]:.2f} {col[2]:.2f} 1")
def joint(name, typ, parent, child, xyz=None, axis=None, damping=None):
    j = ET.SubElement(robot, "joint", name=name, type=typ)
    ET.SubElement(j, "parent", link=parent); ET.SubElement(j, "child", link=child)
    if xyz is not None: ET.SubElement(j, "origin", xyz=" ".join(f(x) for x in xyz), rpy="0 0 0")
    if axis: ET.SubElement(j, "axis", xyz=axis)
    if damping: ET.SubElement(j, "dynamics", damping=damping, friction="0")
joint("world_fixed", "fixed", "world", "base_link")
joint("arm_joint", "continuous", "base_link", "arm_link", origins["arm"], "0 0 1", "0.0005")
joint("pendulum_joint", "continuous", "arm_link", "pendulum_link", origins["pend"] - origins["arm"], "1 0 0", "0.00002")
ET.indent(robot); ET.ElementTree(robot).write("furuta_urdf/furuta.urdf", xml_declaration=True, encoding="utf-8")
print("furuta_urdf/furuta.urdf written")
