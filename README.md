# Desk Furuta pendulum (design v4)

Desk-sized rotary inverted pendulum driven by a GM4108H gimbal motor (slip ring, ESP32 + SimpleFOC Mini, MT6701 pendulum encoder).

| Path | What |
|---|---|
| `furuta_cad.py` | Parametric CadQuery model (mm); `python furuta_cad.py` style export via `export_all` |
| `parts/`, `furuta_assembly.step` | STEP and STL per part, and the full assembly |
| `build_urdf.py`, `furuta_urdf/` | URDF with CAD-integrated inertias and meshes |
| `furuta_ws/` | ROS 2 Jazzy package `furuta_description` (xacro, ros2_control, Gazebo Harmonic launch, controller node) |
| `furuta_sim.py` | Nonlinear sim: energy swing-up + LQR |
| `drawlib.py`, `make_drawings.py`, `render_prev.py` | Engineering drawing generator (ezdxf) |
| `drawings/` | 10 sheets, A3, third angle: `.dwg` (R2000) and `.dxf` |
| `guide/` | LaTeX BOM and manufacturing guide (`.tex`, `.pdf`) |
| `urdf_swingup_test.png`, `gazebo_swingup_test.png`, `furuta_gz_log.csv` | Simulation results (MuJoCo and Gazebo) |

Scripts expect to run from the repository root. Dependencies: cadquery, numpy, scipy, ezdxf, matplotlib, mujoco (see `environment.lock.json`); LibreDWG's `dxf2dwg` for DWG output.

Caveats: vendor parts (motor, slip ring, ESP32, boards) are envelope models; check the open data conflicts listed in the guide before ordering or machining. Gazebo run had no sensor noise.
