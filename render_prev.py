import os, sys, glob, importlib
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
import ezdxf
from ezdxf.addons.drawing import RenderContext, Frontend
from ezdxf.addons.drawing.matplotlib import MatplotlibBackend
from ezdxf.addons.drawing.config import Configuration, BackgroundPolicy, ColorPolicy
def render(dxf, png, dpi=130, win=None):
    doc = ezdxf.readfile(dxf); msp = doc.modelspace()
    fig = plt.figure(figsize=(16.54, 11.69)); ax = fig.add_axes([0,0,1,1])
    cfg = Configuration(background_policy=BackgroundPolicy.WHITE, color_policy=ColorPolicy.BLACK, lineweight_scaling=1.0, min_lineweight=0.3)
    Frontend(RenderContext(doc), MatplotlibBackend(ax), config=cfg).draw_layout(msp)
    x0,y0,x1,y1 = win or (0,0,420,297)
    ax.set_xlim(x0,x1); ax.set_ylim(y0,y1); ax.set_aspect("equal"); ax.axis("off")
    fig.savefig(png, dpi=dpi); plt.close(fig)
def run(names=None, dpi=130, win=None):
    sys.path.insert(0, os.getcwd())
    import drawlib, make_drawings as md
    importlib.reload(drawlib); importlib.reload(md)
    os.makedirs("drawings", exist_ok=True); os.makedirs(".cache", exist_ok=True)
    for name, fn in md.SHEETS:
        if names and not any(n in name for n in names): continue
        S = fn(); S.save(f"drawings/{name}.dxf"); render(f"drawings/{name}.dxf", f".cache/prev_{name}.png", dpi, win)
        print("built", name)
