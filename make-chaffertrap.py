"""make-chaffertrap.py

    Geometric Model Generation for a chaffer trap
"""

import os, sys, traceback, FreeCAD, Part
sys.path.append(os.path.join(os.path.dirname(__file__), "lib"))

import chaffertrap.model as model
from diffuser.util import vec, Y, Z, O
from diffuser.grid import Grid

def trap_parts(trap):
    """All parts of the trap by name, in their assembled position."""
    side1, side2 = trap.sideParts
    return {"bottom": trap.bottomPart, "top": trap.topPart, "side1": side1, "side2": side2}

def flat_parts(trap):
    """All parts of the trap by name, as cut from the sheet: the side parts as drawn
    before wrapping them onto the cylinder."""
    return {"bottom": trap.bottomPart, "top": trap.topPart, "side1": trap.sideFlat, "side2": trap.sideFlat}

def lay_flat(shp):
    """A flat part turned into the XY plane at z=0."""
    flat = shp.copy()
    rot = FreeCAD.Rotation(shp.Faces[0].normalAt(0, 0), Z)
    flat.Placement = FreeCAD.Placement(O, rot).multiply(flat.Placement)
    return flat.translate(vec(z=-flat.BoundBox.ZMin))

def show_flat(trap):
    """Show every part laid flat, side by side, clear of the assembled model, and
    print the size of each."""
    g = Grid()
    offset = Y*2*trap.P.diameter     # past the assembled model's footprint
    sizes = {}
    for name, shp in flat_parts(trap).items():
        flat = lay_flat(shp)
        sizes[name] = flat.BoundBox
        Part.show( g.add(flat).translate(offset), f"{name}-u" )

    print("Flat part dimensions (x × y mm):")
    for name, bb in sizes.items():
        print(f"  {name:8} {bb.XLength:7.1f} × {bb.YLength:7.1f}")

def do_stuff(doc):
    P = model.Params()
    trap = model.Model(doc, P)

    for name, shp in trap_parts(trap).items():
        Part.show( shp, name )
    show_flat(trap)


doc = FreeCAD.newDocument()
FreeCAD.setActiveDocument(doc.Name)

try:
    do_stuff(doc)
except Exception:
    print(traceback.format_exc())
    sys.exit()

print(f"Closing document: {doc.Label}")
print("Quitting FreeCAD application...")
