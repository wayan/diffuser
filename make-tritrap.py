"""make-tritrap.py

    Geometric Model Generation for a three vane trap
"""

import os, sys, time, traceback, FreeCAD, Part
sys.path.append(os.path.join(os.path.dirname(__file__), "lib"))

import tritrap.model as model
from diffuser.util import vec, Y
from diffuser.grid import Grid
from diffuser.nest import nest, nest_on_roll, nest_on_roll_beam, every, ORDERS
from diffuser.cutfile import export_svg, export_pdf

def trap_parts(trap):
    """All parts of the trap by name, in their assembled position."""
    parts = {}
    for i, vane in enumerate(trap.vaneParts, 1):
        parts[f"vane{i}"] = vane
    for i, funnel in enumerate(trap.funnelParts, 1):
        parts[f"funnel{i}"] = funnel
    center, *slices = trap.topParts
    parts["topCenter"] = center
    for i, s in enumerate(slices, 1):
        parts[f"top{i}"] = s
    return parts

def show_unwrapped(trap):
    """Show every part laid flat in the XY plane, side by side, clear of the
    assembled model, and print the size of each. Returns the flat parts by name."""
    g = Grid()
    offset = Y*trap.P.width     # past the assembled model's footprint
    flats = {}
    for name, shp in trap_parts(trap).items():
        flat = trap.unwrap(shp)
        flats[name] = flat.copy()
        Part.show( g.add(flat).translate(offset), f"{name}-u" )

    print("Unwrapped part dimensions (x × y mm):")
    for name, flat in flats.items():
        bb = flat.BoundBox
        print(f"  {name:12} {bb.XLength:7.1f} × {bb.YLength:7.1f}")
    return flats

# material the flat parts are nested on: a roll this wide, in mm, or with None,
# sheets of SHEET, width × height in mm
# where the cutting paths are written
OUT_DIR = os.path.dirname(os.path.abspath(__file__))

ROLL_WIDTH = 610
BEAM_SEARCH = False   # search for a better order of parts than the fixed rules give
BEAM_WIDTH = 3        # partial layouts kept at each step of the search for the order of parts
BEAM_TIMEOUT = 15*60  # seconds all the searches together may take, split evenly; each stops with the best found
SHEET = (1000, 700)

def nest_angles(name):
    """Angles a part may be nested at: the disc looks the same at any, the nearly
    rectangular vanes go square, the curved parts in finer steps."""
    if name == "topCenter":
        return [0]
    if name.startswith("vane"):
        return every(90)
    return every(5)

def show_nested(trap, flats, sheet=SHEET):
    """Show the flat parts nested on sheets, below the assembled model, the sheets
    side by side and outlined."""
    w, h = sheet
    placed, unplaced = nest([(name, flat, nest_angles(name)) for name, flat in flats.items()], w, h)
    sheets = 1 + max((p.sheet for p in placed), default=-1)

    for k in range(sheets):
        base = os.path.join(OUT_DIR, f"tritrap-nested-sheet{k + 1}")
        shapes = [p.shape for p in placed if p.sheet == k]
        export_svg(shapes, base + ".svg", size=sheet)
        export_pdf(shapes, base + ".pdf", size=sheet)
        print(f"  cutting paths of sheet {k + 1} written to {base}.svg and .pdf")

    def at(k): return vec(k*(w + 100), -trap.P.width - h)    # corner of sheet k
    for k in range(sheets):
        Part.show(Part.makePolygon([at(k) + vec(x, y) for x, y in ((0, 0), (w, 0), (w, h), (0, h), (0, 0))]),
                  f"sheet{k + 1}")
    for p in placed:
        Part.show(p.shape.translate(at(p.sheet)), f"{p.name}-n")

    print(f"Nested on {sheets} sheet(s) of {w} × {h} mm")
    if unplaced:
        print("  too big for a sheet:", ", ".join(unplaced))

def show_nested_on_roll(trap, flats, width=ROLL_WIDTH, scores=("top", "centroid")):
    """Nest the flat parts on a roll for each rule ordering them and each way of
    scoring their places, print the length each needs, and show the shortest
    layout below the assembled model, the used length of the roll outlined."""
    items = [(name, flat, nest_angles(name)) for name, flat in flats.items()]
    results = {}
    for order in ORDERS:
        for score in scores:
            results[order, score] = nest_on_roll(items, width, score=score, order=order)

    print(f"Nested on a roll {width} mm wide (mm of length; ordered by, scored by):")
    print(f"  {'':10}" + "".join(f"{score:>10}" for score in scores))
    for order in ORDERS:
        print(f"  {order:10}" + "".join(f"{results[order, score][1]:10.0f}" for score in scores))

    # search for a better order, completing partial layouts by each score's best rule
    # parts differing only in their number are alike, their order among them doesn't matter
    kinds = [(name, flat, angles, name.rstrip("0123456789")) for name, flat, angles in items]
    searched = []
    for score in scores if BEAM_SEARCH else ():
        order = min(ORDERS, key=lambda o: results[o, score][1])
        t = time.monotonic()
        results["beam " + order, score] = nest_on_roll_beam(
            kinds, width, beam=BEAM_WIDTH, score=score, order=order, timeout=BEAM_TIMEOUT/len(scores))
        searched.append(f"{results['beam ' + order, score][1]:.0f} mm scored by {score} "
                        f"({time.monotonic() - t:.0f} s)")
    if searched:
        print("  beam search: " + ", ".join(searched))

    (order, score), (placed, length) = min(results.items(), key=lambda r: r[1][1])
    base = os.path.join(OUT_DIR, "tritrap-nested")
    export_svg([p.shape for p in placed], base + ".svg", size=(width, length))
    export_pdf([p.shape for p in placed], base + ".pdf", size=(width, length))
    print(f"  cutting paths written to {base}.svg and .pdf")
    corner = vec(0, -trap.P.width - length)
    Part.show(Part.makePolygon([corner + vec(x, y) for x, y in
                                ((0, 0), (width, 0), (width, length), (0, length), (0, 0))]), "roll")
    for p in placed:
        Part.show(p.shape.translate(corner), f"{p.name}-n")
    print(f"  order: {' '.join(p.name for p in placed)}")
    print(f"Roll needed: {length:.0f} mm long, {width} mm wide (ordered by {order}, scored by {score})")

def do_stuff(doc):
    P = model.Params()
    trap = model.Model(doc, P)

    for name, shp in trap_parts(trap).items():
        Part.show( shp, name )
    flats = show_unwrapped(trap)
    if ROLL_WIDTH:
        show_nested_on_roll(trap, flats)
    else:
        show_nested(trap, flats)


doc = FreeCAD.newDocument()
FreeCAD.setActiveDocument(doc.Name)

try:
    do_stuff(doc)
except Exception:
    print(traceback.format_exc())
    sys.exit()

print(f"Closing document: {doc.Label}")
print("Quitting FreeCAD application...")
