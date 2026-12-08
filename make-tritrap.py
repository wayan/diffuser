"""make-tritrap.py

    Geometric Model Generation for a three vane trap
"""

import os, sys, math, time, traceback, FreeCAD, Part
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
        if not shp.Faces:
            raise ValueError(f"part {name} came out empty")
        flat = trap.unwrap(shp)
        flats[name] = flat.copy()
        Part.show( g.add(flat).translate(offset), f"{name}-u" )

    print("Unwrapped part dimensions (x × y mm):")
    for name, flat in flats.items():
        bb = flat.BoundBox
        print(f"  {name:12} {bb.XLength:7.1f} × {bb.YLength:7.1f}")
    return flats

# where the cutting paths are written
OUT_DIR = os.path.dirname(os.path.abspath(__file__))

# material the flat parts are nested on: rolls this wide, in mm, each on its own, or
# with none, sheets of SHEET, width × height in mm
ROLL_WIDTHS = (610, 1015)
BEAM_SEARCH = False   # search for a better order of parts than the fixed rules give
BEAM_WIDTH = 3        # partial layouts kept at each step of the search for the order of parts
BEAM_TIMEOUT = 15*60  # seconds all the searches together may take, split evenly; each stops with the best found
SHEET = (1000, 700)
# nest the flat parts; besides, with SINGLE_PART, that part alone on a sheet of its
# own, SINGLE_BORDER mm round it
NEST = False
SINGLE_PART = "top1"     # the first top pie slice
SINGLE_BORDER = 10

def nest_angles(name):
    """Angles a part may be nested at: the disc looks the same at any, the nearly
    rectangular vanes go square, the curved parts in finer steps."""
    if name == "topCenter":
        return [0]
    if name.startswith("vane"):
        return every(90)
    return every(5)

RED, BLUE = (255, 0, 0), (0, 0, 255)

# on the roll, the parts this many, nearest this far from its start, in mm, are blue in
# the PDF, the others red
BLUE_COUNT, BLUE_AT = 2, 500

def roll_colors(shapes, count=BLUE_COUNT, at=BLUE_AT):
    """The colors of the shapes nested on the roll, in a PDF: the count whose middles
    lie nearest at mm along the roll, from its start, y = 0, blue; the others red."""
    nearest = sorted(range(len(shapes)), key=lambda k: abs(shapes[k].BoundBox.Center.y - at))[:count]
    return [BLUE if k in nearest else RED for k in range(len(shapes))]

def show_single(trap, flats, name=SINGLE_PART, border=SINGLE_BORDER):
    """Show the flat part name on a sheet of its own, below the assembled model: the
    sheet its bounding box and border mm round it, outlined; write its cutting
    paths, the drawing the sheet, to tritrap-<name>.svg and .pdf; print the sheet's size.
    Turned first, in 1° steps, to the angle giving the smallest sheet, by area."""
    c = flats[name].BoundBox.Center
    def turned(a): return flats[name].copy().rotate(c, vec(0, 0, 1), a)
    def area(a):
        b = turned(a).BoundBox
        return (b.XLength + 2*border)*(b.YLength + 2*border)
    angle = min(range(180), key=area)
    flat = turned(angle)
    bb = flat.BoundBox
    w, h = bb.XLength + 2*border, bb.YLength + 2*border
    corner = vec(0, -trap.P.width - h)                       # the sheet's, below the model
    placed = flat.copy().translate(corner + vec(border - bb.XMin, border - bb.YMin))
    Part.show(Part.makePolygon([corner + vec(x, y) for x, y in ((0, 0), (w, 0), (w, h), (0, h), (0, 0))]),
              f"{name}-sheet")
    Part.show(placed, f"{name}-on-sheet")
    path = os.path.join(OUT_DIR, f"tritrap-{name}")
    export_svg([placed], path + ".svg", size=(w, h), origin=(corner.x, corner.y))
    export_pdf([placed], path + ".pdf", size=(w, h), origin=(corner.x, corner.y))
    print(f"{name} on a sheet of its own, turned {angle}°: {w:.1f} × {h:.1f} mm, the part {bb.XLength:.1f} × {bb.YLength:.1f} mm "
          f"with {border} mm round it; cutting paths written to {path}.svg and .pdf")

def rounded_square(corner, side, r):
    """A square side mm, its lower left corner at corner, in the XY plane, its corners
    rounded r, as a face."""
    x0, y0, x1, y1 = corner.x, corner.y, corner.x + side, corner.y + side
    h = r*(1 - 1/math.sqrt(2))                  # a rounded corner's middle in from its corner
    def arc(a, m, b): return Part.Arc(vec(*a), vec(*m), vec(*b)).toShape()
    return Part.Face(Part.Wire([
        Part.makeLine(vec(x0 + r, y0), vec(x1 - r, y0)), arc((x1 - r, y0), (x1 - h, y0 + h), (x1, y0 + r)),
        Part.makeLine(vec(x1, y0 + r), vec(x1, y1 - r)), arc((x1, y1 - r), (x1 - h, y1 - h), (x1 - r, y1)),
        Part.makeLine(vec(x1 - r, y1), vec(x0 + r, y1)), arc((x0 + r, y1), (x0 + h, y1 - h), (x0, y1 - r)),
        Part.makeLine(vec(x0, y1 - r), vec(x0, y0 + r)), arc((x0, y0 + r), (x0 + h, y0 + h), (x0 + r, y0))]))

def export_flat(flats, gap=10):
    """Write all the flat parts, side by side in a row gap mm apart, to
    tritrap-flat.svg, a sheet as big as they take; no nesting."""
    shapes, x = [], 0
    for flat in flats.values():
        bb = flat.BoundBox
        shapes.append(flat.copy().translate(vec(x - bb.XMin, -bb.YMin)))
        x += bb.XLength + gap
    path = os.path.join(OUT_DIR, "tritrap-flat.svg")
    w, h = export_svg(shapes, path)
    print(f"all flat parts in a row, {w:.0f} × {h:.0f} mm, written to {path}")

def show_test_cut(trap, count=2, side=25.4, gap=5, r=3, border=5):
    """A test for the cutter, apart from the trap: count squares side mm, an inch,
    gap mm apart in a row, their corners rounded r; shown left of the model, and
    written to test-cut.pdf only, the drawing them and border mm round them."""
    squares = [rounded_square(vec(-trap.P.width - count*side - (count - 1)*gap + k*(side + gap), 0), side, r)
               for k in range(count)]
    test = Part.makeCompound(squares)
    Part.show(test, "test-cut")
    path = os.path.join(OUT_DIR, "test-cut.pdf")
    bb = test.BoundBox
    w, h = export_pdf(squares, path, size=(bb.XLength + 2*border, bb.YLength + 2*border),
                      origin=(bb.XMin - border, bb.YMin - border))
    print(f"test cut: {count} squares {side} mm, {gap} mm apart, corners rounded {r} mm; "
          f"{w:.1f} × {h:.1f} mm with {border} mm round them, written to {path}")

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

def show_nested_on_roll(trap, flats, width, at=0, scores=("top", "centroid")):
    """Nest the flat parts on a roll width mm wide for each rule ordering them and
    each way of scoring their places, print the length each needs, and show the
    shortest layout below the assembled model, at mm to the right, the used length
    of the roll outlined; write its cutting paths to tritrap-nested-<width>.svg and .pdf."""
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
    base = os.path.join(OUT_DIR, f"tritrap-nested-{width}")
    export_svg([p.shape for p in placed], base + ".svg", size=(width, length))
    shapes = [p.shape for p in placed]
    export_pdf(shapes, base + ".pdf", size=(width, length), color=roll_colors(shapes))
    blue = [p.name for p, c in zip(placed, roll_colors(shapes)) if c == BLUE]
    print(f"  blue in the PDF, nearest {BLUE_AT} mm along the roll: {', '.join(blue)}")
    print(f"  cutting paths written to {base}.svg and .pdf")
    corner = vec(at, -trap.P.width - length)
    Part.show(Part.makePolygon([corner + vec(x, y) for x, y in
                                ((0, 0), (width, 0), (width, length), (0, length), (0, 0))]), f"roll{width}")
    for p in placed:
        Part.show(p.shape.translate(corner), f"{p.name}-n{width}")
    print(f"  order: {' '.join(p.name for p in placed)}")
    print(f"Roll needed: {length:.0f} mm long, {width} mm wide (ordered by {order}, scored by {score})")

def do_stuff(doc):
    P = model.Params()
    trap = model.Model(doc, P)

    for name, shp in trap_parts(trap).items():
        Part.show( shp, name )
    flats = show_unwrapped(trap)
    export_flat(flats)
    show_test_cut(trap)
    if SINGLE_PART:
        show_single(trap, flats)
    if not NEST:
        return
    if ROLL_WIDTHS:
        at = 0
        for width in ROLL_WIDTHS:     # side by side
            show_nested_on_roll(trap, flats, width, at)
            at += width + 100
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
