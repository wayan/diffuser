"""make-diffuser.py

    Geometric Model Generation for a Camera Flash diffuser
"""

import os, sys, math, traceback, FreeCAD, Part
sys.path.append(os.path.join(os.path.dirname(__file__), "lib"))

import diffuser.model as model
import diffuser.util as du
from diffuser.util import X, Y
from diffuser.grid import Grid
from diffuser.baffle import Baffle
from diffuser.baffle_params import BaffleParams
from diffuser.cutfile import export_pdf

# what's shown, held back and shown in order at the end, by show_all: the parts in 3D
# first, then everything laid flat, named flat-..., then the rest, edges, rulings, the
# view and such, for reference
_shown = {"3d": [], "flat": [], "aux": []}

def show(shape, name, kind="aux"):
    """Hold the shape back, to be shown as name by show_all among its kind: "3d", a part
    in place, "flat", one laid flat, named flat-name, or "aux", the rest. A copy: the
    shape may be moved on after."""
    _shown[kind].append((shape.copy(), "flat-" + name if kind == "flat" else name))

def show_all():
    """Show what's held back: the 3D parts first, then the flat ones, then the rest."""
    for kind in ("3d", "flat", "aux"):
        for shape, name in _shown[kind]:
            Part.show( shape, name )
        _shown[kind].clear()

def diffuser_parts(diff):
    """All parts of the diffuser by name, in their assembled position; the cover
    whole, it's cut in two laid flat."""
    parts = {
        "diffuser": diff.diffuser,
        "cover": diff.cover,
        "back-plate": diff.back_plate_complete,
    }
    if diff.P.withBib:
        parts.update({"bib": diff.bib, "bib-side": diff.bib_side_face})
    return parts

def flat_parts(diff, parts):
    """All parts but the cover laid flat by name; see show_cover_flat for it."""
    flats = {name: diff.unwrap(shp, name=name) for name, shp in parts.items() if name != "cover"}
    return {name: flat for name, flat in flats.items() if flat is not None}

def show_cover_flat(diff, at):
    """Show the cover laid flat and uncut, with the lines it's cut along, and beside
    it its two halves, all in the same placement, so the cut can be checked; at is
    where the uncut one goes."""
    flat = diff.cover_flat
    bb = flat.BoundBox
    move = at - FreeCAD.Vector(bb.XMin, bb.YMin, 0)
    show( flat.copy().translate(move), "cover", "flat" )
    for name, line in diff.cover_flat_guides["lines"].items():
        show( line.common(Part.Face(Part.makePolygon([
            FreeCAD.Vector(bb.XMin, bb.YMin), FreeCAD.Vector(bb.XMax, bb.YMin),
            FreeCAD.Vector(bb.XMax, bb.YMax), FreeCAD.Vector(bb.XMin, bb.YMax),
            FreeCAD.Vector(bb.XMin, bb.YMin)]))).translate(move), f"cover-{name}", "flat" )
    try:
        slits, tabs = diff.cover_flat_halves
    except ValueError as e:     # the uncut cover and its lines are shown, to see why
        print(f"warning: {e}")
        return
    step = X*(bb.XLength + 50)
    for i, (name, half) in enumerate((("cover-slits", slits), ("cover-tabs", tabs)), 1):
        # outlines only, what's cut: each face's outer wire and holes, no inner edges
        print(f"{name}: {len(half.Faces)} face(s), {len(half.Wires)} outline(s)")
        show( Part.makeCompound(half.Wires).translate(move + i*step), name, "flat" )

def show_view(diff):
    """Show what the lens sees, with its margins, and its corner lines, for
    reference; print its angles and check the diffuser's front rim against it."""
    P, view = diff.P, diff.view
    show( diff.view_solid, "view" )
    show( Part.makeCompound(view.corner_lines(300, P.viewMarginAngle, P.viewMarginOffset)), "view-corners" )
    h, v = view.angles
    print(f"view: {h:.1f}° × {v:.1f}°, its tip {-view.tip.y:.1f} mm behind the lens's front; "
          f"margins {P.viewMarginAngle}°, {P.viewMarginOffset} mm")
    rim = diff.front_rim.discretize(Distance=1.0)
    clear = [view.clearance(p, P.viewMarginAngle, P.viewMarginOffset) for p in rim]
    seen = sum(c < 0 for c in clear)
    print(f"front rim: {'in view at ' + str(seen) + ' of ' + str(len(rim)) + ' points, ' if seen else ''}"
          f"closest {min(clear):.1f} mm outside the view with its margins, farthest {max(clear):.1f} mm")

def show_on_sheet(flat, name, at, width=400, height=300, step=1, folds=(), cut_color=(255, 0, 0),
                  fold_color=(0, 0, 255), margin=None, corner=None,
                  extra=None, extra_inset=12):
    """Lay the flat part on a sheet width × height mm, its corner at at: turned, in
    step degree steps, to the angle where it fits with the most room to spare, or,
    fitting at none, overflows least; shown with the sheet's outline, printed
    whether it fits, and written so to name.pdf beside this script, the page the
    sheet: its outlines, outer and holes, as cutting paths, a hairline in cut_color,
    see cutfile. folds: its fold lines, edges, turned and moved with it, drawn in
    fold_color, not cut. margin: the sheet sized to the part instead, width and height
    ignored: the part turned to where its bounding box is smallest, margin mm round it. corner:
    the part in the sheet's top left corner, corner mm in from its top and left, not
    in its middle. extra: another flat part, cut too, in the sheet's bottom right
    corner, extra_inset mm in from its bottom and right, as it is, not turned."""
    c = flat.BoundBox.Center

    def room(angle):
        """The room to spare at angle, the tighter way: negative where it overflows."""
        bb = flat.copy().rotate(c, FreeCAD.Vector(0, 0, 1), angle).BoundBox
        return min(width - bb.XLength, height - bb.YLength)
    def area(angle):
        """The bounding box's area at angle, negated: max picks the smallest."""
        bb = flat.copy().rotate(c, FreeCAD.Vector(0, 0, 1), angle).BoundBox
        return -bb.XLength*bb.YLength
    if margin is not None:
        room = area
    # every 5° first, then by step round the best: 45 tries, not 180
    coarse = max(range(0, 180, 5), key=room)
    angle = max((a % 180 for a in range(coarse - 4, coarse + 5, step)), key=room)
    spare = room(angle)
    placed = flat.copy().rotate(c, FreeCAD.Vector(0, 0, 1), angle)
    bb = placed.BoundBox
    if margin is not None:
        width, height = round(bb.XLength + 2*margin, 1), round(bb.YLength + 2*margin, 1)
        spare = margin
    if corner is not None:      # the PDF's y points up, like the model's: the top is at.y + height
        move = at + FreeCAD.Vector(corner - bb.XMin, height - corner - bb.YMax, 0)
    else:
        move = at + FreeCAD.Vector((width - bb.XLength)/2 - bb.XMin, (height - bb.YLength)/2 - bb.YMin, 0)
    placed.translate(move)
    lines = [f.copy().rotate(c, FreeCAD.Vector(0, 0, 1), angle).translate(move) for f in folds]
    extras = []
    if extra is not None:
        eb = extra.BoundBox
        extras.append(extra.copy().translate(at + FreeCAD.Vector(width - extra_inset - eb.XMax, extra_inset - eb.YMin, 0)))
        gap = placed.distToShape(extras[0])[0]
        print(f"{name}: the extra part in the bottom right corner, {eb.XLength:.1f} × {eb.YLength:.1f} mm, "
              + (f"{gap:.1f} mm from the part" if gap > 0 else "OVERLAPPING the part"))
    show( Part.makePolygon([at, at + FreeCAD.Vector(width, 0, 0), at + FreeCAD.Vector(width, height, 0),
                            at + FreeCAD.Vector(0, height, 0), at]), f"{name}-sheet", "flat" )
    show( placed, f"{name}-on-sheet", "flat" )
    if extras:
        show( extras[0], f"{name}-extra-on-sheet", "flat" )
    if lines:
        show( Part.makeCompound(lines), f"{name}-folds-on-sheet", "flat" )
    print(f"{name} on a {width} × {height} mm sheet: turned {angle}°, {bb.XLength:.1f} × {bb.YLength:.1f} mm, "
          + (f"fits, {spare:.1f} mm to spare" if spare >= 0 else f"DOESN'T FIT, {-spare:.1f} mm over"))
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), name + ".pdf")
    export_pdf([placed, *extras, *lines], path, size=(width, height), origin=(at.x, at.y),
               color=[tuple(cut_color)]*(1 + len(extras)) + [tuple(fold_color)]*len(lines))
    print(f"{name}: written to {path}")

def baffle_variants():
    """16 baffles, round holes, every combination of: a finer or coarser grid, pitch 3
    or 4 mm; the middle 5, 15, 25 or 35 % open; the holes growing steadily from the
    middle, gamma 1, or late, a dense middle plateau, gamma 3. The rest the defaults,
    web and smallest hole 1 mm. As (name, BaffleParams) pairs, named by baffle_name."""
    out = []
    for pitch in (3.0, 4.0):
        for f0 in (0.05, 0.15, 0.25, 0.35):
            for gamma in (1.0, 3.0):
                out.append(BaffleParams(pitch=pitch, f0=f0, gamma=gamma))
    return [(baffle_name(bp), bp) for bp in out]

def baffle_name(bp):
    """A baffle's name by its parameters: pitch, the middle's open percent, gamma, and
    hex where its holes are; say baffle-p3-f15-g1, baffle-p4-f05-g3-hex."""
    return (f"baffle-p{bp.pitch:g}-f{round(bp.f0*100):02d}-g{bp.gamma:g}"
            + ("-hex" if bp.hexHoles else ""))

def show_baffles(P, at, columns=4, gap=10):
    """Lay the baffle_variants out in a grid from at, columns across, gap mm apart; write
    each to its own PDF, name.pdf, the drawing it and its margin round it, and all of
    them, as laid out, to baffles.pdf; print which is which."""
    here = os.path.dirname(os.path.abspath(__file__))
    made = [(name, Baffle(bp)) for name, bp in baffle_variants()]
    shapes = [(name, b, b.shape()) for name, b in made]
    cw = max(s.BoundBox.XLength for _, _, s in shapes) + gap
    ch = max(s.BoundBox.YLength for _, _, s in shapes) + gap
    rows = -(-len(shapes)//columns)
    placed = []
    print(f" {'baffle':22} holes  pitch  middle open  gamma   holes, size")
    for k, (name, b, s) in enumerate(shapes):
        bb, m = s.BoundBox, b.P.margin
        export_pdf([s], os.path.join(here, name + ".pdf"), size=(bb.XLength + 2*m, bb.YLength + 2*m),
                   origin=(bb.XMin - m, bb.YMin - m), color=P.cutColor)
        # in the grid: the first row at the top, each centred in its cell
        cell = at + FreeCAD.Vector((k % columns)*cw, (rows - 1 - k//columns)*ch, 0)
        p = s.copy().translate(cell + FreeCAD.Vector((cw - bb.XLength)/2 - bb.XMin, (ch - bb.YLength)/2 - bb.YMin, 0))
        show( p, name, "flat" )
        placed.append(p)
        print(f" {name:22} {'hex  ' if b.P.hexHoles else 'round'}  {b.P.pitch:5.1f}  {b.P.f0:11.0%}  {b.P.gamma:5.1f}   "
              f"{len(b.holes)}, {2*b.A:.1f} × {2*b.B:.1f} mm")
    W, H = columns*cw, rows*ch
    path = os.path.join(here, "baffles.pdf")
    export_pdf(placed, path, size=(W, H), origin=(at.x, at.y), color=P.cutColor)
    print(f"{len(shapes)} baffles, each in its own PDF, and all on one {W:.0f} × {H:.0f} mm sheet in {path}")

def show_section(diff, forward=30, tilt=20):
    """The diffuser, the cover and the back plate cut by the XZ plane forward mm in front
    of the flash head's front, tilted tilt degrees about the X axis through it at the
    lens's axis, z = 0, its top forward, its bottom back: their sections, lines, shown
    in place, each by its part's name, and all of them together beside the model,
    turned into the XY plane, seen from behind, as the photographer sees it, x to the
    right, z up; their extent printed."""
    y = -diff.P.flashBehindLens + forward
    big = 2000
    plane = Part.Face(Part.makePolygon([FreeCAD.Vector(x, y, z) for x, z in
                                       ((-big, -big), (big, -big), (big, big), (-big, big), (-big, -big))]))
    pivot = FreeCAD.Vector(0, y, 0)
    plane.rotate(pivot, FreeCAD.Vector(1, 0, 0), -tilt)     # turning about +X by a negative angle takes +Z toward +Y
    cuts = []
    for name, shp in (("diffuser", diff.diffuser), ("cover", diff.cover), ("back-plate", diff.back_plate_complete)):
        s = shp.section(plane)
        print(f"section at y {y:.1f}, {forward:g} mm in front of the flash head, tilted {tilt:g}°: {name}, "
              + (f"{len(s.Edges)} edge(s), x {s.BoundBox.XMin:.1f} … {s.BoundBox.XMax:.1f}, "
                 f"z {s.BoundBox.ZMin:.1f} … {s.BoundBox.ZMax:.1f}" if s.Edges else "nothing"))
        if s.Edges:
            show( s, f"section-{name}" )
            cuts.append(s)
    # the face on the plane inside: under the cover, its main surface's section, an arch
    # ending where its sides meet the back plate, closed by the back plate's plane, a
    # straight line on the section plane
    arches = Part.sortEdges(diff.cover_base.section(plane).Edges)
    if arches:
        arch = Part.Wire(max(arches, key=lambda es: sum(e.Length for e in es)))
        A, B = arch.OrderedVertexes[0].Point, arch.OrderedVertexes[-1].Point
        off = [(p - diff.back_plate_point).dot(diff.back_plate_normal) for p in (A, B)]
        face = Part.Face(Part.Wire(arch.OrderedEdges + [Part.makeLine(B, A)]))
        print(f"section face, under the cover, closed by the back plate: {face.Area:.0f} mm², "
              f"{(B - A).Length:.1f} mm wide at the back plate, the arch's ends "
              f"{off[0]:.2f} and {off[1]:.2f} mm off its plane")
        show( face, "section-face" )
        cuts.append(face)
    else:
        print("section face: the plane misses the cover")
    if cuts:
        # beside the model, the plane turned upright again and laid into XY: z becomes y,
        # seen from behind; distances in it kept
        flat = Part.makeCompound(cuts).copy()
        flat.rotate(pivot, FreeCAD.Vector(1, 0, 0), tilt)
        flat.rotate(pivot, FreeCAD.Vector(1, 0, 0), -90)
        flat.translate(FreeCAD.Vector(-400, -y, 0))
        show( flat, "section", "flat" )

def show_inner_layer(diff, at):
    """The inner layer, the hood round the flash head's front, in place; how far it is
    from the flash head and the diffuser and whether it's in the lens's view, printed;
    laid flat on a sheet its size and 10 mm round, written to inner-layer.pdf."""
    P, hood = diff.P, diff.inner_layer
    complete = diff.inner_layer_complete      # with its tabs, into the back plate and the cover
    bb = hood.BoundBox
    show( complete, "inner-layer", "3d" )
    print(f"inner layer: radius {P.innerLayerRadius:g} mm, {hood.Area:.0f} mm², "
          f"x {bb.XMin:.1f} … {bb.XMax:.1f}, y {bb.YMin:.1f} … {bb.YMax:.1f}, z {bb.ZMin:.1f} … {bb.ZMax:.1f}")
    if bb.XLength > 300:
        print("warning: inner layer: wider than 300 mm, the cover doesn't close it at its sides")
    print(f"inner layer: {hood.distToShape(diff.flash_head)[0]:.1f} mm from the flash head, "
          f"{hood.distToShape(diff.diffuser)[0]:.1f} mm from the diffuser, at least {P.innerLayerMinGap:g} required")
    seen = hood.common(diff.view_solid)
    if seen.Area > 1e-6:
        print(f"warning: inner layer: {seen.Area:.0f} mm² of it IN THE LENS'S VIEW")
    flat = diff.unwrap(complete, name="inner-layer")
    if flat is not None:
        show_on_sheet(flat, "inner-layer", at, margin=10, cut_color=P.cutColor)

def show_laser_test(at, side=25.4, gap=10, border=20):
    """A laser test cut: four squares side mm, one above the other, gap mm apart, on a
    sheet border mm larger round them; red at the top, green, blue, magenta at the bottom, to
    try the laser's settings for each color. Shown, its size printed, and written to
    laser-test-rgb.pdf beside this script."""
    colors = [(255, 0, 0), (0, 255, 0), (0, 0, 255), (255, 0, 255)]
    width, height = 2*border + side, 2*border + len(colors)*side + (len(colors) - 1)*gap
    squares = []
    for k in range(len(colors)):
        p = at + FreeCAD.Vector(border, height - border - side - k*(side + gap), 0)
        squares.append(Part.Face(Part.makePolygon([p, p + FreeCAD.Vector(side, 0, 0), p + FreeCAD.Vector(side, side, 0),
                                                   p + FreeCAD.Vector(0, side, 0), p])))
    show( Part.makePolygon([at, at + FreeCAD.Vector(width, 0, 0), at + FreeCAD.Vector(width, height, 0),
                            at + FreeCAD.Vector(0, height, 0), at]), "laser-test-rgb-sheet", "flat" )
    show( Part.makeCompound(squares), "laser-test-rgb", "flat" )
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "laser-test-rgb.pdf")
    export_pdf(squares, path, size=(width, height), origin=(at.x, at.y), color=colors)
    print(f"laser-test-rgb: {width:.2f} × {height:.2f} mm sheet, written to {path}")

def show_unwrapped(diff, parts):
    """Show every part laid flat in the XY plane, side by side, clear of the
    assembled model, and print the size of each."""
    g = Grid()
    offset = Y*300      # past the assembled model's footprint
    sizes = {}
    for name, flat in flat_parts(diff, parts).items():
        sizes[name] = flat.BoundBox
        show( g.add(flat).translate(offset), name, "flat" )

    print("Unwrapped part dimensions (x × y mm):")
    for name, bb in sizes.items():
        print(f"  {name:12} {bb.XLength:7.1f} × {bb.YLength:7.1f}")

# temporarily: show only the current diffuser and the one bounded by the lens's view
ONLY_DIFFUSERS = True
# and with them the parts laid flat, or not: computing them takes time
SHOW_FLAT = True
# the bibs other than bib4, and any bib laid flat, or not
# no bib at all, for now: bib4 neither; overrides the two below
SHOW_BIBS = False
SHOW_OTHER_BIBS = False
SHOW_BIB_FLAT = True
# the flash baffles, each in its own PDF and all on one sheet, or not
SHOW_BAFFLES = False

import time
_lap = [time.monotonic(), time.monotonic()]

def lap(name):
    """Print how long the step just done, name, took, and the time so far."""
    now = time.monotonic()
    print(f"[{now - _lap[1]:6.1f} s  {now - _lap[0]:6.1f} s in all]  {name}")
    _lap[1] = now

def do_stuff(doc):
    P = model.Params(skipMiddleTab=True)
    diff = model.Model(doc, P)

    if ONLY_DIFFUSERS:
        lap("start")
        show( diff.diffuser, "diffuser", "3d" )
        # and the diffuser as cut: its flat pattern, the front drawn in 2D, mapped back onto its cone
        show( diff.diffuser_from_flat, "diffuser-from-flat", "3d" )
        b3 = diff.diffuser.BoundBox
        print(f"diffuser: {b3.XLength:.1f} × {b3.YLength:.1f} × {b3.ZLength:.1f} mm (x × y × z), "
              f"x {b3.XMin:.1f} … {b3.XMax:.1f}, y {b3.YMin:.1f} … {b3.YMax:.1f}, z {b3.ZMin:.1f} … {b3.ZMax:.1f}")
        # the cover's back edge around the flash head; the cover itself not for now
        show( diff.cover_back_rim, "cover-back-rim" )
        show( diff.front_rim, "front-rim" )      # the diffuser's front edge, the cover's front
        # the other bibs, bib, bib2 and bib3, hidden for now, and not computed
        if SHOW_BIBS and SHOW_OTHER_BIBS:
            # the new bib's back edge, and how clear it is of the view and the lens
            bib_back = diff.bib_back_edge
            show( bib_back, "bib-back-edge" )
            bpts = bib_back.discretize(Distance=1.0)
            low = min(bpts, key=lambda p: p.z)
            clear = min(diff.view.clearance(p, P.viewMarginAngle, P.viewMarginOffset) for p in bpts)
            behind = [p for p in bpts if p.y < 0]     # behind the lens's front: beside or below the lens
            print(f"bib back edge ({P.bibBackShape}): from x {bpts[0].x:.1f}, y {bpts[0].y:.1f}, z {bpts[0].z:.1f} "
                  f"down to x {low.x:.1f}, y {low.y:.1f}, z {low.z:.1f}; {clear:.1f} mm outside the view with its margins; "
                  + (f"{min((p.x**2 + p.z**2)**0.5 for p in behind) - P.lensDia/2:.1f} mm clear of the lens" if behind
                     else "all in front of the lens"))
            # its front edge, its rulings from the apex through the back edge on to it
            bib_front = diff.bib_front_edge
            show( bib_front, "bib-front-edge" )
            show( diff.bib_rulings(16), "bib-rulings" )
            fpts = bib_front.discretize(Distance=1.0)
            a = diff.bib_apex
            print(f"bib apex: x {a.x:.1f}, y {a.y:.1f}, z {a.z:.1f}; front edge from x {fpts[0].x:.1f}, y {fpts[0].y:.1f}, "
                  f"z {fpts[0].z:.1f}, its middle y {max(p.y for p in fpts):.1f}, z {min(p.z for p in fpts):.1f}; "
                  f"{min(diff.view.clearance(p, P.viewMarginAngle, P.viewMarginOffset) for p in fpts):.1f} mm outside the view")
            def fall(p):        # degrees the ruling through p falls below level, toward the front
                r = p - a
                return math.degrees(math.atan2(-r.z, (r.x**2 + r.y**2)**0.5))
            bb0, bb1 = bib_back.FirstParameter, bib_back.LastParameter
            print(f"bib rulings fall: in the middle {fall(bib_back.valueAt((bb0 + bb1)/2)):.1f}°, "
                  f"at the ends {fall(bib_back.valueAt(bb0)):.1f}°")
            # its surface, the lens cut out, in place and laid flat, below the flat cover
            show( diff.bib_sheet, "bib-sheet", "3d" )
            bflat = diff.unwrap(diff.bib_sheet, name="bib") if SHOW_BIB_FLAT else None
            if bflat is not None:
                fbb = bflat.BoundBox
                show( bflat.translate(FreeCAD.Vector(400 - fbb.XMin, -fbb.YMax - 50, 0)), "bib", "flat" )
                print(f"bib laid flat: {fbb.XLength:.1f} × {fbb.YLength:.1f} mm")
            # bib2, a cone from an arc round the lens on the back plate, its back edge, the lens
            # cut out; laid flat with its tabs, left of the model
            show( diff.bib2, "bib2", "3d" )
            show( Part.makePolygon(diff.bib2_back_points), "bib2-back-edge" )
            if SHOW_BIB_FLAT:
                b2flat = diff.bib2_flat
                b2 = b2flat.BoundBox
                show( b2flat.translate(FreeCAD.Vector(-400 - b2.XMax, -b2.YMin, 0)), "bib2", "flat" )
                print(f"bib2 laid flat: {b2.XLength:.1f} × {b2.YLength:.1f} mm, {'valid' if b2flat.isValid() else 'NOT valid'}")
            a2, f2 = diff.bib2_apex, diff.bib2_front_points
            print(f"bib2: apex x {a2.x:.1f}, y {a2.y:.1f}, z {a2.z:.1f}; its front edge from x {f2[0].x:.1f} to {f2[-1].x:.1f}, "
                  f"its middle at y {f2[len(f2)//2].y:.1f}, z {f2[len(f2)//2].z:.1f}, "
                  f"{min(diff.view.clearance(p, P.viewMarginAngle, P.viewMarginOffset) for p in f2):.1f} mm outside the view")
            # bib3, a sheet bent by two closed darts, in place, the lens cut out; and laid flat,
            # its darts the V cuts, left of the model
            show( diff.bib3, "bib3", "3d" )
            for name in ("back", "front"):
                apex, _, ends, dart = diff.bib3_cones[name]
                mid = ends[len(ends)//2]
                print(f"bib3 {name} dart: {dart:.1f}°, {(mid - apex).Length:.1f} mm from the edge to its apex; "
                      f"apex x {apex.x:.1f}, y {apex.y:.1f}, z {apex.z:.1f}; the middle ruling ends at "
                      f"y {mid.y:.1f}, z {mid.z:.1f}; its edge rulings at x {ends[0].x:.1f}, y {ends[0].y:.1f}, z {ends[0].z:.1f}")
            b3 = diff.bib3.BoundBox
            print(f"bib3 in place: x {b3.XMin:.1f} … {b3.XMax:.1f}, y {b3.YMin:.1f} … {b3.YMax:.1f}, "
                  f"z {b3.ZMin:.1f} … {b3.ZMax:.1f}")
            if SHOW_BIB_FLAT:
                b3flat = diff.bib3_flat
                fb3 = b3flat.BoundBox
                show( b3flat.translate(FreeCAD.Vector(-400 - fb3.XMax, -fb3.YMax - 50, 0)), "bib3", "flat" )
                print(f"bib3 laid flat: {fb3.XLength:.1f} × {fb3.YLength:.1f} mm, {'valid' if b3flat.isValid() else 'NOT valid'}")
        lap("the diffuser, the back edges")
        # bib4, for now not at all
        if SHOW_BIBS:
            # bib4, ruled between the bib's back edge and a front edge going on from a cover
            # ruling: for now only laid flat and cut there, by the 2D limiter, its body and
            # handle; nothing of it in place, no YZ limiter
            rB, rS, _, _, at4 = diff.bib4_ruling
            f4 = diff.bib4_front_points
            tip = f4[len(f4)//2]
            _, off4 = diff.bib4_path
            print(f"bib4: the cover ruling {(diff.back_plate_point - rS).dot(diff.back_plate_normal):.1f} mm "
                  f"in front of the back plate, at {at4:.2f} of the front edge, its bottom falling {P.bib4Angle}°; "
                  f"its tip at y {tip.y:.1f}, z {tip.z:.1f}; its quads off flat by up to {off4:.2f} mm")
            # what its surface is made of, by the pairing's own steps: each run of steps along
            # both edges one developable stretch, each run holding a point of one edge one fan
            kinds = [kind for kind, _, _ in diff.bib4_strip.runs]
            print(f"bib4: {len(kinds)} face(s): {kinds.count('both')} stretch(es) where both edges go on, "
                  f"{kinds.count('back') + kinds.count('front')} fan(s), {kinds.count('back')} from a point "
                  f"of the back edge, {kinds.count('front')} from a point of the front edge")
            if SHOW_BIB_FLAT:
                lap("bib4 pairing")
                b4flat = diff.bib4_flat_cut
                cb = b4flat.BoundBox
                show( b4flat.copy().translate(FreeCAD.Vector(-400 - cb.XMax, -cb.YMax - 400, 0)), "bib4", "flat" )
                # the 2D limiter it's cut by, as an outline, in the same place over it
                show( Part.makeCompound(diff.bib4_flat_cutter.Wires).translate(FreeCAD.Vector(-400 - cb.XMax, -cb.YMax - 400, 0)),
                           "bib4-cutter", "flat" )
                # and the whole of it, uncut, beside it, to the left, 100 mm clear
                whole = diff.bib4_flat
                wb = whole.BoundBox
                show( whole.copy().translate(FreeCAD.Vector(-400 - cb.XLength - 100 - wb.XMax, -wb.YMax - 400, 0)),
                           "bib4-uncut", "flat" )
                print(f"bib4 laid flat, uncut: {wb.XLength:.1f} × {wb.YLength:.1f} mm")
                print(f"bib4 laid flat, cut: {cb.XLength:.1f} × {cb.YLength:.1f} mm, "
                      f"{'valid' if b4flat.isValid() else 'NOT valid'}")
                # and mapped back in place, through the triangles it was laid flat by
                lap("bib4 laid flat and cut")
                show( diff.bib4_cut_3d, "bib4-cut", "3d" )
                lap("bib4 cut, in place")
        # the cover's rulings, paired for a developable surface
        f, b = diff.front_rim, diff.cover_back_rim
        for name, pairs in (("developable", diff.cover_pairing(30)),):
            lines, twists = diff.cover_rulings(pairs)
            show( lines, f"cover-rulings-{name}" )
            print(f"cover rulings, {name}: twist up to {max(twists):.1f}°, mean {sum(twists)/len(twists):.1f}°")
        print(" k   front x, z        back x, z        twist°")
        for k, (s, u) in enumerate(diff.cover_pairing(30)):
            p, q = f.valueAt(s), b.valueAt(u)
            print(f"{k:2}  {p.x:7.1f} {p.z:7.1f}   {q.x:7.1f} {q.z:7.1f}   {diff.ruling_twist(f, s, b, u):6.2f}")
        # the cover from all those rulings, flat triangles, and laid flat, beside the model
        _, off = diff.cover_dev_triangles
        show( diff.cover_dev, "cover-dev", "3d" )
        print(f"cover: quads off flat by up to {off:.2f} mm")
        lap("the cover rulings, the cover in place")
        if SHOW_FLAT:
            flat = diff.cover_dev_flat
            bb = flat.BoundBox
            show( flat.copy().translate(FreeCAD.Vector(400 - bb.XMin, -bb.YMin, 0)), "cover-dev", "flat" )
            # its outline and slits on their own, in the same place: to see the shape even where
            # the face fails
            show( Part.makeCompound(flat.Wires).translate(FreeCAD.Vector(400 - bb.XMin, -bb.YMin, 0)),
                       "cover-dev-outline", "flat" )
            show( Part.makeCompound(diff.cover_dev_slits).translate(FreeCAD.Vector(400 - bb.XMin, -bb.YMin, 0)),
                       "cover-dev-slits", "flat" )
            show( Part.makeCompound(diff.cover_dev_folds).translate(FreeCAD.Vector(400 - bb.XMin, -bb.YMin, 0)),
                       "cover-dev-folds", "flat" )
            print(f"cover laid flat {bb.XLength:.1f} × {bb.YLength:.1f} mm, "
                  f"{'valid' if flat.isValid() else 'NOT valid, its outline crosses itself'}")
            lap("the cover laid flat")
            # the flat cover cut in two, stitched: the part with the slits and the one with the
            # tabs, in place, overlapping as they're joined, below the whole one; outlines
            # only, what's cut
            slits, tabs, g = diff.cover_dev_halves
            move = FreeCAD.Vector(400 - bb.XMin, -bb.YMin - bb.YLength - 80, 0)
            both = slits.common(tabs)
            print(f"cover halves overlap {g['overlap'] - g['cut']:.1f} mm wide, {both.Area:.0f} mm², "
                  f"from {g['cut']:.1f} to {g['overlap']:.1f} mm past the middle")
            for name, half in (("cover-dev-half-slits", slits), ("cover-dev-half-tabs", tabs)):
                hb = half.BoundBox
                show( Part.makeCompound(half.Wires).translate(move), name, "flat" )
                if g["folds"][name.split("-")[-1]]:    # its fold lines, drawn, not cut
                    show( Part.makeCompound(g["folds"][name.split("-")[-1]]).translate(move), name + "-folds", "flat" )
                print(f"{name}: {hb.XLength:.1f} × {hb.YLength:.1f} mm, {len(half.Faces)} face(s), "
                      f"{len(half.Wires)} outline(s)")
            lap("the cover cut in two")
            # each half on its own sheet, beside the diffuser's
            show_on_sheet(slits.copy(), "cover-slits", FreeCAD.Vector(500, -1000, 0), corner=10,
                          folds=g["folds"]["slits"], cut_color=P.cutColor, fold_color=P.foldColor)
            # with a baffle in its bottom right corner
            baffle = Baffle(BaffleParams(pitch=4.0, f0=0.05, gamma=1.0)).shape()
            show_on_sheet(tabs.copy(), "cover-tabs", FreeCAD.Vector(1000, -1000, 0), corner=10,
                          extra=baffle, extra_inset=12,
                          folds=g["folds"]["tabs"], cut_color=P.cutColor, fold_color=P.foldColor)
            lap("the cover halves on sheets")
            # the diffuser with its front tabs laid flat, beside the flat cover
            # its front, the tabs, inner tabs and relief holes, drawn in 2D on the developed cone
            dflat = diff.diffuser_flat
            if dflat is not None:
                if len(dflat.Faces) > 1:            # no inner edges: the relief holes, 0.6 mm, stay
                    dflat = diff.one_outline(dflat)
                print(f"diffuser laid flat: {len(dflat.Faces)} face(s), {len(dflat.Wires)} outline(s)")
                show_on_sheet(dflat.copy(), "diffuser", FreeCAD.Vector(0, -1000, 0), corner=10, cut_color=P.cutColor)
                dbb = dflat.BoundBox
                show( dflat.translate(FreeCAD.Vector(400 + bb.XLength + 50 - dbb.XMin, -dbb.YMin, 0)), "diffuser", "flat" )
                print(f"diffuser laid flat: {dbb.XLength:.1f} × {dbb.YLength:.1f} mm")
            lap("the diffuser laid flat, on its sheet")
            # the back plate, flat already, turned into the XY plane, on a sheet its size and 10 mm round: as
            # back_plate_complete, without bib2's slits
            pflat = diff.unwrap(diff.back_plate_complete, name="back-plate")
            if pflat is not None:
                if len(pflat.Faces) > 1:        # one face keeps its exact curves; merging redraws them as polygons
                    pflat = diff.one_outline(pflat)
                show_on_sheet(pflat, "back-plate", FreeCAD.Vector(1500, -1000, 0), margin=10, cut_color=P.cutColor)
            lap("the back plate on its sheet")
        # the slits, laid flat, mapped back onto the cover: they should sit on its front edge
        show( Part.makeCompound([Part.makePolygon([diff.cover_to_3d(p) for p in s.OuterWire.discretize(Distance=0.5)])
                                      for s in diff.cover_dev_slits]), "cover-dev-slits-3d" )
        show( diff.back_plate_complete.cut(diff.bib2_slits) if SHOW_BIBS and SHOW_OTHER_BIBS
                   else diff.back_plate_complete,
                   "back-plate", "3d" )     # with bib2's slits when it's shown
        # the side curve the diffuser's cut by, seen from the side, at x = 0, and its
        # control points, the spline's poles, which it bends toward but doesn't pass
        show( diff.side_curve(), "side-curve" )
        show( Part.makePolygon(diff.side_curve_pts()), "side-curve-poles" )
        show( diff.flash_head, "flash-head" )     # for reference, not a part
        # the bare view, no margins or rounding, in place with the original diffuser
        show( diff.view.sides(diff.view.tip.y, 300), "view-bare" )     # open, its four sides from its tip
        # the lens, a cylinder its size back from its front, at y = 0
        show( Part.makeCylinder(diff.P.lensDia/2, diff.P.lensLength, -Y*diff.P.lensLength, Y), "lens" )
        # the flash baffles, 16 of them, each in its own PDF and all on one sheet
        if SHOW_BAFFLES:
            show_baffles(P, FreeCAD.Vector(2000, -1000, 0))
        # the inner layer, a hood round the flash head's front, and laid flat on its sheet
        show_inner_layer(diff, FreeCAD.Vector(2000, -1500, 0))
        lap("the inner layer")
        # the diffuser, cover and back plate cut across, 30 mm in front of the flash head, the
        # plane tilted 20°, its top forward
        show_section(diff, 30, 20)
        # the laser test cut, a red, a green, a blue and a magenta square
        show_laser_test(FreeCAD.Vector(2000, -1200, 0))
        lap("the rest")
        return

    parts = diffuser_parts(diff)
    for name, shp in parts.items():
        show( shp, name, "3d" )
    show( diff.flash_head, "flash-head" )     # for reference, not a part
    show_view(diff)
    # the diffuser cut by the lens's view instead of the side curve, beside the current one
    show( diff.view_cutter, "view-cutter" )   # the rounded view it's cut by, for reference
    show( diff.diffuser_by_view.copy().translate(X*400), "diffuser-by-view", "3d" )
    # how its front edge is made: how far each of the cone's lines may reach, and the
    # smoothed edge, on the cone, beside it
    sfc, us, raw, _, smooth = diff.diffuser_edge_reach
    for name, reach in (("raw", raw), ("smooth", smooth)):
        show( Part.makePolygon([sfc.value(u, v) for u, v in zip(us, reach)]).translate(X*400),
                   f"diffuser-edge-{name}" )
    show_unwrapped(diff, parts)
    show_cover_flat(diff, -Y*600)    # below the model, apart from the other flat parts


doc = FreeCAD.newDocument()
FreeCAD.setActiveDocument(doc.Name)

try:
    do_stuff(doc)
except Exception:
    print(traceback.format_exc())
    sys.exit()
finally:
    show_all()      # in order, all made so far, even after a failure, to look at

print(f"Closing document: {doc.Label}")
print("Quitting FreeCAD application...")
