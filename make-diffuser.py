"""make-diffuser.py

    Geometric Model Generation for a Camera Flash diffuser
"""

import os, sys, math, traceback, FreeCAD, Part
sys.path.append(os.path.join(os.path.dirname(__file__), "lib"))

import diffuser.model as model
import diffuser.util as du
from diffuser.util import X, Y
from diffuser.grid import Grid
from diffuser.cutfile import export_svg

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
    Part.show( flat.copy().translate(move), "cover-flat" )
    for name, line in diff.cover_flat_guides["lines"].items():
        Part.show( line.common(Part.Face(Part.makePolygon([
            FreeCAD.Vector(bb.XMin, bb.YMin), FreeCAD.Vector(bb.XMax, bb.YMin),
            FreeCAD.Vector(bb.XMax, bb.YMax), FreeCAD.Vector(bb.XMin, bb.YMax),
            FreeCAD.Vector(bb.XMin, bb.YMin)]))).translate(move), f"cover-flat-{name}" )
    try:
        slits, tabs = diff.cover_flat_halves
    except ValueError as e:     # the uncut cover and its lines are shown, to see why
        print(f"warning: {e}")
        return
    step = X*(bb.XLength + 50)
    for i, (name, half) in enumerate((("cover-slits", slits), ("cover-tabs", tabs)), 1):
        # outlines only, what's cut: each face's outer wire and holes, no inner edges
        print(f"{name}: {len(half.Faces)} face(s), {len(half.Wires)} outline(s)")
        Part.show( Part.makeCompound(half.Wires).translate(move + i*step), name )

def show_view(diff):
    """Show what the lens sees, with its margins, and its corner lines, for
    reference; print its angles and check the diffuser's front rim against it."""
    P, view = diff.P, diff.view
    Part.show( diff.view_solid, "view" )
    Part.show( Part.makeCompound(view.corner_lines(300, P.viewMarginAngle, P.viewMarginOffset)), "view-corners" )
    h, v = view.angles
    print(f"view: {h:.1f}° × {v:.1f}°, its tip {-view.tip.y:.1f} mm behind the lens's front; "
          f"margins {P.viewMarginAngle}°, {P.viewMarginOffset} mm")
    rim = diff.front_rim.discretize(Distance=1.0)
    clear = [view.clearance(p, P.viewMarginAngle, P.viewMarginOffset) for p in rim]
    seen = sum(c < 0 for c in clear)
    print(f"front rim: {'in view at ' + str(seen) + ' of ' + str(len(rim)) + ' points, ' if seen else ''}"
          f"closest {min(clear):.1f} mm outside the view with its margins, farthest {max(clear):.1f} mm")

def show_on_sheet(flat, name, at, width=400, height=300, step=1):
    """Lay the flat part on a sheet width × height mm, its corner at at: turned, in
    step degree steps, to the angle where it fits with the most room to spare, or,
    fitting at none, overflows least; shown with the sheet's outline, printed
    whether it fits, and written so to name.svg beside this script, the drawing the
    sheet: its outlines, outer and holes, as cutting paths, a hairline in clear red,
    see cutfile."""
    c = flat.BoundBox.Center
    best = None
    for k in range(int(180/step)):
        bb = flat.copy().rotate(c, FreeCAD.Vector(0, 0, 1), k*step).BoundBox
        # the room to spare, the tighter way: negative where it overflows
        room = min(width - bb.XLength, height - bb.YLength)
        if best is None or room > best[0]:
            best = (room, k*step)
    room, angle = best
    placed = flat.copy().rotate(c, FreeCAD.Vector(0, 0, 1), angle)
    bb = placed.BoundBox
    placed.translate(at + FreeCAD.Vector((width - bb.XLength)/2 - bb.XMin, (height - bb.YLength)/2 - bb.YMin, 0))
    Part.show( Part.makePolygon([at, at + FreeCAD.Vector(width, 0, 0), at + FreeCAD.Vector(width, height, 0),
                                 at + FreeCAD.Vector(0, height, 0), at]), f"{name}-sheet" )
    Part.show( placed, f"{name}-on-sheet" )
    print(f"{name} on a {width} × {height} mm sheet: turned {angle}°, {bb.XLength:.1f} × {bb.YLength:.1f} mm, "
          + (f"fits, {room:.1f} mm to spare" if room >= 0 else f"DOESN'T FIT, {-room:.1f} mm over"))
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), name + ".svg")
    export_svg([placed], path, size=(width, height), origin=(at.x, at.y), color=(255, 0, 0))
    print(f"{name}: written to {path}")

def show_unwrapped(diff, parts):
    """Show every part laid flat in the XY plane, side by side, clear of the
    assembled model, and print the size of each."""
    g = Grid()
    offset = Y*300      # past the assembled model's footprint
    sizes = {}
    for name, flat in flat_parts(diff, parts).items():
        sizes[name] = flat.BoundBox
        Part.show( g.add(flat).translate(offset), f"{name}-u" )

    print("Unwrapped part dimensions (x × y mm):")
    for name, bb in sizes.items():
        print(f"  {name:12} {bb.XLength:7.1f} × {bb.YLength:7.1f}")

# temporarily: show only the current diffuser and the one bounded by the lens's view
ONLY_DIFFUSERS = True
# and with them the parts laid flat, or not: computing them takes time
SHOW_FLAT = True
# the bibs other than bib4, and any bib laid flat, or not
SHOW_OTHER_BIBS = False
SHOW_BIB_FLAT = False

def do_stuff(doc):
    P = model.Params(coverConnectedByTabs=False, skipMiddleTab=True)
    diff = model.Model(doc, P)

    if ONLY_DIFFUSERS:
        Part.show( diff.diffuser, "diffuser" )
        b3 = diff.diffuser.BoundBox
        print(f"diffuser: {b3.XLength:.1f} × {b3.YLength:.1f} × {b3.ZLength:.1f} mm (x × y × z), "
              f"x {b3.XMin:.1f} … {b3.XMax:.1f}, y {b3.YMin:.1f} … {b3.YMax:.1f}, z {b3.ZMin:.1f} … {b3.ZMax:.1f}")
        # the cover's back edge around the flash head; the cover itself not for now
        Part.show( diff.cover_back_rim, "cover-back-rim" )
        Part.show( diff.front_rim, "front-rim" )      # the diffuser's front edge, the cover's front
        # the other bibs, bib, bib2 and bib3, hidden for now, and not computed
        if SHOW_OTHER_BIBS:
            # the new bib's back edge, and how clear it is of the view and the lens
            bib_back = diff.bib_back_edge
            Part.show( bib_back, "bib-back-edge" )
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
            Part.show( bib_front, "bib-front-edge" )
            Part.show( diff.bib_rulings(16), "bib-rulings" )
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
            Part.show( diff.bib_sheet, "bib-sheet" )
            bflat = diff.unwrap(diff.bib_sheet, name="bib") if SHOW_BIB_FLAT else None
            if bflat is not None:
                fbb = bflat.BoundBox
                Part.show( bflat.translate(FreeCAD.Vector(400 - fbb.XMin, -fbb.YMax - 50, 0)), "bib-flat" )
                print(f"bib laid flat: {fbb.XLength:.1f} × {fbb.YLength:.1f} mm")
            # bib2, a cone from an arc round the lens on the back plate, its back edge, the lens
            # cut out; laid flat with its tabs, left of the model
            Part.show( diff.bib2, "bib2" )
            Part.show( Part.makePolygon(diff.bib2_back_points), "bib2-back-edge" )
            if SHOW_BIB_FLAT:
                b2flat = diff.bib2_flat
                b2 = b2flat.BoundBox
                Part.show( b2flat.translate(FreeCAD.Vector(-400 - b2.XMax, -b2.YMin, 0)), "bib2-flat" )
                print(f"bib2 laid flat: {b2.XLength:.1f} × {b2.YLength:.1f} mm, {'valid' if b2flat.isValid() else 'NOT valid'}")
            a2, f2 = diff.bib2_apex, diff.bib2_front_points
            print(f"bib2: apex x {a2.x:.1f}, y {a2.y:.1f}, z {a2.z:.1f}; its front edge from x {f2[0].x:.1f} to {f2[-1].x:.1f}, "
                  f"its middle at y {f2[len(f2)//2].y:.1f}, z {f2[len(f2)//2].z:.1f}, "
                  f"{min(diff.view.clearance(p, P.viewMarginAngle, P.viewMarginOffset) for p in f2):.1f} mm outside the view")
            # bib3, a sheet bent by two closed darts, in place, the lens cut out; and laid flat,
            # its darts the V cuts, left of the model
            Part.show( diff.bib3, "bib3" )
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
                Part.show( b3flat.translate(FreeCAD.Vector(-400 - fb3.XMax, -fb3.YMax - 50, 0)), "bib3-flat" )
                print(f"bib3 laid flat: {fb3.XLength:.1f} × {fb3.YLength:.1f} mm, {'valid' if b3flat.isValid() else 'NOT valid'}")
        # bib4, ruled between the bib's back edge and a front edge going on from a cover
        # ruling, in place, the lens cut out, its front edge and the ruling; laid flat
        Part.show( diff.bib4_limited, "bib4" )        # cut by the limiter
        Part.show( diff.bib4, "bib4-uncut" )
        Part.show( Part.makePolygon(diff.bib4_front_points), "bib4-front-edge" )
        Part.show( Part.makePolygon(diff.bib4_back_points), "bib4-back-edge" )
        rB, rS, _, _, at4 = diff.bib4_ruling
        Part.show( Part.makeCompound([Part.makeLine(rB, rS), Part.makeLine(du.flip_x(rB), du.flip_x(rS))]),
                   "bib4-cover-rulings" )
        f4 = diff.bib4_front_points
        tip = f4[len(f4)//2]
        _, off4 = diff.bib4_path
        print(f"bib4: the cover ruling {(diff.back_plate_point - rS).dot(diff.back_plate_half_space_normal):.1f} mm "
              f"in front of the back plate, at {at4:.2f} of the front edge, its bottom falling {P.bib4Angle}°, from x {rB.x:.1f}, y {rB.y:.1f}, z {rB.z:.1f} to x {rS.x:.1f}, y {rS.y:.1f}, "
              f"z {rS.z:.1f}; its tip at y {tip.y:.1f}, z {tip.z:.1f}; its quads off flat by up to {off4:.2f} mm; "
              f"{min(diff.view.clearance(p, P.viewMarginAngle, P.viewMarginOffset) for p in f4):.1f} mm outside the view")
        # the bib limiter, the closed curve in the YZ plane bib4 is to be cut by, and the
        # points it's drawn through
        Part.show( diff.bib_limiter, "bib-limiter" )
        lp = diff.bib_limiter_points
        Part.show( Part.makePolygon(lp + lp[:1]), "bib-limiter-points" )
        print("bib limiter through: " + "; ".join(f"y {p.y:.1f}, z {p.z:.1f}" for p in lp)
              + f"; the diffuser {diff.diffuser.BoundBox.YMax:.1f} mm deep")
        if SHOW_BIB_FLAT:
            b4flat = diff.bib4_flat
            fb4 = b4flat.BoundBox
            Part.show( b4flat.translate(FreeCAD.Vector(-400 - fb4.XMax, -fb4.YMax - 400, 0)), "bib4-flat" )
            print(f"bib4 laid flat: {fb4.XLength:.1f} × {fb4.YLength:.1f} mm, {'valid' if b4flat.isValid() else 'NOT valid'}")
        # the cover's rulings, paired for a developable surface
        f, b = diff.front_rim, diff.cover_back_rim
        for name, pairs in (("developable", diff.cover_pairing(30)),):
            lines, twists = diff.cover_rulings(pairs)
            Part.show( lines, f"cover-rulings-{name}" )
            print(f"cover rulings, {name}: twist up to {max(twists):.1f}°, mean {sum(twists)/len(twists):.1f}°")
        print(" k   front x, z        back x, z        twist°")
        for k, (s, u) in enumerate(diff.cover_pairing(30)):
            p, q = f.valueAt(s), b.valueAt(u)
            print(f"{k:2}  {p.x:7.1f} {p.z:7.1f}   {q.x:7.1f} {q.z:7.1f}   {diff.ruling_twist(f, s, b, u):6.2f}")
        # the cover from all those rulings, flat triangles, and laid flat, beside the model
        _, off = diff.cover_dev_triangles
        Part.show( diff.cover_dev, "cover-dev" )
        # where the bib's wings would snap onto the cover: small spheres, the holes are 1 mm
        Part.show( Part.makeCompound([Part.makeSphere(2.5, p) for p in diff.cover_bib_snaps]), "cover-bib-snaps" )
        print("bib snaps on the cover: " + "; ".join(f"x {p.x:.1f}, y {p.y:.1f}, z {p.z:.1f}" for p in diff.cover_bib_snaps))
        print(f"cover: quads off flat by up to {off:.2f} mm")
        if SHOW_FLAT:
            flat = diff.cover_dev_flat
            bb = flat.BoundBox
            Part.show( flat.copy().translate(FreeCAD.Vector(400 - bb.XMin, -bb.YMin, 0)), "cover-dev-flat" )
            print(f"cover laid flat {bb.XLength:.1f} × {bb.YLength:.1f} mm, "
                  f"{'valid' if flat.isValid() else 'NOT valid, its outline crosses itself'}")
            # the flat cover cut in two, stitched: the part with the slits and the one with the
            # tabs, in place, overlapping as they're joined, below the whole one; outlines
            # only, what's cut
            slits, tabs, g = diff.cover_dev_halves
            move = FreeCAD.Vector(400 - bb.XMin, -bb.YMin - bb.YLength - 80, 0)
            both = slits.common(tabs)
            print(f"cover halves overlap {g['overlap'] - g['cut']:.1f} mm wide, {both.Area:.0f} mm², "
                  f"from {g['cut']:.1f} to {g['overlap']:.1f} mm past the middle")
            for name, half in (("cover-dev-slits", slits), ("cover-dev-tabs", tabs)):
                hb = half.BoundBox
                Part.show( Part.makeCompound(half.Wires).translate(move), name )
                print(f"{name}: {hb.XLength:.1f} × {hb.YLength:.1f} mm, {len(half.Faces)} face(s), "
                      f"{len(half.Wires)} outline(s)")
            # each half on its own sheet, beside the diffuser's
            show_on_sheet(slits.copy(), "cover-slits", FreeCAD.Vector(500, -1000, 0))
            show_on_sheet(tabs.copy(), "cover-tabs", FreeCAD.Vector(1000, -1000, 0))
            # the diffuser with its front tabs laid flat, beside the flat cover
            dflat = diff.unwrap(diff.diffuser, name="diffuser")
            if dflat is not None:
                dflat = diff.one_outline(dflat)     # no inner edges: the relief holes, 0.6 mm, stay
                print(f"diffuser laid flat: {len(dflat.Faces)} face(s), {len(dflat.Wires)} outline(s)")
                show_on_sheet(dflat.copy(), "diffuser", FreeCAD.Vector(0, -1000, 0))
                dbb = dflat.BoundBox
                Part.show( dflat.translate(FreeCAD.Vector(400 + bb.XLength + 50 - dbb.XMin, -dbb.YMin, 0)), "diffuser-flat" )
                print(f"diffuser laid flat: {dbb.XLength:.1f} × {dbb.YLength:.1f} mm")
            # the back plate, flat already, turned into the XY plane, on an A4 sheet: as
            # back_plate_complete, without bib2's slits
            pflat = diff.unwrap(diff.back_plate_complete, name="back-plate")
            if pflat is not None:
                if len(pflat.Faces) > 1:        # one face keeps its exact curves; merging redraws them as polygons
                    pflat = diff.one_outline(pflat)
                show_on_sheet(pflat, "back-plate", FreeCAD.Vector(1500, -1000, 0), 297, 210)
        # the slits, laid flat, mapped back onto the cover: they should sit on its front edge
        Part.show( Part.makeCompound([Part.makePolygon([diff.cover_to_3d(p) for p in s.OuterWire.discretize(Distance=0.5)])
                                      for s in diff.cover_dev_slits]), "cover-dev-slits-3d" )
        Part.show( diff.back_plate_complete.cut(diff.bib2_slits) if SHOW_OTHER_BIBS else diff.back_plate_complete,
                   "back-plate" )     # with bib2's slits when it's shown
        # the side curve the diffuser's cut by, seen from the side, at x = 0, and its
        # control points, the spline's poles, which it bends toward but doesn't pass
        Part.show( diff.side_curve(), "side-curve" )
        Part.show( Part.makePolygon(diff.side_curve_pts()), "side-curve-poles" )
        Part.show( diff.flash_head, "flash-head" )     # for reference, not a part
        # the bare view, no margins or rounding, in place with the original diffuser
        Part.show( diff.view.sides(diff.view.tip.y, 300), "view-bare" )     # open, its four sides from its tip
        # the lens, a cylinder its size back from its front, at y = 0
        Part.show( Part.makeCylinder(diff.P.lensDia/2, diff.P.lensLength, -Y*diff.P.lensLength, Y), "lens" )
        return

    parts = diffuser_parts(diff)
    for name, shp in parts.items():
        Part.show( shp, name )
    Part.show( diff.flash_head, "flash-head" )     # for reference, not a part
    show_view(diff)
    # the diffuser cut by the lens's view instead of the side curve, beside the current one
    Part.show( diff.view_cutter, "view-cutter" )   # the rounded view it's cut by, for reference
    Part.show( diff.diffuser_by_view.copy().translate(X*400), "diffuser-by-view" )
    # how its front edge is made: how far each of the cone's lines may reach, and the
    # smoothed edge, on the cone, beside it
    sfc, us, raw, _, smooth = diff.diffuser_edge_reach
    for name, reach in (("raw", raw), ("smooth", smooth)):
        Part.show( Part.makePolygon([sfc.value(u, v) for u, v in zip(us, reach)]).translate(X*400),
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

print(f"Closing document: {doc.Label}")
print("Quitting FreeCAD application...")
