import FreeCAD, Part, math

from functools import cached_property
import diffuser.util as du

from chaffertrap.params import Params  # noqa: F401 (re-exported)
from diffuser.util import vec, Y, Z, O

Vector2d = FreeCAD.Base.Vector2d

class Model:
    """
    Geometric model of a chaffer trap: a cylinder made of two side parts, closed by
    a bottom and a top disc. Each side part is half the cylinder plus tabWidth, so
    the two overlap by tabWidth at both seams. Each has three tabs on its top and
    bottom edge, one in the middle and one at each end; the end tabs lie in the
    overlaps, where the two parts' tabs go together through a slit two sheets
    wide, the middle ones through a slit one sheet wide. The tabs have holes just
    past the discs, for a pin or wire holding them.

    The side parts are drawn flat, x along the circumference from the left end
    and z up, and wrapped onto the cylinder. The cylinder stands on the XY plane,
    the bottom disc at z = 0, the top at z = height; the seams are at 0° and 180°.
    """

    def __init__(self, doc, P):
        self.doc = doc
        self.P = P

    @cached_property
    def radius(self):
        return self.P.diameter/2

    @cached_property
    def side_length(self):
        """Length of a side part along the circumference: half the cylinder and the overlap."""
        return math.pi*self.P.diameter/2 + self.P.tabWidth

    def tab_centers(self):
        """Positions of the tabs along the flat side part: both ends and the middle."""
        L, w = self.side_length, self.P.tabWidth
        return [w/2, L/2, L - w/2]

    @cached_property
    def sideFlat(self):
        """A side part drawn flat in the XZ plane: the cylinder's height with the tabs
        past its top and bottom edges, the end tabs flush with the part's ends, their
        outer corners rounded; the holes in the tabs and the window."""
        P = self.P
        L, H, w, th, r = self.side_length, P.height, P.tabWidth, P.tabHeight, P.tabCornerRadius
        c = self.tab_centers()

        def p(x, z, rr=0): return (vec(x, 0, z), rr) if rr else vec(x, 0, z)
        # along the bottom edge from the left end, then back along the top
        pts = [p(0, -th, r), p(w, -th, r), p(w, 0),
               p(c[1] - w/2, 0), p(c[1] - w/2, -th, r), p(c[1] + w/2, -th, r), p(c[1] + w/2, 0),
               p(L - w, 0), p(L - w, -th, r), p(L, -th, r),
               p(L, H + th, r), p(L - w, H + th, r), p(L - w, H),
               p(c[1] + w/2, H), p(c[1] + w/2, H + th, r), p(c[1] - w/2, H + th, r), p(c[1] - w/2, H),
               p(w, H), p(w, H + th, r), p(0, H + th, r)]
        face = Part.Face(du.rounded_polygon(pts))

        t, hr = P.thickness, P.tabHoleDia/2
        dz = t + P.tabHoleGap + hr      # hole center past the cylinder's edge, beyond the disc
        holes = [Part.makeCylinder(hr, 2*t, vec(x, -t, z), Y) for x in c for z in (-dz, H + dz)]
        cz = H - P.windowFromTop
        window = Part.Face(Part.Wire(Part.Ellipse(vec(c[1] + P.windowWidth/2, 0, cz),
                                                  vec(c[1], 0, cz + P.windowHeight/2),
                                                  vec(c[1], 0, cz)).toShape()))
        holes.append(window.translate(vec(y=-t)).extrude(vec(y=2*t)))
        # the cut gives a shell holding the one face
        return max(face.cut(holes).Faces, key=lambda f: f.Area)

    def _wrap(self, flat):
        """The flat side part wrapped onto the cylinder, x becoming the arc length from
        0°, each edge drawn on the cylinder's surface; the holes cut through it
        radially."""
        R = self.radius
        sfc = Part.Cylinder()
        sfc.Radius = R

        def on_cylinder(wire):
            edges = []
            for e in wire.OrderedEdges:
                pts = e.discretize(Distance=1.0)
                if e.Orientation == "Reversed":
                    pts.reverse()
                uv = [Vector2d(p.x/R, p.z) for p in pts]
                if isinstance(e.Curve, Part.Line):
                    seg = Part.Geom2d.Line2dSegment(uv[0], uv[-1])
                else:
                    seg = Part.Geom2d.BSplineCurve2d()
                    seg.interpolate(uv)
                edges.append(seg.toShape(sfc))
            return Part.Wire(edges)

        face = Part.Face(sfc, on_cylinder(flat.OuterWire))
        inner = [w for w in flat.Wires if not w.isSame(flat.OuterWire)]
        return face.cut([self._radial_cutter(on_cylinder(w)) for w in inner]) if inner else face

    def _radial_cutter(self, wire):
        """Solid reaching radially through the cylinder's surface around a wire on it."""
        def scaled(k):
            m = FreeCAD.Matrix()
            m.scale(k, k, 1)
            return wire.transformGeometry(m)
        return Part.makeLoft([scaled(0.9), scaled(1.1)], True, True)

    @cached_property
    def sideParts(self):
        """Both side parts on the cylinder, the first from its seam at 0°, its end tab
        centered on it, the second turned half round."""
        start = -math.degrees(self.P.tabWidth/2/self.radius)
        side = self._wrap(self.sideFlat).rotate(O, Z, start)
        return [side, side.copy().rotate(O, Z, 180)]

    def _disc(self, z):
        return Part.Face(Part.Wire(Part.makeCircle(self.radius + self.P.discOverlap, vec(z=z), Z)))

    def _slits(self, z):
        """Slits through a disc at height z for the tabs: at the seams, 0° and 180°, two
        sheets wide for both parts' end tabs, between them one sheet wide."""
        P = self.P
        t, R = P.thickness, self.radius
        span = math.degrees(P.tabWidth/R)
        slits = []
        for ang, sheets in ((0, 2), (90, 1), (180, 2), (270, 1)):
            w = sheets*t + P.slotClearance
            ring = Part.makeCylinder(R + w/2, 2*t, vec(z=z - t), Z, span).cut(
                   Part.makeCylinder(R - w/2, 2*t, vec(z=z - t), Z, span))
            slits.append(ring.rotate(O, Z, ang - span/2))
        return slits

    def _holes(self, z, pts, dia):
        t = self.P.thickness
        return [Part.makeCylinder(dia/2, 2*t, vec(x, y, z - t), Z) for x, y in pts]

    @cached_property
    def bottomPart(self):
        """Bottom disc, slitted for the tabs, with drain holes: one in the center and
        six in a hexagon around it."""
        P = self.P
        s = P.drainHoleSpacing
        pts = [(0, 0)] + [(s*math.cos(math.radians(a)), s*math.sin(math.radians(a))) for a in range(0, 360, 60)]
        return self._disc(0).cut(self._slits(0) + self._holes(0, pts, P.drainHoleDia))

    @cached_property
    def topPart(self):
        """Top disc, slitted for the tabs, with a hole in the center."""
        H = self.P.height
        return self._disc(H).cut(self._slits(H) + self._holes(H, [(0, 0)], self.P.topHoleDia))
