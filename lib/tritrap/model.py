import FreeCAD, Part, math

from functools import cached_property
import diffuser.util as du

from tritrap.params import Params  # noqa: F401 (re-exported)
from diffuser.util import vec, X, Y, Z, O
from diffuser.geometry import rotate_until, landscape_diagonal
from diffuser.develop import unroll_shape, shape_development, wrap, check

class Model:
    """
    Geometric model of a three vane trap: flat vanes in a pinwheel around the Z
    axis, above a funnel and under a top disc. The vanes' planes are shifted off
    the axis, so that seen from above they enclose an equilateral triangle with
    side triangleSide. Each vane runs along one side of the triangle, from the
    corner where it butts against the face of the previous vane, past the next
    corner, where the next vane butts against it, out to the rim.

    A vane is built in its own frame, the XZ plane with x along the vane and
    x = 0 at the foot of the axis; place() puts it into the assembly. All parts
    are returned in their assembled position.
    """

    angles = (0, 120, 240)

    def __init__(self, doc, P):
        self.doc = doc
        self.P = P

    @cached_property
    def offset(self):
        """Distance of the vanes' planes from the Z axis, the triangle's inradius."""
        return self.P.triangleSide/(2*math.sqrt(3))

    def place(self, shp, ang):
        """Shape built in the vane frame, moved to the vane at angle ang."""
        return shp.copy().translate(vec(y=-self.offset)).rotate(O, Z, ang)

    @cached_property
    def funnel_height(self):
        P = self.P
        return (P.width - P.innerWidth)/(2*math.tan(math.radians(P.funnelAngle)))

    @cached_property
    def height(self):
        """Height of the vanes' top edge: the funnel plus the straight part above it."""
        return self.funnel_height + self.P.straightHeight

    def cone_z(self, x):
        """Height of the funnel surface at x in the vane frame; the vane's plane cuts
        the cone along a hyperbola, since it misses the axis."""
        P = self.P
        r = math.hypot(x, self.offset)
        return (r - P.innerWidth/2)/math.tan(math.radians(P.funnelAngle))

    def cone_point(self, x):
        return vec(x, 0, self.cone_z(x))

    @cached_property
    def x_outer(self):
        """Vane frame x of the vane's outer edge, on the funnel rim."""
        return math.sqrt((self.P.width/2)**2 - self.offset**2)

    @cached_property
    def x_inner(self):
        """Vane frame x of the vane's inner end: the triangle corner, moved along the
        vane until both corners of its end clear the face of the vane it meets at 60°."""
        P = self.P
        return -P.triangleSide/2 + math.sqrt(3)/2*P.thickness + P.vaneInnerGap

    @cached_property
    def funnel_tab(self):
        """Ends of the vane's tab through the funnel, both on the funnel surface: the
        upper one funnelTabInset in from the outer edge, the lower one funnelTabLength
        from it along a straight chord."""
        P = self.P
        top = self.cone_point(self.x_outer - P.funnelTabInset)
        x = top.x - P.funnelTabLength
        for _ in range(20):     # keep the slope, the chord is nearly straight
            d = top - self.cone_point(x)
            x = top.x - P.funnelTabLength*d.x/d.Length
        return top, self.cone_point(x)

    @cached_property
    def vane_bottom_z(self):
        """Height of the vanes' bottom edge, the lower end of the funnel tab."""
        return self.funnel_tab[1].z

    def _vane(self):
        """Vane in the vane frame. Going round its outline from the inner bottom
        corner: the bottom edge, the outer edge with the step of the tab that goes
        through the funnel, the funnel surface up to the rim, the outer edge up to
        the top edge, and that back to the inner end, over the outer top tab, in
        from the outer edge, and the central tab, both through the top parts. The
        upper end of the funnel tab, the funnel rim and the tabs' base corners stay
        sharp, the funnel and the top sit there; the other corners are rounded.
        Both top tabs get horizontal cuts at their base, into both their ends,
        holding the top parts. Down the inner edge are the join tabs, which go
        through the join slits of the vane it butts against."""
        P = self.P
        r, xi, xo, h = P.vaneCornerRadius, self.x_inner, self.x_outer, self.height
        tab_top, _ = self.funnel_tab
        bz = self.vane_bottom_z
        th, (to0, to1) = P.topTabHeight, self.outer_tab
        ci, co = self.center_tab
        # the top tabs are darts: their corners cut back down the sides and half the
        # width along the top, the roundings meeting in the middle
        ts, to, tc = P.topTabCornerCutSide, (to1 - to0)/2, (co - ci)/2
        pts = [(vec(xi, 0, bz), r), (vec(xo, 0, bz), r), (vec(xo, 0, tab_top.z), r),
               tab_top, self.cone_point(xo),
               (vec(xo, 0, h), r), vec(to1, 0, h),
               (vec(to1, 0, h + th), ts, to), (vec(to0, 0, h + th), to, ts), vec(to0, 0, h),
               vec(co, 0, h), (vec(co, 0, h + th), ts, tc), (vec(ci, 0, h + th), tc, ts), vec(ci, 0, h),
               (vec(xi, 0, h), r)]
        # the join tabs' tip corners are rounded all along the sides, from the vane's
        # edge, and much further along the tip
        js, jt, jx = P.joinTabHeight, P.joinTabCornerCutTip, xi - P.joinTabHeight
        for z0, z1 in reversed(self.join_tabs):     # going down the inner edge
            pts += [vec(xi, 0, z1), (vec(jx, 0, z1), js, jt), (vec(jx, 0, z0), jt, js), vec(xi, 0, z0)]
        return Part.Face(du.rounded_polygon(pts)).cut(
            self._top_tab_cuts() + [self._hang_hole()]
            + self._join_slits() + self._join_tab_cuts())

    def _hang_hole(self):
        """Hole for hanging the trap in the central disc's tab, centered along it, its
        bottom edge hangHoleGap above the tab's base cuts."""
        P = self.P
        t, r = P.thickness, P.hangHoleDia/2
        ci, co = self.center_tab
        z = self.height + P.topCenterTabCutSheets*t + P.hangHoleGap + r
        return Part.makeCylinder(r, 2*t, vec((ci + co)/2, -t, z), Y)

    @cached_property
    def join_tabs(self):
        """Bottom and top heights of the join tabs on the vane's inner edge, from the
        bottom up: the edge split into equal shares, a tab centered in each."""
        P = self.P
        bz, w, n = self.vane_bottom_z, P.joinTabWidth, P.joinTabCount
        share = (self.height - bz)/n
        return [(bz + (i + 0.5)*share - w/2, bz + (i + 0.5)*share + w/2) for i in range(n)]

    @cached_property
    def join_slit_width(self):
        """The join tabs cross the vane they go through at 60°, so the slit, and the
        room it takes along the tab, is √3 sheet thicknesses wide."""
        return math.sqrt(3)*self.P.thickness + self.P.slotClearance

    def _join_slits(self):
        """Slits through the vane at the triangle corner where the next vane butts
        against it, for that vane's join tabs, in the vane frame, see _hook_slit;
        their ends bend in the vane's plane to the vane's outer side, toward its
        outer edge."""
        P = self.P
        x0 = P.triangleSide/2
        slits = []
        for z0, z1 in self.join_tabs:
            slits += self._hook_slit(vec(x0, 0, z0), vec(x0, 0, z1), X, Y, P.joinTabCutLength,
                                     P.joinSlitCurveOffset, P.joinSlitEndClearance, self.join_slit_width)
        return slits

    def _hook_slit(self, a, b, side, normal, c, d, gap, w):
        """Slit w wide through a sheet, normal square to it, for a tab from a to b
        with cuts c long into both its ends. It is straight along the tab's neck
        between the cuts; past them, toward both ends of the tab, it bends in the
        sheet's plane toward side, d off where it reaches gap past the tab's ends,
        so the tab's barbs bend aside on their way through and spring back behind
        the sheet, hooking it. Both ends get a relief hole."""
        t = self.P.thickness
        face, ends = self._hook_slit_face(a, b, side, c, d, gap, w)
        holes = [Part.makeCylinder(self.P.reliefHoleDia/2, 2*t, p - normal*t, normal) for p in ends]
        return [face.translate(-normal*t).extrude(normal*(2*t))] + holes

    def _hook_slit_face(self, a, b, side, c, d, gap, w):
        """Face of the slit of _hook_slit in the sheet's plane, and its two ends."""
        u = (b - a).normalize()
        l = c + gap                 # how far each arc reaches along the tab
        r = (l*l + d*d)/(2*d)       # arc tangent to the straight part, d aside after l
        sweep = math.asin(l/r)

        def arc(p, v):
            """Arc from the straight part's end p, on along v, bending toward side."""
            def at(q): return p + side*(r - r*math.cos(q)) + v*(r*math.sin(q))
            return Part.Arc(at(0), at(sweep/2), at(sweep)).toShape()

        p0, p1 = a + u*c, b - u*c
        start, end = arc(p0, -u), arc(p1, u)
        path = Part.Wire([start.reversed(), Part.makeLine(p0, p1), end])
        return Part.Face(path.makeOffset2D(w/2, openResult=False)), [e.Vertexes[-1].Point for e in (start, end)]

    def _relief_hole(self, at):
        """Round hole through a sheet in the vane frame, centered at the closed end of
        a cut, against tearing from there."""
        t = self.P.thickness
        return Part.makeCylinder(self.P.reliefHoleDia/2, 2*t, vec(at.x, -t, at.z), Y)

    def _join_tab_cuts(self):
        """Cuts along the vane's inner edge into both ends of each join tab, joinTabCutLength
        long, as wide as the room the vane it goes through takes along it, with a
        relief hole at their inner ends, where the barbs bend."""
        P = self.P
        t, w, l = P.thickness, self.join_slit_width, P.joinTabCutLength
        x0 = self.x_inner - w
        cuts = []
        for z0, z1 in self.join_tabs:
            cuts += [Part.makeBox(w, 2*t, l + t).translate(vec(x0, -t, z0 - t)),
                     Part.makeBox(w, 2*t, l + t).translate(vec(x0, -t, z1 - l)),
                     self._relief_hole(vec(x0 + w/2, 0, z0 + l)),
                     self._relief_hole(vec(x0 + w/2, 0, z1 - l))]
        return cuts

    def _top_tab_cuts(self):
        """Horizontal cuts at the base of both top tabs, into both their ends,
        topTabCutLength long, as high as the top parts stacked there: the disc at
        the central tab, topCenterTabCutSheets sheets, two pie slices at the outer
        one, topTabCutSheets; with relief holes at their closed ends."""
        P = self.P
        t, l = P.thickness, P.topTabCutLength
        cuts = []
        for (x0, x1), sheets in zip(self.top_tabs, (P.topCenterTabCutSheets, P.topTabCutSheets)):
            h = sheets*t
            cuts += [Part.makeBox(l + t, 2*t, h).translate(vec(x0 - t, -t, self.height)),
                     Part.makeBox(l + t, 2*t, h).translate(vec(x1 - l, -t, self.height)),
                     self._relief_hole(vec(x0 + l, 0, self.height + h/2)),
                     self._relief_hole(vec(x1 - l, 0, self.height + h/2))]
        return cuts

    @cached_property
    def center_tab(self):
        """Vane frame x of the inner and outer end of the tab through the central disc,
        its outer end topSliceTabGap in from the pie slices' inner edge."""
        P = self.P
        co = math.sqrt((self.slice_inner_radius - P.topSliceTabGap)**2 - self.offset**2)
        return co - P.topCenterTabLength, co

    @cached_property
    def outer_tab(self):
        """Vane frame x of the inner and outer end of the outer top tab, its outer end
        topTabInset in from the vane's outer edge."""
        x1 = self.x_outer - self.P.topTabInset
        return x1 - self.P.topTabWidth, x1

    @cached_property
    def top_tabs(self):
        """Vane frame x of the inner and outer end of both top tabs, the central and
        the outer one."""
        return [self.center_tab, self.outer_tab]

    def _top_slit(self, x0, x1):
        """Straight slit through the top parts where a vane's top tab from x0 to x1
        goes through them, in the vane frame, exactly as long as the tab. With relief
        holes at both its ends."""
        P = self.P
        w, t = P.thickness + P.slotClearance, P.thickness
        return [Part.makeBox(x1 - x0, w, 2*t).translate(vec(x0, -w/2, self.height - t)),
                self._top_relief_hole(x0), self._top_relief_hole(x1)]

    def _top_hook_slit(self, x0, x1):
        """Slit through the top parts where a vane's top tab from x0 to x1 goes through
        them, in the vane frame, see _hook_slit; its ends bend away from the axis."""
        P = self.P
        return self._hook_slit(vec(x0, 0, self.height), vec(x1, 0, self.height), -Y, Z, P.topTabCutLength,
                               P.topSlitCurveOffset, P.topSlitEndClearance, P.thickness + P.slotClearance)

    @cached_property
    def vaneParts(self):
        vane = self._vane()
        return [self.place(vane, ang) for ang in self.angles]

    def _funnel_slot(self):
        """Slab through the funnel where the vane's tab crosses it, in the vane frame,
        and relief holes at both its ends, square to the funnel."""
        P = self.P
        a, b = self.funnel_tab
        n = (b - a).normalize().cross(Y)*P.thickness     # reaches past the funnel surface on both sides
        face = Part.Face(Part.makePolygon([a - n, b - n, b + n, a + n, a - n]))
        holes = [Part.makeCylinder(P.reliefHoleDia/2, 2*n.Length, p - n, n) for p in (a, b)]
        return [du.thicken(face, vec(y=P.thickness + P.slotClearance))] + holes

    def _top_relief_hole(self, x):
        """Relief hole through the top parts at x along the vane, in the vane frame."""
        t = self.P.thickness
        return Part.makeCylinder(self.P.reliefHoleDia/2, 2*t, vec(x, 0, self.height - t), Z)

    @cached_property
    def funnel_tab_angle(self):
        """Angle around the Z axis of the middle of the funnel tab of the vane at angle 0."""
        a, b = self.funnel_tab
        return math.degrees(math.atan2(-self.offset, (a.x + b.x)/2))

    @cached_property
    def funnelParts(self):
        """Three cone segments, each a third of the way round between two vanes'
        funnel tabs, so the seams lie on the tabs: the tab goes through both
        overlapping layers and pins them together. Neighbors overlap by a strip
        funnelOverlap wide along the seam. Near the inner rim, each segment has a
        tongue past its counterclockwise edge, which lies on the next segment and
        tucks through a slit in it; the segments are alike, each with one tongue
        and one slit, near its clockwise edge. The outline's corners are rounded by
        funnelCornerRadius: laid flat, rounded there and wrapped back onto the cone.
        The tongue, its relief holes and the slit are drawn flat too, in true
        lengths, and put onto the cone by prisms through it, see _flat_prism: the
        tongue cut out of the cone and joined on, the holes and the slit cut."""
        P = self.P
        line = Part.makeLine(vec(P.innerWidth/2), vec(P.width/2, 0, self.funnel_height))
        cone = line.revolve(O, Z, 360)
        slots = [self.place(s, ang) for ang in self.angles for s in self._funnel_slot()]
        center = self.funnel_tab_angle + 60
        raw = cone.common(self._wedge(center, P.funnelOverlap/2, -1, self.funnel_height + 1))
        flat, _ = unroll_shape(raw)
        dev = shape_development(raw)
        seg = wrap(du.round_face_corners(flat.Faces[0], P.funnelCornerRadius), dev)
        tongue, prev = self._tongue_frame(dev, center + 60), self._tongue_frame(dev, center - 60)
        seg = seg.fuse(cone.common(self._flat_prism(dev, self._funnel_tongue(*tongue)))).removeSplitter()
        holes = [self._flat_prism(dev, f) for f in self._funnel_tongue_holes(*tongue) + self._funnel_slit(*prev)]
        seg = seg.cut(slots + holes)
        return [seg.copy().rotate(O, Z, ang) for ang in self.angles]

    def _tongue_frame(self, dev, seam):
        """Where the tongue past the segment's edge along the seam at angle seam lies
        in the flat of dev: its middle, on that edge funnelTongueRimDist up the slope
        from the inner rim; the direction along the edge, up the slope; and the one
        square to it, out past the edge."""
        P = self.P
        e = P.funnelOverlap/2
        rot = FreeCAD.Rotation(Z, seam)
        def flat(x, y):
            """Flat point of the cone's point above x, y in the seam frame: x along
            the seam's radial line, y across it, counterclockwise."""
            r = math.hypot(x, y)
            return dev.to_flat(rot.multVec(vec(x, y, (r - P.innerWidth/2)/math.tan(math.radians(P.funnelAngle)))))
        r = P.innerWidth/2 + P.funnelTongueRimDist*math.sin(math.radians(P.funnelAngle))
        x = math.sqrt(r*r - e*e)
        p = flat(x, e)
        t = (flat(x + 1, e) - p).normalize()
        n = vec(-t.y, t.x)
        if (flat(x, e + 1) - p).dot(n) < 0:
            n = -n
        return p, t, n

    def _flat_prism(self, dev, face, depth=5):
        """Solid through the cone where the small flat face lies in the flat of dev:
        its outline followed in even steps, each point put onto the cone and
        projected onto the plane touching the cone at the face's middle, and that
        outline extruded depth to both sides, square to the plane. It meets
        the cone along the face's outline exactly, its walls through the points put
        on it; they lean off square to the cone a little away from the middle,
        nothing through a sheet."""
        sfc = dev.surface
        c = face.CenterOfMass
        mid, _ = dev.to_surface(c.x, c.y)
        n = sfc.normal(*sfc.parameter(mid))
        pts = [dev.to_surface(p.x, p.y)[0] for p in face.OuterWire.discretize(Distance=0.2)]
        if (pts[0] - pts[-1]).Length < 1e-6:
            pts = pts[:-1]
        q = [p - n*(p - mid).dot(n) for p in pts]
        return Part.Face(Part.makePolygon(q + q[:1])).translate(-n*depth).extrude(n*(2*depth))

    @cached_property
    def funnel_slit_width(self):
        """1.5 sheet thicknesses, for the tongue bending through."""
        return 1.5*self.P.thickness + self.P.slotClearance

    @cached_property
    def funnel_stem_length(self):
        """The tongue's stem, out from the segment's edge, funnelTongueCutSheets
        sheets: across the sheet it lies on, down through the slit in it."""
        return self.P.funnelTongueCutSheets*self.P.thickness

    def _funnel_tongue(self, p, t, n):
        """Flat face of the tongue, p, t, n its frame, see _tongue_frame: a dart like
        the top tabs, funnelTongueWidth wide, funnelTongueLength out from the edge.
        Its stem is cut funnelTongueCutLength into both sides, its head's outer
        corners cut back topTabCornerCutSide down the sides and half the width
        along the tip. It starts inside the segment, to join it."""
        P = self.P
        h, c, s = P.funnelTongueWidth/2, P.funnelTongueCutLength, P.topTabCornerCutSide
        d, l = self.funnel_stem_length, P.funnelTongueLength
        def at(u, v): return p + t*u + n*v
        pts = [at(c - h, -1), at(c - h, d), at(-h, d), (at(-h, l), s, h), (at(h, l), h, s),
               at(h, d), at(h - c, d), at(h - c, -1)]
        return Part.Face(du.rounded_polygon(pts))

    def _funnel_tongue_holes(self, p, t, n):
        """Flat faces of the relief holes at the closed ends of the cuts making the
        tongue's stem, p, t, n its frame."""
        P = self.P
        u, v = P.funnelTongueWidth/2 - P.funnelTongueCutLength, self.funnel_stem_length/2
        return [Part.Face(Part.Wire(Part.makeCircle(P.reliefHoleDia/2, p + t*k*u + n*v))) for k in (-1, 1)]

    def _funnel_slit(self, p, t, n):
        """Flat faces of the slit for the previous segment's tongue, p, t, n that
        tongue's frame, see _tongue_frame, funnel_slit_width wide, its far side where
        the tongue's stem ends; and of the relief holes at its ends. Like the top
        parts' hooking slits, see _hook_slit, it is straight along the tongue's
        stem, and past it bends funnelSlitCurveOffset away from that edge,
        reaching funnelSlitEndClearance past the tongue's sides, so its head hooks
        behind it."""
        P = self.P
        h, y = P.funnelTongueWidth/2, self.funnel_stem_length - self.funnel_slit_width/2
        slit, ends = self._hook_slit_face(p + t*-h + n*y, p + t*h + n*y, n, P.funnelTongueCutLength,
                                          P.funnelSlitCurveOffset, P.funnelSlitEndClearance, self.funnel_slit_width)
        holes = [Part.Face(Part.Wire(Part.makeCircle(P.reliefHoleDia/2, q))) for q in ends]
        return [slit] + holes

    def _disc(self, r):
        return Part.Face(Part.Wire(Part.makeCircle(r, vec(z=self.height), Z)))

    def _wedge(self, center, half_width, z0=None, z1=None):
        """Prism from z0 to z1, through the top by default, around the angle center,
        between two lines parallel to the radial seams at center ± 60°, each
        half_width out past its seam."""
        P = self.P
        u = vec(math.cos(math.radians(center)), math.sin(math.radians(center)))
        def ray(ang): return vec(math.cos(math.radians(ang)), math.sin(math.radians(ang)))
        apex = -u*(half_width/math.sin(math.radians(60)))   # where the two lines meet
        L = 2*P.width
        pts = [apex, apex + ray(center - 60)*L, apex + u*2*L, apex + ray(center + 60)*L]
        if z0 is None:
            z0, z1 = self.height - P.thickness, self.height + P.thickness
        face = Part.Face(Part.makePolygon([p + vec(z=z0) for p in pts + pts[:1]]))
        return face.extrude(vec(z=z1 - z0))

    def _slice_wedge(self, ang):
        """Prism through the top between the vane at angle ang and the next one
        counterclockwise, each side topVaneOverlap out past the vane's plane."""
        P = self.P
        L, t, e = 2*P.width, P.thickness, P.topVaneOverlap
        def side(y0, y1, a):
            """Half of the plane, from y0 to y1 in the frame of the vane at a."""
            return self.place(Part.makeBox(2*L, y1 - y0, 2*t).translate(vec(-L, y0, self.height - t)), a)
        return side(-e, L, ang).common(side(-L, e, ang + 120))

    @cached_property
    def topParts(self):
        """The top lying on the vanes: three pie slices and a central disc on their
        inner edges. Each slice lies on two vanes, a third of the way round from one
        to the next counterclockwise, its sides topVaneOverlap past their planes, so
        the slices overlap each other along the vanes. Its outer rim is whole, its
        inner edge an arc topDiscOverlap in from the disc's rim. It has slits for
        the outer tabs of both its vanes: seen from the center, the left one
        straight and exactly as long as the tab, the right one bent at the ends, so
        the tab hooks. The disc has such bent slits for the central tabs, and holds
        the slices' inner edges down. Laid on in turn, the slice with a vane's
        straight slit, the one with its bent one, and the disc. All lie in one
        plane here; in reality they're stacked."""
        P = self.P
        left, right = self._top_slit(*self.outer_tab), self._top_hook_slit(*self.outer_tab)
        center = self._disc(P.topCenterDia/2).cut(
            [self.place(c, ang) for ang in self.angles for c in self._top_hook_slit(*self.center_tab)])
        ring = self._disc(P.width/2 + P.topOverlap).cut(self._disc(self.slice_inner_radius))
        # the ring's seam turned to the middle of the slice, off its corners, where it
        # would leave stubs of arcs too short to round; the slices' corners rounded,
        # then the slits cut
        slices = [du.round_face_corners(ring.copy().rotate(O, Z, ang + 60).common(self._slice_wedge(ang)).Faces[0],
                                        P.topSliceCornerRadius)
                      .cut([self.place(c, ang) for c in right] + [self.place(c, ang + 120) for c in left])
                  for ang in self.angles]
        return [center] + slices

    @cached_property
    def slice_inner_radius(self):
        """The pie slices' inner edge, topDiscOverlap in under the disc's rim."""
        return self.P.topCenterDia/2 - self.P.topDiscOverlap

    def unwrap(self, shp, cost=landscape_diagonal):
        """Part laid flat in the XY plane at z=0. Flat parts are just turned into
        the plane, keeping their exact edges; curved ones (the funnel) are
        developed exactly, holes and all, or where their surface can't be, flattened
        through a mesh, and turned to the angle with the lowest cost of their
        bounding box, see rotate_until."""
        if all(isinstance(f.Surface, Part.Plane) for f in shp.Faces):
            flat = shp.copy()
            rot = FreeCAD.Rotation(shp.Faces[0].normalAt(0, 0), Z)
            flat.Placement = FreeCAD.Placement(O, rot).multiply(flat.Placement)
        else:
            try:
                flat, edges = unroll_shape(shp)
                da, dl = check(shp, flat, edges)
                if da > 1e-3 or dl > 0.05:
                    print(f"warning: developed part off by {da:.2%} in area, {dl:.3f} mm in an edge's length")
            except NotImplementedError as e:
                print(f"warning: {e}, flattened through a mesh")
                flat = du.unwrapShape(self.doc, shp)
            flat = rotate_until(flat, du.linspace(0, 180, 360), cost)
        return flat.translate(vec(z=-flat.BoundBox.ZMin))
