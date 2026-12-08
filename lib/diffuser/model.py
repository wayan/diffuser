import FreeCAD, Part, Mesh, MeshPart, math

import BOPTools.SplitAPI

from functools import cached_property

import diffuser.util as du
import diffuser.tabs as dt
from diffuser.util import vec, X, Y, Z, O, Vector2d
import diffuser.stitch as st

from diffuser.params import BibData, Cone, Params  # noqa: F401 (re-exported)
from diffuser.geometry import rotate_until, landscape_diagonal
from diffuser.develop import unroll_shape, unroll_composite, merge_flat, check, development, shape_development
from diffuser.frustum import ViewFrustum
from diffuser.ruled import RuledStrip

# mm, the length of construction lines and solids that must reach past the whole diffuser
FAR = 600

class Model:
    """
    Geometric model of a flash diffuser: a diffuser cone in front of the flash
    head, closed by a cover and a back plate, with a bib on a second cone.
    Parts are built lazily, each once, as cached properties.
    """

    def __init__(self, doc, P):
        self.doc = doc
        self.P = P

    @cached_property
    def back_plate_point(self):
        """Where the back plate crosses the lens's axis: backPlateAtAxis in front of the
        lens's front."""
        return vec(0, self.P.backPlateAtAxis, 0)

    @cached_property
    def flash_point(self):
        return vec(0, -self.P.flashBehindLens, self.P.topHeight - self.P.flashHeadHeight)

    @cached_property
    def cover_back_point(self):
        """Where the cover's back edge lies, at the head's bottom, on its middle: on the
        back plate's top edge, backPlateTopBehindFlash behind the head's front; the back
        edge in the XZ plane through it."""
        return self.flash_point - Y*self.P.backPlateTopBehindFlash

    @cached_property
    def view(self):
        """What the lens sees, a ViewFrustum, the lens's front at y = 0: from
        viewMeasured if given, else from the chip and the focal length, its tip, the
        lens's entrance pupil, viewTipBehindFront behind the lens's front; then moved
        viewTipShift forward, a manual correction."""
        P = self.P
        if P.viewMeasured:
            view = ViewFrustum.measured(*P.viewMeasured)
        else:
            view = ViewFrustum.from_lens(P.sensorWidth, P.sensorHeight, P.lensFocal, P.viewTipBehindFront)
        return ViewFrustum(view.tip + Y*P.viewTipShift, view.half_h, view.half_v)

    @cached_property
    def view_cutter(self):
        """What the diffuser is cut by instead of the bare view: the view with its
        margins, its rectangle rounded by viewRounding, so it holds the whole view
        and the diffuser's edge along it comes out smooth; from the lens's front to
        2·FAR ahead."""
        P = self.P
        return self.view.rounded_solid(0, 2*FAR, P.viewMarginAngle, P.viewMarginOffset, P.viewRounding)

    @cached_property
    def view_solid(self):
        """The view with its margins, from the lens's front to FAR/2 ahead, for showing:
        the diffuser must stay outside it."""
        P = self.P
        return self.view.solid(0, FAR/2, P.viewMarginAngle, P.viewMarginOffset)

    @cached_property
    def front_tab_params(self):
        """The diffuser's front tabs, and the cover's slits for them, along front_rim, as
        (start, end) parameter pairs: frontTabCount of them, frontTabWidth long,
        spread evenly along its length, as far from each other as from its ends; or
        where frontTabLayout is "original", at the original fractions of its length."""
        width = self.P.frontTabWidth

        rim = self.front_rim
        if self.P.frontTabLayout == "regular":
            n = self.P.frontTabCount
            return [tuple(rim.Curve.parameterAtDistance(rim.Length*(k + 1)/(n + 1) + j*width/2, rim.FirstParameter)
                          for j in (-1, 1)) for k in range(n)]
        ps = []
        s = [0.12, 0.23, 0.37, 0.5]
        for l in du.lerp_list(0, rim.Length, s + [1-i for i in s[:-1][::-1]]):
            ps.append(tuple(rim.Curve.parameterAtDistance(l+k*width/2, rim.FirstParameter) for k in (-1,1)))

        if self.P.skipMiddleTab:
            ps.pop(len(ps)-3)
            ps.pop( 2)

        return ps

    @cached_property
    def back_plate_tab_params(self):
        n = 1
        width = self.P.backPlateTabWidth
        first = self.P.backPlateTabStart

        rim = self.back_plate_rim
        u_left = rim.FirstParameter

        return [
            tuple( rim.Curve.parameterAtDistance(l+k*width/2, u_left) for k in (-1,1))
                for l in du.linspace(first, rim.Length-first, n)
        ]

    @cached_property
    def bib_surface(self):
        return self._bib_cone_geom.shape.Surface

    @cached_property
    def back_plate_plane(self):
        """Builds the construction plane for the back plate block: through
        back_plate_point, on the lens's axis, and its top under the flash head,
        backPlateTopBehindFlash behind the head's front bottom edge."""
        pt0 = self.back_plate_point
        pt1 = self.cover_back_point
        return Part.Plane(pt0, (pt0-pt1).cross(X))

    @staticmethod
    def _cone_through(pt0, pts, tip):
        """Cone with its apex at tip, through the points pts, pt0 among them: its axis
        is the direction equally far from the directions to them all, and it's made
        by turning the line from the tip along pt0's direction mirrored about the
        axis, FAR long, all the way round."""
        axis  = du.circumcenter(*[(p - tip).normalize() for p in pts])
        A     = pt0 - tip
        vDown = 2*(A.dot(axis)/axis.dot(axis))*axis - A
        cone  = Part.makeLine(tip, tip + vDown.normalize()*FAR).revolve(tip, axis, 360)
        return Cone(shape=cone, tip=tip, axis=axis)

    @cached_property
    def _diffuser_cone_geom(self):
        """The diffuser's cone, its apex diffuserConeTipShift from the diffuser's top back."""
        pt0, pt1 = self.diffuser_top_point, self.diffuser_bottom_point
        tip = pt0 + self.P.diffuserConeTipShift*du.angle_vec(self.P.diffuserConeAngle, -Y, -Z)
        return self._cone_through(pt0, [pt0, pt1, du.flip_x(pt1)], tip)

    @cached_property
    def diffuser_cone(self):
        return self._diffuser_cone_geom.shape

    @cached_property
    def _bib_cone_geom(self):
        """The bib's cone, its apex bibConeTipShift from the bib's middle point."""
        pt1, pt0, pt2 = self.bib_pts
        tip = pt0 + self.P.bibConeTipShift*du.angle_vec(self.P.bibConeAngle, -Y, Z)
        return self._cone_through(pt0, [pt0, pt1, pt2], tip)

    @staticmethod
    def _checked_face(surface, wire):
        """Face on the surface bounded by the wire, validated and checked."""
        face = Part.Face(surface, wire)
        face.validate()
        face.check()
        return face

    def _back_plate_y(self, z):
        intersections, _ = self.back_plate_plane.intersect(Part.Line(vec(0, -100, z), vec(0, 100, z)))
        p = intersections[0]
        return p.Y

    @cached_property
    def bib_pts(self):
        # points in x,z
        r = self.P.lensDia/2
        pts2d = [ (-(r+15), 0),  (0, -(r+15)) ]
        pts = [ vec(x, self._back_plate_y(z),z) for x, z in pts2d ]
        return [ *pts, du.flip_x(pts[0]) ]

    @cached_property
    def bib_edge(self):
        pt0, pt1, pt2 = self.bib_pts

        # Step 1 — intersect the two surfaces at shape level
        # (assuming you have Face objects for both)
        section = self.bib_cone.section(self.back_plate_plane.toShape())

        # Step 2 — find the edge that passes through pt1
        edges = [ e for e in section.Edges if du.point_on_edge(pt1, e) ]

        # Step 3 — trim to [pt0, pt2] along that edge
        curve = edges[0].Curve
        return Part.Edge(curve, curve.parameter(pt0), curve.parameter(pt2))

    @cached_property
    def bib_side_face(self):
        """Face on bib_surface bounded by:
        - back edge : bib_cone ∩ back_plate_plane  (trimmed to where the side edges start)
        - left/right: bib_cone ∩ diffuser_base
        - front edge: bezier on bib_surface joining the two open front endpoints
        All edges are expressed as 2-D curves on bib_surface so the wire is guaranteed connected.
        """
        section   = self.bib_cone.section(self.diffuser_base)
        all_edges = section.Edges

        left_edge  = next(e for e in all_edges if e.CenterOfMass.x < 0)
        right_edge = next(e for e in all_edges if e.CenterOfMass.x > 0)

        # Orient each side edge so its first point is the back (closer to the back plate)
        axis = self.back_plate_plane.Axis
        pos  = self.back_plate_plane.Position
        def dist_bp(pt): return abs(axis.dot(pt - pos))
        def orient_back_first(e):
            fp, lp = e.valueAt(e.FirstParameter), e.valueAt(e.LastParameter)
            return e if dist_bp(fp) < dist_bp(lp) else du.reverse_edge(e)

        left_edge  = orient_back_first(left_edge)
        right_edge = orient_back_first(right_edge)

        pt_bl = left_edge.valueAt(left_edge.FirstParameter)   # back-left
        pt_br = right_edge.valueAt(right_edge.FirstParameter) # back-right
        pt_fl = left_edge.valueAt(left_edge.LastParameter)    # front-left
        pt_fr = right_edge.valueAt(right_edge.LastParameter)  # front-right

        uv = self.bib_surface.parameter  # 3-D point → (u, v) on bib_surface

        # Back edge: trim bib_edge to [pt_bl, pt_br], sample in UV to stay on bib_surface
        bib_e  = self.bib_edge
        p_bl_u = bib_e.Curve.parameter(pt_bl)
        p_br_u = bib_e.Curve.parameter(pt_br)
        lo, hi = sorted([p_bl_u, p_br_u])
        back_uvs = (
            [uv(pt_bl)]
            + [uv(bib_e.Curve.value(t)) for t in du.linspace(lo, hi, 8)[1:-1]]
            + [uv(pt_br)]
        )

        # Side edge UV lists (first point = back, last point = front)
        def edge_uvs(e, n=12): return [uv(pt) for pt in e.discretize(n)]

        uv_fr  = uv(pt_fr)
        uv_fl  = uv(pt_fl)
        uv_mid = tuple((a + b) / 2 for a, b in zip(uv_fr, uv_fl))

        # All four edges as 2-D beziers on bib_surface → endpoints guaranteed to match
        wire = Part.Wire([
            du.bez2d(back_uvs).toShape(self.bib_surface),                            # back  L→R
            du.bez2d(edge_uvs(right_edge)).toShape(self.bib_surface),                # right B→F
            du.bez2d([uv_fr, uv_mid, uv_fl]).toShape(self.bib_surface),             # front R→L
            du.bez2d(list(reversed(edge_uvs(left_edge)))).toShape(self.bib_surface), # left  F→B
        ])
        return self._checked_face(self.bib_surface, wire)

    @cached_property
    def bib_cone(self):
        return self._bib_cone_geom.shape

    @cached_property
    def cone_limiter(self):
        """Solid bounding the diffuser cone from the side: the side curve swept along X."""
        # both curves start and end at their first and last control points
        pts = self.side_curve_pts()
        pt0, pt1 = pts[0], pts[-1]
        y   = -FAR/2*Y
        f   = Part.Face(Part.Wire([ Part.makeLine(y + pt0.z*Z, pt0), *self.side_curve_edges(), Part.makeLine(pt1, y + pt1.z*Z), Part.makeLine(y + pt1.z*Z, y + pt0.z*Z)  ]))
        ext = FAR*X
        return du.thicken(f, ext)

    @cached_property
    def front_rim(self):
        """The diffuser's front edge: the side curve projected onto the cone along X,
        running from -X to +X."""
        sc = self.side_curve()
        sc.translate(FAR/2*X)
        proj = self.diffuser_cone.makeParallelProjection(sc, -X)
        # in pieces: the cone's seam, along its top line, splits it in its middle, and
        # the side curve's straight continuation above may add bits; the pieces
        # chained and redrawn as one edge
        edges = [e for e in proj.Edges if e.Length > 0.5]
        print("front rim: projected in " + ", ".join(f"{e.Length:.1f}" for e in edges) + " mm pieces")
        if len(edges) == 1:
            e = edges[0]
        else:
            pts = Part.Wire(Part.__sortEdges__(edges)).discretize(Distance=1.0)
            if pts[0].x > pts[-1].x:      # from -X, as it's needed
                pts.reverse()
            # its parameter from 0 to 1, by length along it: sub_edge and front_tab_params
            # take a parameter for a fraction of the range, which only holds on 0 to 1
            run = [0.0]
            for p, q in zip(pts, pts[1:]):
                run.append(run[-1] + (q - p).Length)
            bs = Part.BSplineCurve()
            bs.interpolate(Points=pts, Parameters=[r/run[-1] for r in run])
            e = bs.toShape()

        fpt, lpt = map(e.valueAt, e.ParameterRange)
        if fpt.x > lpt.x:
            return du.reverse_edge(e)
        return e

    @cached_property
    def back_plate_half_space(self):
        """Everything behind the back plate, on the side back_plate_normal points to, as
        far as anything reaches."""
        return self._half_space(self.back_plate_point, self.back_plate_normal)

    @cached_property
    def back_plate_normal(self):
        """Unit normal of the back plate's plane, its axis, pointing behind it."""
        return FreeCAD.Vector(self.back_plate_plane.Axis).normalize()

    @staticmethod
    def _half_space(point, normal):
        """Everything on the side normal points to of the plane through point square to
        normal, as far as anything reaches: a square of side 4·FAR in the plane,
        around point, made a block 2·FAR deep. The plane must hold the X direction,
        as all the diffuser's bounding planes do."""
        n = vec(*normal).normalize()
        a = X*(2*FAR)
        b = n.cross(X).normalize()*(2*FAR)
        c = point
        square = Part.Face(Part.makePolygon([c + a + b, c - a + b, c - a - b, c + a - b, c + a + b]))
        return square.extrude(n*(2*FAR))

    def side_curve(self):
        """The diffuser's side curve, seen from the side, at x = 0, as a wire from its
        bottom up past the cover's height: the cone is kept behind it. As
        sideCurve, a conic, or the original spline."""
        return Part.Wire(self.side_curve_edges())

    def side_curve_edges(self):
        """The side curve's edges, in order, from its bottom up."""
        pts = self.side_curve_pts()
        if self.P.sideCurve == "spline":
            return [Part.BSplineCurve(pts).toShape()]
        p0, p1, p2, p3 = pts
        c = Part.BezierCurve()
        c.setPoles([p0, p1, p2])
        c.setWeight(2, self.P.sideCurveRho/(1 - self.P.sideCurveRho))   # poles from 1
        return [c.toShape(), Part.makeLine(p2, p3)]

    def side_curve_pts(self):
        """The side curve's control points, as sideCurve."""
        if self.P.sideCurve == "spline":
            return self.side_curve_spline_pts()
        return self.side_curve_conic_pts()

    def side_curve_conic_pts(self):
        """The conic's poles, and the end of its straight continuation: from the bottom
        point, leaving along the floor, to the top front, arriving sideCurveTopLean
        degrees from vertical, leaning forward; its middle pole where those two
        directions meet. It goes on straight past the top, without a kink."""
        p0 = (1*self.diffuser_bottom_point).scale(0,1,1)
        cone_dir = du.angle_vec(self.P.diffuserConeAngle, Y, Z)
        top = self.diffuser_top_point
        p2 = top + (self.P.frontHeight - top.z)/cone_dir.z * cone_dir
        t, a = math.radians(self.P.diffuserFloorTilt), math.radians(self.P.sideCurveTopLean)
        d0 = vec(0, math.cos(t), math.sin(t))       # along the floor, forward
        d2 = vec(0, math.sin(a), math.cos(a))       # at the top, upward
        # p0 + s·d0 = p2 - r·d2, in YZ
        d = p2 - p0
        det = d0.y*d2.z - d0.z*d2.y
        s = (d.y*d2.z - d.z*d2.y)/det
        r = (d0.y*d.z - d0.z*d.y)/det
        if s <= 0 or r <= 0:
            raise ValueError(f"side curve: its end directions don't meet between its ends "
                             f"(s {s:.1f}, r {r:.1f}); change sideCurveTopLean or diffuserFloorTilt")
        return [p0, p0 + s*d0, p2, p2 + 200*d2]

    def side_curve_spline_pts(self):
        """The original side curve's points, a spline through them, with its dent."""
        pt0 = self.diffuser_top_point
        pt1 = (1*self.diffuser_bottom_point).scale(0,1,1)
        # top front of the diffuser
        cone_dir = du.angle_vec(self.P.diffuserConeAngle, Y, Z)
        ptFront = pt0 + (self.P.frontHeight - pt0.z)/cone_dir.z * cone_dir

        # curve going slightly down
        down = self.P.lensDia / 3
        pt1d = pt1 - down*Z
        ptfd = ptFront.y*Y + pt1d.z*Z
        return [pt1,
            *du.lerp_list(pt1d,ptfd,[0.3,0.7]),
            du.lerp(ptfd,ptFront,0.48),
            du.lerp(ptfd, ptFront, 0.72)-50*Y,
            du.lerp(ptfd,ptFront,0.9),
            ptFront, ptFront + 200 *Z ]

    @cached_property
    def diffuser_base(self):
        """The main diffuser shape: the cone within the side curve, cut by the back
        plate's whole half-space, so no piece of the cone, even near its apex, is left
        behind the plate."""
        return self.diffuser_cone.common(self.cone_limiter).cut(self.back_plate_half_space)

    @cached_property
    def diffuser_by_view(self):
        """The diffuser's cone bounded by the lens's view instead of the side curve:
        a face on the cone from the back plate to one smooth front edge, as far
        forward as the view, with its margins and rounding, the cover's top and the
        front reach allow, see diffuser_edge_reach; above the floor, through its
        bottom corners. Bare, no tabs or holes, to compare with diffuser_base."""
        sfc, us, _, v_low, smooth = self.diffuser_edge_reach
        # the face on the cone: from far back, toward its apex, to the smoothed front
        # edge, between the first and last line it holds; the back plate and the
        # floor then trim it
        front = Part.Geom2d.BSplineCurve2d()
        front.interpolate([Vector2d(u, v) for u, v in zip(us, smooth)])
        corners = [Vector2d(us[-1], smooth[-1]), Vector2d(us[-1], v_low),
                   Vector2d(us[0], v_low), Vector2d(us[0], smooth[0])]
        edges = [front.toShape(sfc)] + [Part.Geom2d.Line2dSegment(a, b).toShape(sfc)
                                       for a, b in zip(corners, corners[1:])]
        # the wire's way round decides the face's side; the bounded one is the smaller
        faces = []
        for w in (Part.Wire(edges), Part.Wire(edges).reversed()):
            try:
                f = Part.Face(sfc, w)
                f.validate()
                if f.isValid() and f.Area > 0:
                    faces.append(f)
            except Exception:
                pass
        if not faces:
            raise ValueError("diffuser: no face on the cone within its front edge")
        face = min(faces, key=lambda f: f.Area)
        return face.cut([self.back_plate_half_space, self.diffuser_floor_half_space])

    @cached_property
    def diffuser_front_reach(self):
        """y of the plane across the front the diffuser's top ends at: diffuserReach, or
        where the cone's top line, from the diffuser's top point, reaches frontHeight,
        the cover's top, as the old side curve's front did. Ending the top at a plane
        across the front gives it an arch, where the cover's height would end it flat."""
        P = self.P
        if P.diffuserReach is not None:
            return P.diffuserReach
        pt0 = self.diffuser_top_point
        d = du.angle_vec(P.diffuserConeAngle, Y, Z)
        return (pt0 + d*((P.frontHeight - pt0.z)/d.z)).y

    def _diffuser_allowed(self):
        """Whether a point may be diffuser: in front of the back plate, above the floor,
        below the cover's top and behind diffuser_front_reach, and outside the view,
        with its margins, its rectangle rounded."""
        P = self.P
        plate_n = self.back_plate_normal
        plate_c = self.back_plate_point
        t = math.radians(P.diffuserFloorTilt)
        floor_c = self.diffuser_bottom_point
        floor_down = vec(0, math.sin(t), -math.cos(t))
        y_front, top, view = self.diffuser_front_reach, P.frontHeight, self.view

        def allowed(p):
            return ((p - plate_c).dot(plate_n) < 0 and (p - floor_c).dot(floor_down) < 0
                    and p.z <= top and p.y <= y_front
                    and not view.inside_rounded(p, P.viewMarginAngle, P.viewMarginOffset, P.viewRounding))
        return allowed

    @cached_property
    def diffuser_edge_reach(self):
        """The diffuser's front edge, as reach along the cone's lines: the cone's
        surface, the angles u of its lines around the diffuser, their raw reach and
        smoothed reach, as the surface's parameter v along each, and a v behind the
        back plate on them all.

        Along each line, from the apex outward, the diffuser is where _diffuser_allowed:
        from where the line comes in front of the back plate to where it first leaves
        that, its raw reach. The smoothed reach is the raw reach bent, each line's
        no longer than any line's plus a parabola in their angle apart, of
        diffuserEdgeBend mm over 10°, so a notch becomes a dip only as wide as its
        depth needs; then its least over diffuserEdgeSmoothing degrees around,
        averaged over as many. Smooth, and nowhere longer than the raw reach, so
        the edge never shows."""
        P = self.P
        face = self.diffuser_cone.Faces[0]
        sfc = face.Surface
        _, _, vmin, vmax = face.ParameterRange
        allowed = self._diffuser_allowed()
        uc = sfc.parameter(self.diffuser_top_point)[0]

        n, steps = 720, 240
        dv = (vmax - vmin)/steps

        def reach(u):
            """(where the line comes in, how far it reaches), or None."""
            vs = [vmin + dv*(k + 0.5) for k in range(steps)]
            ok = [allowed(sfc.value(u, v)) for v in vs]
            if True not in ok:
                return None
            i = ok.index(True)
            j = next((k for k in range(i, steps) if not ok[k]), None)
            if j is None:
                return vs[i], vmax
            lo, hi = vs[j - 1], vs[j]      # refined, allowed at lo, not at hi
            for _ in range(20):
                m = (lo + hi)/2
                if allowed(sfc.value(u, m)):
                    lo = m
                else:
                    hi = m
            return vs[i], lo

        us = [uc - math.pi + 2*math.pi*k/n for k in range(n + 1)]
        reaches = [reach(u) for u in us]
        mid = n//2
        if reaches[mid] is None:
            raise ValueError("diffuser: its top line has nothing in front of the back plate")
        first, last = mid, mid
        while first > 0 and reaches[first - 1] is not None:
            first -= 1
        while last < n and reaches[last + 1] is not None:
            last += 1
        us, reaches = us[first:last + 1], reaches[first:last + 1]
        raw = [r for _, r in reaches]

        k = len(raw)
        # each line's reach no longer than any line's plus a parabola in their angle
        # apart: a notch becomes a dip whose flanks bend at most diffuserEdgeBend over
        # 10°, as wide as its depth needs, not a fixed window wider
        per_step = 360/n
        c = P.diffuserEdgeBend/(10/per_step)**2
        bent = [min(raw[j] + c*(i - j)**2 for j in range(k)) for i in range(k)]
        # then smoothed over diffuserEdgeSmoothing: its least around, averaged over as
        # many, nowhere longer than before
        w = max(1, round(P.diffuserEdgeSmoothing/per_step))
        eroded = [min(bent[max(0, i - w):i + w + 1]) for i in range(k)]
        smooth = []
        for i in range(k):
            js = range(max(0, i - w), min(k, i + w + 1))
            weights = [w + 1 - abs(j - i) for j in js]
            smooth.append(sum(eroded[j]*c for j, c in zip(js, weights))/sum(weights))

        v_low = max(vmin + dv, min(b for b, _ in reaches) - 10)
        print(f"diffuser: edge over {math.degrees(us[-1] - us[0]):.0f}° of the cone, "
              f"shortened by smoothing up to {max(r - s for r, s in zip(raw, smooth)):.1f} along its lines")
        return sfc, us, raw, v_low, smooth

    @cached_property
    def diffuser_floor_half_space(self):
        """Everything below the diffuser's floor, as far as anything reaches: the
        floor is the plane through the diffuser's two bottom corners, where it
        meets the back plate, holding X, horizontal but for diffuserFloorTilt,
        rising toward the front. What the cover can't close, the cone's part
        reaching forward below and beside the lens, lies below it."""
        t = math.radians(self.P.diffuserFloorTilt)
        c = vec(0, self.diffuser_bottom_point.y, self.diffuser_bottom_point.z)
        return self._half_space(c, vec(0, math.sin(t), -math.cos(t)))    # down, from the floor

    @cached_property
    def back_plate_rim(self):
        s = self.back_plate_plane.toShape().section(self.diffuser_cone)
        e = s.SubShapes[0]
        pt = self.diffuser_bottom_point
        p0 = e.Curve.parameter(pt)
        p1 = e.Curve.parameter(du.flip_x(pt))
        pts = [ e.valueAt(p) for p in du.linspace(p0,p1,40) ]
        if pts[0].x < pts[-1].x:
            pts.reverse()
        return Part.BSplineCurve(pts).toShape()

    @cached_property
    def flash_side_point(self):
        # Flash head profile points
        return self.cover_back_point + X*(self.P.flashHeadWidth/2 + self.P.flashHeadSpaceLeft)

    def cover_back_rim_pts(self):
        w  = self.P.flashHeadWidth

        # Flash head profile points
        pt0 = self.cover_back_point - w/2*X - self.P.flashHeadSpaceLeft*X
        pt1 = pt0 + self.P.flashHeadHeight*Z 
        pt2 = pt1 + self.P.flashHeadSpaceUp*Z 
        # pts = du.lerp_list(pt0,pt1,[0,0.3,0.6,0.8,0.8,1,1,1,1]) + du.lerp_list(pt2, du.flip_x(pt2),[0, 0.5]) 
        pts = [ *map(du.lerp_fn(pt0,pt1),[0,0.3,0.6,0.8,0.8,1,1,1,1]),  *map(du.lerp_fn(pt2, du.flip_x(pt2)),[0, 0.5]) ]

        return [*pts, *map(du.flip_x, pts[:-1][::-1]) ]

    @cached_property
    def cover_back_rim(self):
        """Builds the profile curve for the flash head rim: as coverBackShape, short
        sides and an elliptical arc over the head, or the original spline."""
        if self.P.coverBackShape == "spline":
            return Part.BSplineCurve(self.cover_back_rim_pts()).toShape()
        return self.cover_back_rim_ellipse

    @cached_property
    def cover_back_rim_ellipse(self):
        """The cover's back edge around the flash head, in the XZ plane through the back
        plate's top edge, cover_back_point: straight up coverBackSide from the head's
        bottom, flashHeadSpaceLeft out from its sides, then half an ellipse over the
        head, tangent to both sides, its top coverBackTopSpace above the head's top.
        One spline through points close along it, as the cover needs one edge; from
        the left, -X, up, over and down."""
        P = self.P
        a = P.flashHeadWidth/2 + P.flashHeadSpaceLeft     # the ellipse's half-width
        c = self.cover_back_point + P.coverBackSide*Z      # its center, at the sides' tops
        b = P.topHeight + P.coverBackTopSpace - c.z        # its height above them
        if b <= 0:
            raise ValueError(f"cover's back edge: its sides, {P.coverBackSide} mm, reach over its top")
        # the head's top corners must stay inside it
        if P.topHeight > c.z:
            fit = (P.flashHeadWidth/2/a)**2 + ((P.topHeight - c.z)/b)**2
            if fit > 1:
                z = c.z + b*math.sqrt(max(0, 1 - (P.flashHeadWidth/2/a)**2))
                print(f"warning: the cover's back edge passes {P.topHeight - z:.1f} mm below "
                      f"the flash head's top corners; widen flashHeadSpaceLeft, lengthen "
                      f"coverBackSide or raise coverBackTopSpace")
        bottom = c - P.coverBackSide*Z
        side = [bottom - a*X + P.coverBackSide*Z*k/20 for k in range(20)]
        arc = [c + a*math.cos(t)*X + b*math.sin(t)*Z for t in du.linspace(math.pi, 0, 61)]
        pts = [*side, *arc, *map(du.flip_x, reversed(side))]
        bs = Part.BSplineCurve()
        bs.interpolate(pts)
        return bs.toShape()

    @staticmethod
    def ruling_twist(f, s, b, u):
        """How much the surface turns along the ruling from f at s to b at u, in degrees:
        the angle between its tangent planes at the two ends; 0 where developable."""
        r = b.valueAt(u) - f.valueAt(s)
        nf, nb = f.derivative1At(s).cross(r), b.derivative1At(u).cross(r)
        if nf.Length < 1e-9 or nb.Length < 1e-9:
            return 0.0
        return math.degrees(math.acos(min(1.0, abs(nf.dot(nb))/(nf.Length*nb.Length))))

    @cached_property
    def cover_pairing_path(self):
        """The cover's rulings for a developable surface, as a path through both edges'
        samples: front_rim and cover_back_rim each sampled by length, the path from both
        starts to both ends, each step on along the front, the back or both, so its
        rulings never cross and the first and last join the edges' ends. Of all such
        paths, the one whose rulings twist least in all, by ruling_twist: holding the
        back point while the front goes on makes a fan, where that fits. As (front,
        back) parameter pairs."""
        f, b = self.front_rim, self.cover_back_rim
        nf, nb = 140, 140

        def samples(e, n):
            ps = [e.FirstParameter, *(e.getParameterByLength(e.Length*k/n) for k in range(1, n)), e.LastParameter]
            return ps, [e.valueAt(p) for p in ps], [e.derivative1At(p) for p in ps]
        sf, pf, tf = samples(f, nf)
        sb, pb, tb = samples(b, nb)
        return [(sf[i], sb[j]) for i, j in self._least_twist_path(pf, tf, pb, tb)]

    @staticmethod
    def _least_twist_path(pf, tf, pb, tb):
        """See RuledStrip.least_twist_path."""
        return RuledStrip.least_twist_path(pf, tf, pb, tb)

    @cached_property
    def cover_dev_triangles(self):
        """The cover as flat triangles along cover_pairing_path, each sharing the ruling
        it starts from with the one before, with its third corner on: a step along one
        edge one triangle, a step along both a quad split in two. As (ruling front,
        ruling back, new corner, whether that's on the front edge); and how far, in
        mm, the quads' fourth corners are from their first triangles' planes, at
        most: 0 where developable."""
        f, b = self.front_rim, self.cover_back_rim
        path = self.cover_pairing_path
        tris, off = [], 0.0
        for (s0, u0), (s1, u1) in zip(path, path[1:]):
            F0, B0, F1, B1 = f.valueAt(s0), b.valueAt(u0), f.valueAt(s1), b.valueAt(u1)
            if s1 != s0:
                tris.append((F0, B0, F1, True))
                F0 = F1
            if u1 != u0:
                if s1 != s0:        # a quad: its fourth corner against the first triangle
                    n = (tris[-1][1] - tris[-1][0]).cross(F1 - tris[-1][0])
                    if n.Length > 1e-12:
                        off = max(off, abs((B1 - tris[-1][0]).dot(n.normalize())))
                tris.append((F0, B0, B1, False))
        return tris, off

    @cached_property
    def cover_dev(self):
        """The cover from cover_dev_triangles, as a shell."""
        tris, _ = self.cover_dev_triangles
        return Part.Shell([Part.Face(Part.makePolygon([p, q, r, p])) for p, q, r, _ in tris
                           if (q - p).cross(r - p).Length > 1e-6])     # none too thin to be a face

    @cached_property
    def cover_dev_layout(self):
        """cover_dev laid flat in the XY plane: triangle after triangle, each against the
        ruling it shares with the one before, on that ruling's other side, so every
        edge keeps its length exactly. As a dict: tris3d and tris2d, each triangle in
        3D and flat, corner for corner; fronts and backs, the front and back edges'
        points flat; fronts3d, backs3d, in 3D; and rulings, for each front point the
        back points' indices it's joined to."""
        tris, _ = self.cover_dev_triangles

        def lay(P, Q, dP, dQ, ref):
            """The point dP from P and dQ from Q, on the side of PQ away from ref."""
            L = (Q - P).Length
            e = (Q - P)*(1/L)
            along = (dP*dP - dQ*dQ + L*L)/(2*L)
            h = math.sqrt(max(0.0, dP*dP - along*along))
            nrm = vec(-e.y, e.x, 0)
            if ref is not None and nrm.dot(ref - P) > 0:
                nrm = -nrm
            return P + e*along + nrm*h

        F, B, _, _ = tris[0]
        fronts, backs, fronts3d, backs3d = [vec(0, 0, 0)], [vec(0, (B - F).Length, 0)], [F], [B]
        rulings = [[0]]
        tris3d, tris2d = [], []
        P, Q, ref = fronts[0], backs[0], None       # the current ruling, flat, and the corner left behind
        for F, B, N, on_front in tris:
            M = lay(P, Q, (N - F).Length, (N - B).Length, ref)
            tris3d.append((F, B, N))
            tris2d.append((P, Q, M))
            if on_front:
                fronts.append(M)
                fronts3d.append(N)
                rulings.append([len(backs) - 1])
                P, ref = M, P
            else:
                backs.append(M)
                backs3d.append(N)
                rulings[-1].append(len(backs) - 1)
                Q, ref = M, Q
        return dict(tris3d=tris3d, tris2d=tris2d, fronts=fronts, backs=backs,
                    fronts3d=fronts3d, backs3d=backs3d, rulings=rulings)

    @staticmethod
    def _spline_through(pts):
        """An edge, a spline through the points."""
        bs = Part.BSplineCurve()
        bs.interpolate(pts)
        return bs.toShape()

    def _dev_map(self, p, src, dst):
        """See RuledStrip.map_point."""
        return RuledStrip.map_point(p, src, dst)

    def cover_to_3d(self, q):
        """A point on the flat cover in 3D, on the cover."""
        L = self.cover_dev_layout
        return self._dev_map(q, L["tris2d"], L["tris3d"])

    @cached_property
    def cover_dev_margin(self):
        """The flat cover's front margin edge: the flat front edge moved coverFrontMargin
        out, square to itself, in the flat, at each of its points: a constant width
        of sheet in front of it, round the slits too, its edge smooth however the
        rulings fan. Out: away from the back edge, the way the point's ruling runs."""
        L = self.cover_dev_layout
        fronts, backs = L["fronts"], L["backs"]
        pts = []
        for k, (fp, bis) in enumerate(zip(fronts, L["rulings"])):
            a, b = fronts[max(k - 1, 0)], fronts[min(k + 1, len(fronts) - 1)]
            e = (b - a).normalize()
            n = vec(-e.y, e.x, 0)
            if n.dot(fp - backs[bis[0]]) < 0:
                n = -n
            pts.append(fp + n*self.P.coverFrontMargin)
        return pts

    @cached_property
    def cover_dev_slits(self):
        """The front tabs' slits, front_tab_params along front_rim, on the flat cover, by
        length: the flat front edge is the rim's own points laid flat, lengths kept, so
        each slit is the piece of it as far along it, as a fraction of its length, as
        the tab is along the rim; no mapping. Widened to the sheet's thickness, its ends
        round. As faces."""
        rim, t = self.front_rim, self.P.thickness
        fronts = self.cover_dev_layout["fronts"]
        flat_length = self._length(fronts)
        faces = []
        through = self._spline_through
        for ps in self.front_tab_params:
            # the tab's ends, as fractions of the rim's length, the same along the flat edge
            a, b = sorted(rim.Curve.length(rim.FirstParameter, u)/rim.Length*flat_length for u in ps)
            pts = self._along(fronts, a, b)
            if len(pts) == 2:                   # a straight piece: a point between, for the splines
                pts.insert(1, (pts[0] + pts[1])*0.5)
            side = []
            for i, p in enumerate(pts):
                q0, q1 = pts[max(i - 1, 0)], pts[min(i + 1, len(pts) - 1)]
                d = (q1 - q0).normalize()
                side.append(vec(-d.y, d.x, 0)*(t/2))
            left = [p + n for p, n in zip(pts, side)]
            right = [p - n for p, n in zip(pts, side)][::-1]
            d0, d1 = (pts[1] - pts[0]).normalize(), (pts[-1] - pts[-2]).normalize()
            # its sides splines, its ends half circles round them
            faces.append(Part.Face(Part.Wire([
                through(left),
                Part.Arc(left[-1], pts[-1] + d1*(t/2), right[0]).toShape(),
                through(right),
                Part.Arc(right[-1], pts[0] - d0*(t/2), left[0]).toShape()])))
        return faces

    @staticmethod
    def _along(pts, a, b):
        """The polyline pts from a to b mm along it, a < b, its ends interpolated."""
        out, run = [], 0.0
        for p, q in zip(pts, pts[1:]):
            seg = (q - p).Length
            if seg == 0:
                continue
            if not out and run + seg >= a:
                out.append(p + (q - p)*((a - run)/seg))
            if run + seg >= b:
                out.append(p + (q - p)*((b - run)/seg))
                return out
            if out and run + seg > a + 1e-9:
                out.append(q)
            run += seg
        return out      # b at its very end: its last point's in already

    @staticmethod
    def _length(pts):
        return sum((q - p).Length for p, q in zip(pts, pts[1:]))

    def _piece(self, pts):
        """An edge through the points: a spline, a line where there are too few."""
        return Part.makeLine(pts[0], pts[-1]) if len(pts) < 3 else self._spline_through(pts)

    def _dev_flap(self, A, B, away, depth=None, r=5):
        """A flap on the flat cover, folded along its edge from A to B: that chord moved
        depth, by default flashFlapDepth, a flash flap, as the 3D one extrudes the
        back edge's piece straight back, square to it toward away's side, its outer
        corners rounded r. As its outline from A to B, edges."""
        P = self.P
        depth = P.flashFlapDepth if depth is None else depth
        e = (B - A).normalize()
        n = vec(-e.y, e.x, 0)
        if n.dot(away) < 0:
            n = -n
        CA, CB = A + n*depth, B + n*depth
        h = r/math.sqrt(2)
        edges = [Part.makeLine(A, CA - n*r),
                 Part.Arc(CA - n*r, CA - n*r + e*r + (n - e)*h, CA + e*r).toShape(),
                 Part.makeLine(CA + e*r, CB - e*r),
                 Part.Arc(CB - e*r, CB - e*r - n*r + (e + n)*h, CB - n*r).toShape(),
                 Part.makeLine(CB - n*r, B)]
        return edges

    @cached_property
    def cover_dev_flat(self):
        """The flat cover: its outline, the front margin's edge and the back edge each
        splines through their points, joined by straight lines at the ends; on the
        back edge, along the flash head's sides, the flash flaps, from the head's
        bottom up its straight sides, coverBackSide high; along its sides, the end
        rulings, where it meets the back plate, from the flash head's corner to the
        diffuser's and the margin past it, the folds onto the back plate, as the old
        cover_fold: mountOffset down to it, coverFoldWidth on it, three snap holes,
        the outer ones coverFoldHoleInset in from their ends, marks at the folds'
        ends. The front tabs' slits and the folds' holes and marks cut out."""
        P, L = self.P, self.cover_dev_layout
        margin, backs, fronts = self.cover_dev_margin, L["backs"], L["fronts"]
        total = self._length(backs)
        a0, a1 = 0, P.coverBackSide

        def away(A, B):     # from the cover, off its back edge: from the nearest front point
            m = (A + B)*0.5
            return m - min(fronts, key=lambda p: (p - m).Length)

        # the back edge from its start, backs[0], to its end, flaps along both ends
        back = []
        for s, t, flap in ((0, a0, False), (a0, a1, True), (a1, total - a1, False),
                           (total - a1, total - a0, True), (total - a0, total, False)):
            if t - s < 1e-9:     # none below the flaps, they start at the bottom
                continue
            pts = self._along(backs, s, t)
            if flap:
                back += self._dev_flap(pts[0], pts[-1], away(pts[0], pts[-1]))
            else:
                back.append(self._piece(pts))
        # the folds along the sides: from the flash head's corner to the diffuser's and
        # coverFrontMargin past it, along the end ruling, as the old fold
        middle = sum(fronts + backs, vec(0, 0, 0))*(1/(len(fronts) + len(backs)))
        W = P.mountOffset + P.coverFoldWidth
        marks = []
        folds = []
        def fold(head, corner):
            """The fold on the side from the head's corner: its far end, and its outline
            from the head's corner to it."""
            u = (corner - head).normalize()
            end = corner + u*P.coverFrontMargin
            edges = self._dev_flap(head, end, (head + end)*0.5 - middle, W, 6)
            n = vec(-u.y, u.x, 0)
            if n.dot((head + end)*0.5 - middle) < 0:
                n = -n
            # three snap holes, as the back plate's, _cover_fold_frame: from coverFoldHoleInset
            # in from one end to as far in from the other, evenly, in the flap's middle
            mid = n*(P.mountOffset + P.coverFoldWidth/2)
            marks.extend((p + mid, P.snapHoleDia) for p in du.linspace(head + u*P.coverFoldHoleInset,
                                                                       end - u*P.coverFoldHoleInset, 2))
            marks.extend([(head + n*P.mountOffset, P.cornerMarkDia), (end + n*P.mountOffset, P.cornerMarkDia)])
            # its fold line, drawn, not cut: the one between the strip down to the plate and the
            # flap lying on it, mountOffset out, where the marks are
            folds.append(Part.makeLine(head + n*P.mountOffset, end + n*P.mountOffset))
            return end, edges
        lend, ledges = fold(backs[0], fronts[0])
        rend, redges = fold(backs[-1], fronts[-1])
        # the margin's edge starts and ends just where the folds end: a joint between them
        # would cross back over the fold's strip there
        margin = [lend] + margin[1:-1] + [rend]
        def joint(p, q):    # the step between a fold's end and the margin's, if any
            return [Part.makeLine(p, q)] if (q - p).Length > 1e-6 else []
        edges = [self._spline_through(margin), *joint(margin[-1], rend), *[e for e in reversed(redges)],
                 *back[::-1], *ledges, *joint(lend, margin[0])]
        # where the outline crosses itself, if it does: edges not next to each other touching
        names = (["front margin"] + (["right joint"] if joint(margin[-1], rend) else [])
                 + [f"right fold {k}" for k in range(len(redges))] + [f"back {k}" for k in range(len(back))]
                 + [f"left fold {k}" for k in range(len(ledges))] + (["left joint"] if joint(lend, margin[0]) else []))
        for a in range(len(edges)):
            for b in range(a + 2, len(edges)):
                if a == 0 and b == len(edges) - 1:      # the first and last meet, closing it
                    continue
                dist, pts, _ = edges[a].distToShape(edges[b])
                if dist < 1e-6:
                    p = pts[0][0]
                    print(f"warning: the flat cover's outline crosses itself: {names[a]} and {names[b]} "
                          f"at x {p.x:.1f}, y {p.y:.1f}")
        face = Part.Face(Part.Wire(edges))
        snaps = [Part.Face(Part.Wire(Part.makeCircle(dia/2, p, vec(0, 0, 1)))) for p, dia in marks]
        # the slits for the front tabs and the inner layer's tabs, the holes
        self._cover_dev_holes = self.cover_dev_slits + self.cover_dev_inner_slits + snaps   # for the halves, see cover_dev_holes
        self._cover_dev_folds = folds                            # see cover_dev_folds
        out = face.cut(self._cover_dev_holes)
        print(f"cover laid flat: outline {'valid' if face.isValid() else 'NOT valid'}, {len(edges)} edges; "
              f"{face.Area:.0f} mm², {out.Area:.0f} with the slits and holes cut, {len(out.Wires)} outline(s)")
        return out

    @property
    def cover_dev_folds(self):
        """The flat cover's fold lines onto the back plate, as edges, drawn, not cut: on each
        side the one between the strip down to the plate and the flap lying on it,
        mountOffset out from the end ruling; as cover_dev_flat made them."""
        self.cover_dev_flat
        return self._cover_dev_folds

    @property
    def cover_dev_holes(self):
        """The flat cover's holes, as faces: the front tabs' slits, the folds' snap holes and
        marks; as cover_dev_flat cut them."""
        self.cover_dev_flat
        return self._cover_dev_holes

    @cached_property
    def cover_dev_halves(self):
        """The flat cover cut in two, as the old cover_flat_halves, in 2D: (the part with
        the slits, the part with the tabs, guides, among them folds, each part's fold
        lines onto the back plate, by "slits" and "tabs"). The middle is the middle ruling,
        from the diffuser's top front to the back edge's top, straight on the flat;
        the cut a straight line parallel to it, coverSplitGap past the middle front
        tab's slit, toward +x, so the slit stays whole. The part with the slits
        reaches coverStitch.margin past the cut, under the other; its slits along
        the cut, the other part's tabs through them, as Stitch spreads them."""
        P, L, flat = self.P, self.cover_dev_layout, self.cover_dev_flat
        i = min(range(len(L["fronts3d"])), key=lambda k: abs(L["fronts3d"][k].x))
        j = min(L["rulings"][i], key=lambda k: abs(L["backs3d"][k].x))
        c0, d = L["fronts"][i], (L["backs"][j] - L["fronts"][i]).normalize()
        n = vec(-d.y, d.x, 0)
        k = max(range(len(L["fronts3d"])), key=lambda k: L["fronts3d"][k].x)
        if (L["fronts"][k] - c0).dot(n) < 0:        # n toward the cover's +x side
            n = -n

        # how far the middle front tab's slit reaches past the middle, toward n
        reach = 0.0
        for slit in self.cover_dev_slits:
            offs = [(p - c0).dot(n) for p in slit.OuterWire.discretize(Number=24)]
            if min(offs) < 0 < max(offs):
                reach = max(reach, max(offs))
        cut = reach + P.coverSplitGap
        overlap = cut + P.coverStitch.margin
        far = 10*(flat.BoundBox.DiagonalLength + 1)

        def band(lo, hi):
            pts = [c0 + d*a + n*b for a, b in ((-far, lo), (far, lo), (far, hi), (-far, hi), (-far, lo))]
            return flat.common(Part.Face(Part.makePolygon(pts)))
        slit_part, tab_part = band(-far, overlap), band(cut, far)

        # the seam: where the cut's line crosses the flat cover
        seam = Part.makeLine(c0 + d*(-far) + n*cut, c0 + d*far + n*cut).common(flat)
        ts = [(v.Point - c0).dot(d) for v in seam.Vertexes]
        if not ts:
            raise ValueError(f"cover: the cut, {cut:.1f} mm from the middle, misses the flat cover")
        p0 = c0 + d*min(ts) + n*cut
        print(f"cover: the middle slit reaches {reach:.1f} mm past the middle, cut at {cut:.1f}, "
              f"overlap to {overlap:.1f}, seam {max(ts) - min(ts):.1f} mm long in {len(seam.Edges)} piece(s)")
        stitch = st.FlatStitch(p0, d, -n, max(ts) - min(ts), st.Params(
            tabIndent=P.coverStitch.tabIndent, numTabs=P.coverStitch.numTabs,
            shift=P.coverStitch.shift, thickness=P.thickness, tabHeight=P.coverStitch.tabHeight))
        # one outline, no inner edges, as the part with the tabs; its stitch slits cut after
        slit_part = merge_flat(slit_part, 0.06)
        if len(slit_part.Faces) > 1:
            slit_part = slit_part.Faces[0].fuse(slit_part.Faces[1:]).removeSplitter()
        slit_part = slit_part.cut(stitch.slots())
        if len(slit_part.Faces) > 1:
            slit_part = slit_part.Faces[0].fuse(slit_part.Faces[1:]).removeSplitter()
        # one outline, no inner edges: closing the 0.1 mm between the tabs and their
        # stoppers too; the front slits, 0.7 mm, and the holes, 1 mm, are wider
        tab_part = merge_flat(Part.makeCompound(tab_part.Faces + stitch.tabs() + stitch.stopper_tabs()), 0.06)
        if len(tab_part.Faces) > 1:
            tab_part = tab_part.Faces[0].fuse(tab_part.Faces[1:]).removeSplitter()
        # the cover's holes cut again, after the merging, which may lose them where it fails;
        # where they're there already, cutting again changes nothing
        holes = self.cover_dev_holes
        def cut_holes(part):
            """The part, the holes cut; slivers left between holes redrawn as polygons by
            the merging and the exact ones, under 1 mm², dropped."""
            faces = [f for f in part.cut(holes).Faces if f.Area > 1]
            return faces[0] if len(faces) == 1 else Part.makeCompound(faces)
        slit_part, tab_part = cut_holes(slit_part), cut_holes(tab_part)
        for name, part in (("slits", slit_part), ("tabs", tab_part)):
            print(f"cover half with the {name}: {len(part.Faces)} face(s), {len(part.Wires)} outline(s)")
        # the fold lines, each with the part on its side of the cut, by its middle
        folds = {"slits": [], "tabs": []}
        for line in self.cover_dev_folds:
            mid = line.valueAt((line.FirstParameter + line.LastParameter)/2)
            folds["tabs" if (mid - c0).dot(n) > cut else "slits"].append(line)
        return slit_part, tab_part, dict(c0=c0, d=d, n=n, cut=cut, overlap=overlap, folds=folds)

    def cover_pairing(self, n=30):
        """n + 1 of cover_pairing_path's rulings, spread evenly along it, its first and
        last among them."""
        path = self.cover_pairing_path
        return [path[round(k*(len(path) - 1)/n)] for k in range(n + 1)]

    def cover_rulings(self, pairs):
        """The rulings of a pairing, as lines, and their twists, see ruling_twist."""
        f, b = self.front_rim, self.cover_back_rim
        return (Part.makeCompound([Part.makeLine(f.valueAt(s), b.valueAt(u)) for s, u in pairs]),
                [self.ruling_twist(f, s, b, u) for s, u in pairs])

    @cached_property
    def cover_base(self):
        """Creates the main cover ruled surface, cut by the back plate block. Its back and
        front edges are paired by equal fractions of their lengths, not by their
        parameters, which run unevenly along the front one: both edges being
        symmetric, so are the rulings and the surface."""
        face = Part.makeRuledSurface(du.by_length(self.cover_back_rim), du.by_length(self.front_rim))
        u_min, u_max, v_min, v_max = face.ParameterRange
        n = 50

        def get_boundary_curve(v, with_margin=False):
            params = du.linspace(u_min, u_max, n)
            pts = []
            for u in params:
                pt = face.valueAt(u, v)
                if with_margin:
                    # Offset point by the front margin along the V-tangent
                    pt += self.P.coverFrontMargin * face.tangentAt(u, v)[1]
                pts.append(pt)

            return Part.BSplineCurve(pts).toShape()

        # Rule lerp the clean back edge and the offset front edge
        return Part.makeRuledSurface(get_boundary_curve(v_min, False), get_boundary_curve(v_max, True))

    def diffuser_front_tab(self, ps):
        e = du.sub_edge(self.front_rim, ps)
        depths = ( k*self.P.frontTabDepth for k in (0.3,-1))
        return dt.tabFaceCurved(e, self.diffuser_cone.Surface, depths)

    @cached_property
    def bib(self):
        return self._bib.bib

    @cached_property
    def bib_back_edge(self):
        """The bib's back edge, the new bib, a separate piece: as bibBackShape, "plate",
        in the back plate's plane, going on from the cover's side lines, see
        _bib_back_edge_plate; or "xz", in the XZ plane at bibBackY, see
        _bib_back_edge_xz. One spline, from the left, -X."""
        if self.P.bibBackShape == "xz":
            return self._bib_back_edge_xz()
        return self._bib_back_edge_plate()

    @cached_property
    def bib_apex(self):
        """The new bib's cone's apex, the bib's rulings coming from it. Seen from above,
        where the diffuser's front edge's directions at its bottom corners, the bib's
        back edge's ends, meet when drawn on backward, on the middle, x = 0, behind:
        so the bib spreads as the diffuser's edge does, its end rulings along it
        seen from above. Its height so its middle ruling, its section in the YZ
        plane, falls bibAngle degrees below the Y axis toward the front."""
        back = self.bib_back_edge
        return self._bib_apex(back.valueAt((back.FirstParameter + back.LastParameter)/2), self.P.bibAngle)

    def _bib_apex(self, low, angle):
        """A bib's apex, as bib_apex: low its back edge's middle, at x = 0, its middle
        ruling falling angle degrees."""
        rim = self.front_rim
        corner = rim.valueAt(rim.FirstParameter)        # the diffuser's left bottom corner
        d = rim.derivative1At(rim.FirstParameter).normalize()
        if d.x == 0 or -corner.x/d.x >= 0:
            raise ValueError(f"bib: the diffuser's front edge leaves its corners turning inward, "
                             f"{d.x:.3f} across, its directions there meet in front: no apex behind")
        y = corner.y + d.y*(-corner.x/d.x)
        if y >= low.y:
            raise ValueError(f"bib: its apex, at y = {y:.1f}, isn't behind its back edge's middle, y = {low.y:.1f}")
        return vec(0, y, low.z + (low.y - y)*math.tan(math.radians(angle)))

    @staticmethod
    def _round_front(apex, backs, depth):
        """A bib's front, round seen from above: a function giving, for a point of its
        back edge, where its ruling from apex through it meets, seen from above, half
        an ellipse round the back edge's middle, of backs, its points in order: as far
        forward as the middle ruling depth long reaches, as wide as the rulings depth
        long reach out to. The middle keeps its length, the sides are shortened."""
        straight = [p + (p - apex).normalize()*depth for p in backs]
        mid = len(backs)//2
        yc = backs[mid].y
        ay = straight[mid].y - yc
        ax = max(abs(q.x) for q in straight)

        def front(p):
            u = (p - apex).normalize()
            px, py = p.x, p.y - yc
            A = (u.x/ax)**2 + (u.y/ay)**2
            B = 2*(px*u.x/ax**2 + py*u.y/ay**2)
            C = (px/ax)**2 + (py/ay)**2 - 1
            disc = B*B - 4*A*C
            if A < 1e-12 or disc < 0:
                return p + u*depth
            return p + u*max(0.0, (-B + math.sqrt(disc))/(2*A))
        return front

    @cached_property
    def bib_front_at(self):
        """The new bib's front, round, see _round_front: a function of a back edge point."""
        return self._round_front(self.bib_apex, self.bib_back_edge.discretize(Distance=2.0), self.P.bibDepth)

    @cached_property
    def bib_front_edge(self):
        """The new bib's front edge: each of its rulings, from bib_apex through its back
        edge, on to bib_front_at, round seen from above. One spline, from the left, its
        parameter from 0 to 1 by length along it."""
        back = self.bib_back_edge
        pts = [self.bib_front_at(p) for p in back.discretize(Distance=2.0)]
        run = [0.0]
        for p, q in zip(pts, pts[1:]):
            run.append(run[-1] + (q - p).Length)
        bs = Part.BSplineCurve()
        bs.interpolate(Points=pts, Parameters=[r/run[-1] for r in run])
        return bs.toShape()

    @cached_property
    def bib_sheet(self):
        """The new bib's surface: its rulings, from bib_apex through its back edge, from
        the back edge to its front edge; the lens cut out of it, where the back
        edge's middle passes behind the lens's front. Both edges drawn through the rulings' ends with the same
        parameters, so the ruled surface joins each ruling's own ends."""
        P, back = self.P, self.bib_back_edge
        t0, t1 = back.ParameterRange
        n = 120
        ts = [t0 + (t1 - t0)*k/n for k in range(n + 1)]
        pts = [back.valueAt(t) for t in ts]

        def curve(ps):
            bs = Part.BSplineCurve()
            bs.interpolate(Points=ps, Parameters=ts)
            return bs.toShape()
        face = Part.makeRuledSurface(curve(pts), curve([self.bib_front_at(p) for p in pts]))
        lens = Part.makeCylinder(P.lensDia/2, P.lensLength, -Y*P.lensLength, Y)
        faces = face.cut(lens).Faces
        if not faces:
            raise ValueError("bib: nothing left of it outside the lens")
        print(f"bib: {face.Area:.0f} mm² before the lens's cut, {sum(f.Area for f in faces):.0f} after, "
              f"in {len(faces)} piece(s)")
        return faces[0] if len(faces) == 1 else Part.makeCompound(faces)

    def bib_rulings(self, n=16):
        """n + 1 of the new bib's rulings, from its back edge to its front edge, spread
        evenly along the back edge, as lines."""
        back = self.bib_back_edge
        lines = []
        for k in range(n + 1):
            p = back.valueAt(back.FirstParameter + (back.LastParameter - back.FirstParameter)*k/n)
            lines.append(Part.makeLine(p, self.bib_front_at(p)))
        return Part.makeCompound(lines)

    def _bib_back_edge_plate(self):
        """The bib's back edge in the back plate's plane: from the diffuser's bottom
        corners, going on the way the cover's side lines, its end rulings, come into
        them from the flash head's bottom corners, so the line runs on unbroken; down
        round under the lens to its lowest point, bibBackDrop below the corners, at
        x = 0, level there. Each half a conic, its fullness bibBackRho, as the side
        curve. Above the corners it goes on up the cover's side lines, along the back
        plate, bibSideRise: there the bib hugs the cover, room to join them, and its
        rulings through that straight stretch make its sides, flat, closing it in.
        All of it mountOffset outward of the cover's side lines, square to them, in
        the back plate's plane: a snap's height, the bib wider than the cover. Its
        parameter from 0 to 1 by length along it."""
        P = self.P
        corner = du.flip_x(self.diffuser_bottom_point)     # the left one
        d = (corner - du.flip_x(self.flash_side_point)).normalize()
        out = self.back_plate_normal.cross(d).normalize()     # in the plate, square to the side line
        if out.x > 0:                                   # outward, the left one to -x
            out = -out
        corner = corner + out*P.mountOffset
        z = corner.z - P.bibBackDrop
        low = vec(0, self._back_plate_y(z), z)
        # where the line on from the corner comes level with the lowest point
        s = (low.z - corner.z)/d.z
        mid = corner + d*s
        if s <= 0 or mid.x >= 0:
            raise ValueError(f"bib: its back edge's directions at the corner and at the bottom "
                             f"don't meet under the lens; change bibBackDrop")
        w = P.bibBackRho/(1 - P.bibBackRho)
        # up the cover's side line above the corner, then the two conics
        n = round(P.bibSideRise)       # about a mm apart, from the top down to the corner
        rise = [corner - d*(P.bibSideRise*k/n) for k in range(n, 0, -1)] if n else []
        pts = list(rise)
        for poles in ([corner, mid, low], [low, du.flip_x(mid), du.flip_x(corner)]):
            c = Part.BezierCurve()
            c.setPoles(poles)
            c.setWeight(2, w)
            pts += c.toShape().discretize(Distance=1.0)[0 if len(pts) == len(rise) else 1:]
        pts += [du.flip_x(p) for p in reversed(rise)]
        run = [0.0]
        for p, q in zip(pts, pts[1:]):
            run.append(run[-1] + (q - p).Length)
        bs = Part.BSplineCurve()
        bs.interpolate(Points=pts, Parameters=[r/run[-1] for r in run])
        return bs.toShape()

    def _bib_back_edge_xz(self):
        """The bib's back edge in the XZ plane at bibBackY: from where the diffuser's
        front edge crosses it on the left to where it does on the right, there just
        in front of the diffuser's bottom corners, where the bib's joined to it;
        between them half an ellipse sagging under the lens, its lowest point
        bibBackDrop below its ends, at their middle."""
        P, y0 = self.P, self.P.bibBackY
        pts = self.front_rim.discretize(Distance=0.5)

        def crossing(seq):      # the first point of seq at y0, from its start
            for p, q in zip(seq, seq[1:]):
                if p.y != q.y and (p.y - y0)*(q.y - y0) <= 0:
                    return p + (q - p)*((y0 - p.y)/(q.y - p.y))
            return None
        left, right = crossing(pts), crossing(pts[::-1])
        if left is None or right is None or left.x >= 0 or right.x <= 0:
            raise ValueError(f"bib: the diffuser's front edge doesn't cross y = {y0} on both sides; "
                             f"its bottom corners are at y = {pts[0].y:.1f}")
        c = (left + right)*0.5
        a, b = (right.x - left.x)/2, P.bibBackDrop
        return self._spline_through([vec(c.x + a*math.cos(t), y0, c.z + b*math.sin(t))
                                     for t in du.linspace(math.pi, 2*math.pi, 60)])

    # ── bib2: a cone from an arc round the lens on the back plate, tabbed into it ───

    @cached_property
    def bib2_back_points(self):
        """bib2's back edge, in the back plate's plane, points about 2 mm apart, from the
        left: half an ellipse round under the lens, its ends bib2PlateMargin out from
        the back plate's inner side, its lens opening, at the lens's radius,
        at bib2ArcTop above its axis, heading straight down, its bottom bib2ArcDepth
        below them; shallower than the lens is round, so seen from the front its
        bottom cuts into the lens, the bib cut by it later."""
        P = self.P
        y0 = self._back_plate_y(0)
        k = self._back_plate_y(1) - y0
        a, b, top = P.lensDia/2 + P.bib2PlateMargin, P.bib2ArcDepth, P.bib2ArcTop
        n = max(8, round(math.pi*(a + b)/2/2))
        pts = []
        for t in du.linspace(math.pi, 2*math.pi, n):
            z = top + b*math.sin(t)
            pts.append(vec(a*math.cos(t), y0 + k*z, z))
        return pts

    @cached_property
    def bib2_apex(self):
        """bib2's cone's apex, on the middle, x = 0, behind: seen from above, its side
        rulings, through the back edge's ends, open bib2Spread outward from Y; its
        middle ruling, through the back edge's bottom, falls bib2Angle."""
        P, pts = self.P, self.bib2_back_points
        end, low = pts[0], pts[len(pts)//2]
        if P.bib2Spread <= 0:
            raise ValueError("bib2: bib2Spread must be above 0, its sides opening forward")
        y = end.y - abs(end.x)/math.tan(math.radians(P.bib2Spread))
        return vec(0, y, low.z + (low.y - y)*math.tan(math.radians(P.bib2Angle)))

    @cached_property
    def bib2_front_points(self):
        """bib2's front edge: each ruling, from the apex through the back edge, on to
        its front, round seen from above, see _round_front, bib2Depth long in the
        middle; point for point as bib2_back_points."""
        backs = self.bib2_back_points
        front = self._round_front(self.bib2_apex, backs, self.P.bib2Depth)
        return [front(p) for p in backs]

    @cached_property
    def bib2_surface(self):
        """bib2 in place: ruled between its back and front edges, ruling for ruling."""
        back, front = self.bib2_back_points, self.bib2_front_points
        ts = du.linspace(0, 1, len(back) - 1)
        def curve(ps):
            bs = Part.BSplineCurve()
            bs.interpolate(Points=ps, Parameters=ts)
            return bs.toShape()
        return Part.makeRuledSurface(curve(back), curve(front))

    @cached_property
    def bib2(self):
        """bib2 in place, the lens cut out of it, bib2LensClearance wider round, and on
        100 mm forward past its front: what's in front of the lens, round it, too."""
        P = self.P
        lens = Part.makeCylinder(P.lensDia/2 + P.bib2LensClearance, P.lensLength + 100, -Y*P.lensLength, Y)
        faces = self.bib2_surface.cut(lens).Faces
        print(f"bib2: {self.bib2_surface.Area:.0f} mm² before the lens's cut, "
              f"{sum(f.Area for f in faces):.0f} after, in {len(faces)} piece(s)")
        return faces[0] if len(faces) == 1 else Part.makeCompound(faces)

    def _bib2_tab_pieces(self):
        """Where bib2's tabs are on its back edge: for each of bib2TabAt, a fraction of its
        length, the indices of its back points within bib2TabLength round it."""
        pts = self.bib2_back_points
        run = [0.0]
        for p, q in zip(pts, pts[1:]):
            run.append(run[-1] + (q - p).Length)
        out = []
        for at in self.P.bib2TabAt:
            c = at*run[-1]
            idx = [i for i, r in enumerate(run) if abs(r - c) <= self.P.bib2TabLength/2]
            out.append((idx[0], idx[-1]))
        return out

    @cached_property
    def bib2_slits(self):
        """The back plate's slits for bib2's tabs: along the back edge at each tab, as
        long, as wide as the sheet's thickness and a little, in the back plate's
        plane; as faces."""
        P, pts = self.P, self.bib2_back_points
        n = self.back_plate_normal
        w = P.thickness + 0.3
        faces = []
        for i0, i1 in self._bib2_tab_pieces():
            seg = pts[i0:i1 + 1]
            e = (seg[-1] - seg[0]).normalize()
            side = n.cross(e).normalize()*(w/2)        # in the plane, square to the edge
            faces.append(Part.Face(Part.makePolygon([seg[0] - side, seg[-1] - side,
                                                     seg[-1] + side, seg[0] + side, seg[0] - side])))
        return faces

    @cached_property
    def bib2_flat(self):
        """bib2 laid flat, the lens not cut out yet: its rulings, triangle after
        triangle, every edge keeping its length; its outline, the front edge, the back
        edge and the end rulings, splines and lines; on the back edge the tabs,
        bib2TabDepth out, away from the body, to go through the back plate's slits."""
        P = self.P
        back, front = self.bib2_back_points, self.bib2_front_points
        path = [(0, 0)]
        for i in range(1, len(back)):
            path += [(i, i - 1), (i, i)]
        F2, B2 = self._lay_path(front, back, path)
        body = sum(F2 + B2, vec(0, 0, 0))*(1/(len(F2) + len(B2)))      # inside it, roughly

        # the back edge from its right end to its left, the tabs out from it
        edges, start = [], len(B2) - 1
        for i0, i1 in sorted(self._bib2_tab_pieces(), reverse=True):
            if start > i1:
                edges.append(self._piece(B2[start:i1 - 1:-1] if i1 > 0 else B2[start::-1]))
            A, B = B2[i1], B2[i0]
            e = (B - A).normalize()
            out = vec(-e.y, e.x, 0)
            if out.dot(body - A) > 0:
                out = -out
            edges += [Part.makeLine(A, A + out*P.bib2TabDepth), Part.makeLine(A + out*P.bib2TabDepth, B + out*P.bib2TabDepth),
                      Part.makeLine(B + out*P.bib2TabDepth, B)]
            start = i0
        if start > 0:
            edges.append(self._piece(B2[start::-1]))
        return Part.Face(Part.Wire([self._spline_through(F2), Part.makeLine(F2[-1], B2[-1]), *edges,
                                    Part.makeLine(B2[0], F2[0])]))

    def _lay_path(self, pf, pb, path):
        """See RuledStrip.lay_path."""
        return RuledStrip.lay_path(pf, pb, path)

    # ── bib3: a sheet bent by two closed darts, two cone points and a flat band ──────

    @cached_property
    def bib3_frame(self):
        """bib3's apexes and its band's frame: A, the back dart's apex, on the middle,
        bib3Below under the lens and bib3ApexFront in front of the back plate; e1 = X,
        e2 along the band forward, falling bib3Angle, e3 its normal, up; C, the front
        dart's apex, bib3Length on along e2."""
        P = self.P
        t = math.radians(P.bib3Angle)
        e1, e2 = X, vec(0, math.cos(t), -math.sin(t))
        e3 = e1.cross(e2)
        z = -(P.lensDia/2 + P.bib3Below)
        A = vec(0, self._back_plate_y(z) + P.bib3ApexFront, z)
        return A, A + e2*P.bib3Length, e1, e2, e3

    def _bib3_dirs(self, front):
        """A cone's ruling directions, the back one's round A or, front, the front one's
        round C, from its left edge round to its right, as (angle, direction) pairs:
        in the band's plane sweeping bib3BackSweep (bib3FrontSweep) to each side of
        straight back (ahead), lifted out of it toward the middle, bib3BackLift
        (bib3FrontLift) there, smoothly, none at the ends, where the cone meets the
        band without a crease."""
        P = self.P
        _, _, e1, e2, e3 = self.bib3_frame
        sweep, lift = ((P.bib3FrontSweep, P.bib3FrontLift) if front else (P.bib3BackSweep, P.bib3BackLift))
        S, E = math.radians(sweep), math.radians(lift)
        out = []
        for phi in du.linspace(-S, S, 120):
            p = e1*math.sin(phi) + e2*(math.cos(phi) if front else -math.cos(phi))
            eps = E*(1 + math.cos(math.pi*phi/S))/2
            out.append((phi, p*math.cos(eps) + e3*math.sin(eps)))
        return out

    def _bib3_end(self, apex, d, front):
        """Where a ruling from apex along d ends: at the sides, vertical planes bib3HalfWidth
        out beside A, opening bib3Spread forward; and behind, the back plate, or in
        front, the plane square to the band bib3FrontReach past C; the nearest."""
        P = self.P
        A, C, _, e2, _ = self.bib3_frame
        s = math.radians(P.bib3Spread)
        planes = [(vec(P.bib3HalfWidth, A.y, 0), vec(math.cos(s), -math.sin(s), 0)),
                  (vec(-P.bib3HalfWidth, A.y, 0), vec(-math.cos(s), -math.sin(s), 0))]
        planes.append((C + e2*P.bib3FrontReach, e2) if front
                      else (self.back_plate_point, self.back_plate_normal))
        ts = [(q - apex).dot(n)/d.dot(n) for q, n in planes if d.dot(n) > 1e-9]
        return apex + d*min(t for t in ts if t > 0)

    @cached_property
    def bib3_cones(self):
        """bib3's two cones: for the back (A) and the front (C), the rulings' ends, left
        to right, and the dart's angle, the cone's sweep in the band less its length
        on the surface, in degrees."""
        A, C, *_ = self.bib3_frame
        out = {}
        for name, apex, front in (("back", A, False), ("front", C, True)):
            dirs = self._bib3_dirs(front)
            ends = [self._bib3_end(apex, d, front) for _, d in dirs]
            surface = sum(math.acos(max(-1.0, min(1.0, a.dot(b)))) for (_, a), (_, b) in zip(dirs, dirs[1:]))
            dart = math.degrees(dirs[-1][0] - dirs[0][0] - surface)
            out[name] = (apex, dirs, ends, dart)
            if dart <= 0:
                print(f"warning: bib3's {name} cone needs {-dart:.1f}° more sheet, a gusset, not a dart")
        return out

    @cached_property
    def bib3(self):
        """bib3 in place: the band, a flat face, and the cones, fans of thin triangles; the
        lens cut out, bib3LensClearance wider round and on 100 mm past its front."""
        P = self.P
        A, C, *_ = self.bib3_frame
        _, _, back, _ = self.bib3_cones["back"]
        _, _, front, _ = self.bib3_cones["front"]
        if (front[-1] - back[-1]).dot(self.bib3_frame[3]) <= 0:
            print("warning: bib3's cones overlap at its sides: their edge rulings cross; "
                  "lengthen bib3Length or narrow the sweeps")
        faces = [Part.Face(Part.makePolygon([A, back[-1], front[-1], C, front[0], back[0], A]))]
        for apex, ends in ((A, back), (C, front)):
            faces += [Part.Face(Part.makePolygon([apex, p, q, apex])) for p, q in zip(ends, ends[1:])
                      if (p - apex).cross(q - apex).Length > 1e-6]
        lens = Part.makeCylinder(P.lensDia/2 + P.bib3LensClearance, P.lensLength + 100, -Y*P.lensLength, Y)
        return Part.Shell(faces).cut(lens)

    @cached_property
    def bib3_flat(self):
        """bib3 laid flat: the band as it is, in its plane, A at the origin, e2 along y;
        each cone's two halves turned out from the band's edges, ruling by ruling by
        their angles on the surface, meeting short of each other in the middle: the
        darts, V cuts from the back and front edges' middles to the apexes."""
        A, C, e1, e2, _ = self.bib3_frame

        def flat(q):
            return vec((q - A).dot(e1), (q - A).dot(e2), 0)

        def half(apex, apex2, dirs, ends, start, sign):
            """The flat ends of a cone's half, from its edge ruling, at the angle start in
            the flat, turning by sign, ruling by ruling by their angles on the surface."""
            pts, psi = [], start
            for k, ((_, d), e) in enumerate(zip(dirs, ends)):
                if k:
                    psi += sign*math.acos(max(-1.0, min(1.0, d.dot(dirs[k - 1][1]))))
                pts.append(apex2 + vec(math.cos(psi), math.sin(psi), 0)*(e - apex).Length)
            return pts

        out = []
        for name, apex, sgn in (("back", A, 1), ("front", C, -1)):
            _, dirs, ends, _ = self.bib3_cones[name]
            m = len(dirs)//2
            a2 = flat(apex)
            def ang(q):
                v = flat(q) - a2
                return math.atan2(v.y, v.x)
            left = half(apex, a2, dirs[:m + 1], ends[:m + 1], ang(ends[0]), sgn)
            right = half(apex, a2, dirs[m:][::-1], ends[m:][::-1], ang(ends[-1]), -sgn)[::-1]
            out.append((a2, left, right))
        (A2, bl, br), (C2, fl, fr) = out
        # round: the left side, the back from left to its dart, the dart, on to the
        # right, the right side, the front from right to its dart, the dart, to the left
        outline = bl + [A2] + br + fr[::-1] + [C2] + fl[::-1] + bl[:1]
        return Part.Face(Part.makePolygon(outline))

    # ── bib4: ruled between the bib's back edge and a front edge going on from the cover ─

    def _bib4_geom(self, at):
        """bib4's front edge's frame for the cover ruling meeting the diffuser's front edge
        at, a fraction of its length from its left end: (its back end, its front end,
        its unit direction, the tip). The front edge lies in the plane of the ruling and
        its mirror, which holds X; its tip where that plane meets the line from the
        bib's back edge's bottom, its middle, falling bib4Angle below the Y axis toward
        the front. None where the line runs along the plane, or meets it behind."""
        rim, back = self.front_rim, self.cover_back_rim
        s0 = rim.getParameterByLength(rim.Length*at)
        s, u = min(self.cover_pairing_path, key=lambda su: abs(su[0] - s0))
        B, S = back.valueAt(u), rim.valueAt(s)
        d = (S - B).normalize()
        normal = d.cross(X)
        if normal.Length < 1e-9:
            return None
        normal.normalize()
        bb = self.bib_back_edge
        low = bb.valueAt((bb.FirstParameter + bb.LastParameter)/2)
        a = math.radians(self.P.bib4Angle)
        line = vec(0, math.cos(a), -math.sin(a))
        if abs(line.dot(normal)) < 1e-9:
            return None
        t = (S - low).dot(normal)/line.dot(normal)
        if t <= 0:
            return None
        return B, S, d, low + line*t

    @cached_property
    def bib4_ruling(self):
        """The cover ruling bib4's front edge goes on from, of cover_pairing_path, as
        _bib4_geom, with the fraction it meets the diffuser's front edge at, chosen
        by bib4RulingFromPlate, the one whose front end is that far in front of the
        back plate, square to it, along the left half; the end ruling lies on the
        plate, 0, the others leave it; or, that None, at bib4RulingAt."""
        P, rim = self.P, self.front_rim
        if P.bib4RulingFromPlate is not None:
            n, c = self.back_plate_normal, self.back_plate_point     # n points behind it
            def from_plate(at):
                return (c - rim.valueAt(rim.getParameterByLength(rim.Length*at))).dot(n)
            at = min(du.linspace(0.005, 0.495, 98), key=lambda at: abs(from_plate(at) - P.bib4RulingFromPlate))
        else:
            at = P.bib4RulingAt
        g = self._bib4_geom(at)
        if g is None:
            raise ValueError(f"bib4: the line from the back edge's bottom, falling {P.bib4Angle}°, doesn't meet "
                             f"the front edge's plane in front; change bib4Angle or the ruling")
        return (*g, at)

    @cached_property
    def bib4_front_points(self):
        """bib4's front edge, points about 3 mm apart, from the left: in the plane of the
        cover ruling bib4_ruling and its mirror, from the ruling's front end going on
        its way, round down to the tip on the middle, x = 0, level there, and up into
        the mirrored ruling's front end; each half a conic, an elliptic arc for
        bib4Rho under 0.5."""
        P = self.P
        B, S, d, T, _ = self.bib4_ruling
        s = (T.y - S.y)/d.y                     # the ruling on to the tip's depth
        if s <= 0:
            raise ValueError(f"bib4: its tip, y {T.y:.1f}, isn't on past the ruling's front end, "
                             f"y {S.y:.1f}; make bib4Angle shallower or take a ruling nearer the plate")
        c = Part.BezierCurve()
        c.setPoles([S, S + d*s, T])
        c.setWeight(2, P.bib4Rho/(1 - P.bib4Rho))
        half = c.toShape().discretize(Distance=3.0)
        return half + [du.flip_x(p) for p in reversed(half[:-1])]

    @cached_property
    def bib4_back_points(self):
        """bib4's back edge: the bib's, bib_back_edge, points about 2 mm apart."""
        return self.bib_back_edge.discretize(Distance=2.0)

    @cached_property
    def bib4_strip(self):
        """bib4 as a ruled strip between its front and back edges, see RuledStrip: its
        rulings by least twist, its patches, its surface in place and laid flat."""
        return RuledStrip(self.bib4_front_points, self.bib4_back_points)

    @property
    def bib4_path(self):
        """bib4's rulings, each step along one edge only, and how far, in mm, its quads
        are off flat, at most; see RuledStrip."""
        return self.bib4_strip.path, self.bib4_strip.off_flat

    @property
    def bib4_segments(self):
        """bib4's patches along its rulings; see RuledStrip.segments."""
        return self.bib4_strip.segments

    @cached_property
    def bib4(self):
        """bib4 in place, a real ruled surface along its rulings, in a few faces, see
        RuledStrip.faces: its fans true cones, the stretches between ruled faces; the
        lens cut out, bib4LensClearance wider round and on 100 mm past its front; the
        triangles only for laying it flat."""
        P = self.P
        faces = self.bib4_strip.faces()
        print(f"bib4: a ruled surface in {len(faces)} face(s)")
        lens = Part.makeCylinder(P.lensDia/2 + P.bib4LensClearance, P.lensLength + 100, -Y*P.lensLength, Y)
        return Part.makeCompound(faces).cut(lens)

    @cached_property
    def bib4_flat(self):
        """bib4, uncut, laid flat, triangle after triangle, every edge keeping its length;
        its outline the front edge and the back edge, splines, and the end rulings;
        split along the rulings its patches, bib4_segments, meet at, straight there as
        on the surface, so each patch is a face of its own, sharing those edges."""
        path, _ = self.bib4_path
        F2, B2, _, _ = self.bib4_flat_frame
        sp = self._spline_through
        face = Part.Face(Part.Wire([sp(F2), Part.makeLine(F2[-1], B2[-1]), sp(B2[::-1]),
                                    Part.makeLine(B2[0], F2[0])]))
        # the rulings between patches, a hair longer each way, so they surely cross the outline
        cuts = []
        for _, k0, _ in self.bib4_segments[1:]:
            i, j = path[k0]
            a, b = F2[i], B2[j]
            e = (b - a).normalize()
            cuts.append(Part.makeLine(a - e*0.1, b + e*0.1))
        if not cuts:
            return face
        pieces, _ = face.generalFuse(cuts)
        faces = pieces.Faces
        print(f"bib4 laid flat: {len(self.bib4_segments)} patch(es), {len(faces)} face(s)")
        return Part.makeCompound(faces)

    @property
    def bib4_flat_frame(self):
        """bib4 laid flat, and how to map between it and the bib in place: (the flat front
        and back points, the triangles in place, the same laid flat, corner for
        corner); see RuledStrip."""
        F2, B2 = self.bib4_strip.flat
        tris3d, tris2d = self.bib4_strip.triangles
        return F2, B2, tris3d, tris2d

    @cached_property
    def bib4_flat_cutter(self):
        """The 2D limiter, on bib4 laid flat: what of it stays, a face, the body and the
        handle. The body round the bib's middle, from its back edge's middle to its
        front edge's, the tip: bib4BodyHalfWidth each side, from behind the back edge
        to the round front, half an ellipse, its tip where the bottom line, the middle
        ruling, falling bib4Angle, reaches bib4Reach of the diffuser's depth along Y in
        front of the lens's front, as long laid flat as in place, its sides
        bib4FlatRoundDepth back, its sides bulging out bib4BodyBulge. The handle a strip
        bibHandleWidth wide on the bib's side of its back edge, keeping it and its
        sides, to attach the bib by, tapering smoothly to nothing toward its ends, no
        corners left there; where the handles meet the body rounded bib4Melt."""
        P = self.P
        F2, B2, _, _ = self.bib4_flat_frame
        back, tip = B2[len(B2)//2], F2[len(F2)//2]
        u = (tip - back).normalize()
        n = vec(-u.y, u.x, 0)
        L = (tip - back).Length
        bb = self.bib_back_edge
        low = bb.valueAt((bb.FirstParameter + bb.LastParameter)/2)        # the back edge's middle, in place
        reach = (P.bib4Reach*self.diffuser.BoundBox.YMax - low.y)/math.cos(math.radians(P.bib4Angle))
        if not 0 < reach < L:
            print(f"warning: bib4: cut at {reach:.1f} mm along its middle, which is {L:.1f} mm long")
        c = back + u*(reach - P.bib4FlatRoundDepth)                   # the ellipse's middle
        W, D = P.bib4BodyHalfWidth, P.bib4FlatRoundDepth
        # the body: its sides from bibHandleWidth behind the back edge's middle to the round
        # front, bulging out bib4BodyBulge between, a sine; the front half an ellipse;
        # one smooth curve, closed straight across behind
        s0 = -P.bibHandleWidth
        s1 = (c - back).dot(u)
        def side(sign):
            return [back + u*s + n*(sign*(W + P.bib4BodyBulge*math.sin(math.pi*(s - s0)/(s1 - s0))))
                    for s in du.linspace(s0, s1, 24)]
        arc = [c + n*(W*math.cos(t)) + u*(D*math.sin(t)) for t in du.linspace(0, math.pi, 48)]
        outline = side(1) + arc[1:-1] + side(-1)[::-1]
        body = Part.Face(Part.Wire([self._spline_through(outline), Part.makeLine(outline[-1], outline[0])]))
        # the handle: a strip on the bib's side of its back edge, bibHandleWidth wide,
        # tapering smoothly to nothing over bib4HandleTaper toward each end, leaving the
        # edge without a corner, short of its ends, so the corners where the back edge
        # met the end rulings are cut away
        total, H, R = self._length(B2), P.bibHandleWidth, P.bib4HandleTaper
        edge = self._along(B2, 2.0, total - 2.0)
        run = [0.0]
        for p, q in zip(edge, edge[1:]):
            run.append(run[-1] + (q - p).Length)
        inner = []
        for k, p in enumerate(edge):
            a, b = edge[max(k - 1, 0)], edge[min(k + 1, len(edge) - 1)]
            e = (b - a).normalize()
            m = vec(-e.y, e.x, 0)
            if m.dot(tip - p) < 0:              # into the bib, toward its tip
                m = -m
            t = min(1.0, min(run[k], run[-1] - run[k])/R)
            inner.append(p + m*(H*t*t*(3 - 2*t)))      # smoothstep: no corner where it starts
        handle = Part.Face(Part.Wire([self._spline_through(edge), self._spline_through(inner[::-1])]))
        both = body.fuse(handle).removeSplitter()
        # melted together: grown by bib4Melt and shrunk back, every inward corner, where a
        # handle meets the body, rounded that much, the rest as it was
        try:
            melted = both.makeOffset2D(P.bib4Melt, 0).makeOffset2D(-P.bib4Melt, 0)
            if melted.Area > 0.5*both.Area:
                return melted
            print("warning: bib4: melting its handles into its body lost most of it; not melted")
        except Exception as e:
            print(f"warning: bib4: melting its handles into its body failed, {type(e).__name__}: {e}")
        return both

    @cached_property
    def bib4_flat_cut(self):
        """bib4 laid flat, its patches split, as bib4_flat, cut to bib4_flat_cutter: shorter,
        its front round."""
        out = self.bib4_flat.common(self.bib4_flat_cutter)
        print(f"bib4 laid flat, cut: {self.bib4_flat.Area:.0f} mm² before, {out.Area:.0f} after, "
              f"{len(out.Faces)} face(s)")
        return out

    @cached_property
    def bib4_cut_3d(self):
        """bib4 cut as laid flat, bib4_flat_cut, mapped back in place: each of its faces,
        its patches, meshed in the flat into triangles at most 4 mm a side, their
        corners carried into place, see RuledStrip.to_3d; a shell of small flat
        faces, the edges between the patches kept. No booleans: the uncut bib's
        triangles are long slivers nearly all crossing the cut, cutting each was slow."""
        strip = self.bib4_strip
        tris = []
        for face in self.bib4_flat_cut.Faces:
            pts, facets = MeshPart.meshFromShape(Shape=face, MaxLength=4).Topology
            placed = [strip.to_3d(vec(p.x, p.y, 0)) for p in pts]
            tris += [(placed[a], placed[b], placed[c]) for a, b, c in facets]
        mesh = Mesh.Mesh([[p.x, p.y, p.z] for t in tris for p in t])
        shape = Part.Shape()
        shape.makeShapeFromMesh(mesh.Topology, 0.01)
        print(f"bib4 cut, in place: {len(tris)} triangle(s), {mesh.Area:.0f} mm²")
        return shape

    def bib_xy_pt(self, x, y):
        vz_probe      = 200 
        raw_pts, _ = self.bib_surface.intersect(Part.makeLine( vec(x,y, - vz_probe), vec(x,y,vz_probe)).Curve)
        int_pts    = sorted([vec(p.X, p.Y, p.Z) for p in raw_pts], key=lambda p: p.z)
        return int_pts[0]


    @cached_property
    def _bib(self):
        # ── 1. Bib face on the bib-cone surface ───────────────────────────────
        edge            = self.bib_edge
        u_left, u_right = edge.ParameterRange
        pt_left         = edge.valueAt(edge.FirstParameter) 

        # the reach measured from the back edge's middle, so the bib keeps its depth
        # wherever the back plate puts that edge
        y_far = edge.valueAt((u_left + u_right)/2).y + self.P.bibReach
        x_spread = self.P.bibSpread

        uv_left_far, uv_center_far, uv_center, uv_left = map(
            self.bib_surface.parameter,
            (
                self.bib_xy_pt(pt_left.x - x_spread, y_far),
                self.bib_xy_pt(0, y_far),
                edge.valueAt((u_left + u_right) / 2), 
                pt_left
            )
        )

        def get_uv(uvn):
            un, vn = uvn
            return du.lerp_tuple(
                du.lerp_tuple(uv_center, uv_left, un),
                du.lerp_tuple(uv_center_far, uv_left_far, un),
                vn
            )

        # left edge
        uvs      = [get_uv(pt) for pt in ((1, 0), (0.8, 0.35), (1, 0.7), (1, 1), (0.7, 1))]
        mirrored = [self.bib_surface.parameter(du.flip_x(self.bib_surface.value(*uv))) for uv in uvs]
        uvs      = [*uvs, *reversed(mirrored)]

        front_edge = du.bez2d(uvs[::-1]).toShape(self.bib_surface)

        wire       = Part.Wire([edge, front_edge ]).reversed()

        face = self._checked_face(self.bib_surface, wire)

        # ── 2. Mount plate with shoulder flaps ────────────────────────────────
        mount_axis = self.back_plate_plane.Axis

        flap_width       = self.P.bibFlapWidth
        flap_height      = self.P.bibFlapHeight
        snap_hole_offset = self.P.bibFlapHoleInset

        # Mount edge: intersection of bib_face with a plane shifted inward by mountOffset
        mount_plane = Part.Plane(
            self.back_plate_plane.Position - self.P.mountOffset * mount_axis,
            mount_axis
        )
        mount_edge = mount_plane.toShape().section(face).Edges[0]


        # Parameters on `edge` spanning the inner (non-flap) section
        fw = flap_width + 5
        fw2 = flap_width + 12


        # Parameters on `mount_edge` bounding the two shoulder flaps
        edge_at_dist = du.param_at_dist(edge)
        mount_edge_at_dist = du.param_at_dist(mount_edge)

        # new wire
        def on_bib(*pts):
            return du.bez2d(map(self.bib_surface.parameter, pts)).toShape(self.bib_surface)

        u_ml  = mount_edge.FirstParameter
        u_ml1 = mount_edge_at_dist(flap_width)
        u_mr1 = mount_edge_at_dist(flap_width, True)
        u_mr  = mount_edge.LastParameter
        u_el  = edge_at_dist(fw2)
        u_er  = edge_at_dist(fw2, True)

        me, e, fe = mount_edge, edge, front_edge

        wire = Part.Wire([
            Part.Edge(me.Curve, u_ml,  u_ml1),
            on_bib(me.valueAt(u_ml1), e.valueAt(edge_at_dist(fw)),       e.valueAt(u_el)),
            Part.Edge(e.Curve,  u_el,  u_er),
            on_bib(e.valueAt(u_er),   e.valueAt(edge_at_dist(fw, True)), me.valueAt(u_mr1)),
            Part.Edge(me.Curve, u_mr1, u_mr),
            Part.Edge(fe.Curve, fe.Curve.parameter(me.valueAt(u_mr)),
            fe.Curve.parameter(me.valueAt(u_ml))),
        ])

        # new face
        face = self._checked_face(self.bib_surface, wire.reversed())

        # Two shoulder flaps: left and right, folded inward
        snap_holes = []
        shoulder_spans = [ (0, flap_width, False), (flap_width, 0, True), ]
        flaps = []
        for dist_a, dist_b, from_end in shoulder_spans:
            u_a = mount_edge_at_dist(dist_a, from_end)
            u_b = mount_edge_at_dist(dist_b, from_end)
            
            pt_a, pt_b = map(mount_edge.valueAt, (u_a, u_b))

            v_flap_dir = mount_axis.cross(pt_b - pt_a).normalize()  # inward

            pt_a2, pt_b2 = (pt + flap_height * v_flap_dir for pt in (pt_a, pt_b))

            flap_wire = Part.makePolygon([pt_b, pt_b2, pt_a2, pt_a])
            flap_wire = du.round_corners(flap_wire, [pt_a2, pt_b2], 8)
            flap_wire = Part.Wire([Part.Edge(mount_edge.Curve, u_a, u_b), *flap_wire.Edges])
            flap      = Part.Face(flap_wire)

            pt_hole = du.lerp(pt_a, pt_b, 0.5) + snap_hole_offset * v_flap_dir
            r       = self.P.snapHoleDia / 2
            hole    = Part.Face(Part.Wire(Part.makeCircle(r, pt_hole, mount_axis)))
            hole    = hole.extrude(10 * mount_axis).translate(-5 * mount_axis)

            flaps.append(flap.cut([hole, *(Part.makeSphere(0.5, pt) for pt in (pt_a, pt_b))]))
            snap_holes.append(hole)

        return BibData(bib=Part.Compound([face, *flaps]), snap_holes=snap_holes, face=face)

    @staticmethod
    def one_outline(shape, close=0.06):
        """A flat part as one outline, no inner edges: its pieces merged, cracks up to
        2·close closed, see merge_flat; what faces are left fused, the edges between
        them gone. Holes and slits wider than 2·close stay."""
        shape = merge_flat(shape, close)
        if len(shape.Faces) > 1:
            shape = shape.Faces[0].fuse(shape.Faces[1:]).removeSplitter()
        return shape

    def unwrap(self, shp, cost=landscape_diagonal, name="part"):
        """Part laid flat in the XY plane at z=0, turned to the angle with the lowest
        cost of its bounding box, see rotate_until. A part in one plane is just turned
        into it, keeping its exact edges; one on one cone, cylinder or ruled surface,
        the diffuser, is developed, holes and all; one on several, the cover halves
        or the bib with their folds and flaps, has each surface developed and joined
        along the folds; anything else is flattened through a mesh. name is
        what warnings call the part. Returns None where flattening gave nothing."""
        faces = shp.Faces
        n = faces[0].normalAt(0, 0)
        if all(isinstance(f.Surface, Part.Plane) and f.normalAt(0, 0).cross(n).Length < 1e-6
               and abs((f.Vertexes[0].Point - faces[0].Vertexes[0].Point).dot(n)) < 1e-6 for f in faces):
            flat = shp.copy()
            flat.Placement = FreeCAD.Placement(O, FreeCAD.Rotation(n, Z)).multiply(flat.Placement)
        else:
            try:
                try:
                    flat, edges = unroll_shape(shp)
                except NotImplementedError as e:
                    if "different surfaces" not in str(e):
                        raise
                    # folds and flaps: each surface laid flat and joined along the folds
                    flat, edges, misfits = unroll_composite(shp)
                    for i, err in misfits:
                        if err > 0.05:
                            print(f"warning: {name}: fold {i} fits only within {err:.2f} mm")
                da, dl = check(shp, flat, edges)
                if da > 0.05:
                    raise ValueError(f"developed {da:.0%} off in area "
                                     f"({shp.Area:.1f} → {flat.Area:.1f} mm²)")
                if da > 1e-3 or dl > 0.05:
                    print(f"warning: {name} developed off by {da:.2%} in area "
                          f"({shp.Area:.1f} → {flat.Area:.1f} mm², {len(shp.Faces)} → {len(flat.Faces)} faces), "
                          f"{dl:.3f} mm in an edge's length")
            except NotImplementedError as e:
                print(f"{name}: {e}, flattened through a mesh")
                flat = du.unwrapShape(self.doc, shp)
            except Exception as e:
                print(f"warning: {name} not developed: {type(e).__name__}: {e}; flattened through a mesh")
                flat = du.unwrapShape(self.doc, shp)
        if flat.isNull() or not flat.BoundBox.isValid():
            print(f"warning: {name}: flattening gave nothing")
            return None
        return self.lay_out(flat, cost)

    @cached_property
    def diffuser_development(self):
        """The bare diffuser, the cone and its back plate tabs, developed exactly: (it laid
        flat, the development, mapping between the flat and the cone both ways)."""
        body = self.diffuser_base.fuse([*map(self.diffuser_back_plate_tab, self.back_plate_tab_params)])
        body = body.removeSplitter()
        flat, _ = unroll_shape(body)
        return flat, development(body.Faces[0]) if len(body.Faces) == 1 else shape_development(body)

    @cached_property
    def diffuser_flat(self):
        """The diffuser laid flat, its front tabs, inner tabs and relief holes drawn in 2D:
        the bare diffuser, the cone and its back plate tabs, developed exactly; its
        front edge, front_rim, taken into the flat by the same development, its lengths
        kept; along it, by length, as the cover's slits: the front tabs at
        front_tab_params, their base along the edge, their sides and tongue square to
        their chord, so they go straight through the slits, frontTabDepth in the middle,
        0.4 of it at their ends; the inner tabs between them and from the edge's ends on
        the back plate to the first and last, a band innerTabDepth wide along the edge's
        own normal, innerTabGap short of each front tab, the outermost two cut along the
        back plate's edge; relief holes at the front tabs'
        ends, on the edge. One face, not yet turned for a sheet."""
        P, rim = self.P, self.front_rim
        flat, dev = self.diffuser_development
        n = max(2, round(rim.Length))
        edge = [dev.to_flat(rim.valueAt(rim.getParameterByLength(min(rim.Length*k/n, rim.Length))))
                for k in range(n + 1)]
        edge = [vec(p.x, p.y, 0) for p in edge]
        inside = flat.BoundBox.Center                    # the diffuser's side of its front edge
        total = self._length(edge)

        def outward(a, b):
            """The unit vector square to a to b, away from the diffuser."""
            e = (b - a).normalize()
            o = vec(-e.y, e.x, 0)
            return o if o.dot((a + b)*0.5 - inside) > 0 else -o

        def at(l):
            """How far along the flat edge length l of the rim is."""
            return l/rim.Length*total

        def behind_plate(corner, at):
            """The flat beyond the back plate at the front edge's end, corner in place, at
            laid flat: a half plane past the line through it along the back plate's
            edge, back_plate_rim laid flat, 10 mm of it, the front edge on its other side."""
            br = self.back_plate_rim
            u, sign = min(((br.FirstParameter, 1), (br.LastParameter, -1)),
                          key=lambda us: (br.valueAt(us[0]) - corner).Length)
            q = dev.to_flat(br.valueAt(br.Curve.parameterAtDistance(sign*10, u)))
            d = (vec(q.x, q.y, 0) - at).normalize()
            m = vec(-d.y, d.x, 0)
            if m.dot(edge[len(edge)//2] - at) > 0:
                m = -m
            L = 1000
            return Part.Face(Part.makePolygon([at - d*L, at + d*L, at + d*L + m*L, at - d*L + m*L, at - d*L]))

        tabs, holes, ends = [], [], []
        for u0, u1 in self.front_tab_params:
            a, b = sorted(at(rim.Curve.length(rim.FirstParameter, u)) for u in (u0, u1))
            ends.append((a, b))
            base = self._along(edge, a, b)
            o = outward(base[0], base[-1])
            tip = [p + o*(P.frontTabDepth*du.lerp(0.4, 1, 1 - abs(2*k/(len(base) - 1) - 1)**2))
                   for k, p in enumerate(base)]
            inner = [p - o*1.0 for p in base]       # 1 mm into the body, so they surely join
            tabs.append(Part.Face(Part.Wire([self._piece(inner), Part.makeLine(inner[-1], tip[-1]),
                                             self._piece(tip[::-1]), Part.makeLine(tip[0], inner[0])])))
            holes += [Part.Face(Part.Wire(Part.makeCircle(P.reliefHoleDia/2, p, vec(0, 0, 1))))
                      for p in (base[0], base[-1])]

        # the inner tabs: from the edge's start, on the back plate, to the first front tab,
        # between each two, and from the last to the edge's end
        stops = [0.0] + [x for ab in ends for x in ab] + [total]
        for s0, s1 in zip(stops[::2], stops[1::2]):
            s0 = s0 + (P.innerTabGap if s0 > 0 else 0)
            s1 = s1 - (P.innerTabGap if s1 < total else 0)
            if s1 - s0 < 2:
                continue
            base = self._along(edge, s0, s1)
            if len(base) == 2:
                base.insert(1, (base[0] + base[1])*0.5)
            out, into = [], []
            for k, p in enumerate(base):
                o = outward(base[max(k - 1, 0)], base[min(k + 1, len(base) - 1)])
                out.append(p + o*P.innerTabDepth)
                into.append(p - o*1.0)              # 1 mm into the body, so they surely join
            tab = Part.Face(Part.Wire([self._piece(into), Part.makeLine(into[-1], out[-1]),
                                       self._piece(out[::-1]), Part.makeLine(out[0], into[0])]))
            # the outermost ones, at the edge's ends on the back plate: their corners past
            # the back plate cut off
            if s0 == 0:
                tab = tab.cut(behind_plate(rim.valueAt(rim.FirstParameter), edge[0])).Faces[0]
            if s1 == total:
                tab = tab.cut(behind_plate(rim.valueAt(rim.LastParameter), edge[-1])).Faces[0]
            tabs.append(tab)

        # all facing the way the body does: faces in one plane facing opposite ways aren't merged
        up = flat.Faces[0].normalAt(0, 0).z > 0
        for t in tabs:
            if (t.normalAt(0, 0).z > 0) != up:
                t.reverse()
        shape = flat.fuse(tabs).removeSplitter().cut(holes)
        print(f"diffuser laid flat, its front drawn in 2D: {len(self.front_tab_params)} front tab(s), "
              f"{len(tabs) - len(self.front_tab_params)} inner tab(s), {len(shape.Faces)} face(s), "
              f"{len(shape.Wires)} outline(s)")
        return shape

    @cached_property
    def diffuser_from_flat(self):
        """The diffuser laid flat, its front drawn in 2D, diffuser_flat, mapped back onto
        its cone, exactly, by the development backwards: each outline, the outer and
        the holes', at 1 mm steps, taken to the cone's own parameters and drawn on it
        there, straight in them, so on the cone; a face on the cone, the holes cut."""
        _, dev = self.diffuser_development
        sfc = dev.surface

        def on_cone(wire):
            uvs = []
            for p in wire.discretize(Distance=1.0):
                q, u = dev.to_surface(p.x, p.y)
                uvs.append(Vector2d(u, sfc.parameter(q)[1]))
            if math.hypot(uvs[-1].x - uvs[0].x, uvs[-1].y - uvs[0].y) < 1e-9:     # closed: its end its start again
                uvs.pop()
            return Part.Wire([Part.Geom2d.Line2dSegment(a, b).toShape(sfc)
                              for a, b in zip(uvs, uvs[1:] + uvs[:1])])

        faces = []
        for face in self.diffuser_flat.Faces:
            placed = Part.Face(sfc, on_cone(face.OuterWire))
            holes = [Part.Face(sfc, on_cone(w)) for w in face.Wires if not w.isSame(face.OuterWire)]
            faces.append(placed.cut(holes) if holes else placed)
        shape = faces[0] if len(faces) == 1 else Part.makeCompound(faces)
        print(f"diffuser from its flat, in place: {len(shape.Faces)} face(s), {shape.Area:.0f} mm²")
        return shape

    def diffuser_back_plate_tab(self, ps):
        def tabCut(e, right):
            if right:
                target_dist = e.Length - self.P.tabCutWidth
                u_min = e.Curve.parameterAtDistance(target_dist, e.FirstParameter) 
                u_max = du.lerp(*e.ParameterRange, 1.1)
            else:
                u_min = du.lerp(*e.ParameterRange, -0.1)
                u_max = e.Curve.parameterAtDistance(self.P.tabCutWidth, e.FirstParameter)

            return dt.tabFaceRec(Part.Edge(e.Curve, u_min, u_max), self.diffuser_cone.Surface,  [0, -self.P.backPlateThickness])

        e = du.sub_edge(self.back_plate_rim, ps)
        depths = [k*self.P.backPlateTabDepth for k in [0.2, -1]]
        tab = dt.tabFaceCurved(e, self.diffuser_cone.Surface, depths )
        return tab.cut([ tabCut(e,False), tabCut(e,True) ]) 

    @cached_property
    def diffuser_front_inner_tabs(self):
        ftp = self.front_tab_params
        depths = [k*self.P.innerTabDepth for k in [-1,0.3] ]
        return [ dt.tabInterFace(self.front_rim, self.diffuser_cone.Surface, p,q, depths) for p,q in zip(ftp,ftp[1:]) ]

    @cached_property
    def diffuser_relief_holes(self):
        # omit first and last parameter (u)
        us = [u for p in self.front_tab_params for u in p][1:-1]
        return [ du.circle2d(self.diffuser_cone.Surface, self.front_rim.valueAt(u), self.P.reliefHoleDia/2) for u in us]

    @cached_property
    def diffuser(self):
        return self.diffuser_base.fuse([
            *map(self.diffuser_front_tab, self.front_tab_params), 
            *map(self.diffuser_back_plate_tab, self.back_plate_tab_params), 
            *self.diffuser_front_inner_tabs,
            ]).cut(self.diffuser_relief_holes)

    @cached_property
    def back_plate_pts(self):
        # flaps by the base
        u_min, u_max, v_min, v_max = self.cover_base.ParameterRange
        return tuple( tuple( self.cover_base.valueAt(u,v) for v in (v_min, v_max) ) for u in (u_min, u_max) )

    @cached_property
    def back_plate(self):
        """Creates the shape of the back plate part."""
        pt0, pt1 = self.back_plate_pts[0]
        v_down = (vec(0, pt1.y, pt1.z) - vec(0, pt0.y, pt0.z)).normalize()

        down1 = self.P.backPlateSideExtension
        down2 = self.P.backPlateDrop
   
        c = vec(0, self._back_plate_y(0), 0)
        r = self.P.lensDia/2
        # around the lens
        pts_round = [ c + r* du.angle_vec(a, -X, -v_down) for a in du.linspace(0, 180, 20) ]
        pts_round = [ pts_round[0]+10*v_down, *pts_round, pts_round[-1]+10*v_down ] 

        pt2 = pt1 + down1*(pt1-pt0).normalize()
        pt3 = pt2 + down2*v_down 
        pt4 = vec(-r, pt3.y, pt3.z)

        # pts_left = [pt0, pt1, pt2, pt3, pt4, pt4 + 5*(pt5-pt4).normalize() ]
        pts_up = [pt0+5*X, pt0, pt0+5*(pt1-pt0).normalize()]
        pts_left = [pt1, pt2, pt3, pt3+10*X]
        pts_middle = [pt4-10*X,pt4, pt4-10*v_down]

        # all onto the back plate's plane, along Y, keeping their height: the cover's
        # corners, the outline follows, leave it where its top isn't at the flash
        # head's front edge, and along Y the top stays at the head's bottom
        n, c0 = self.back_plate_normal, self.back_plate_point
        def onto(pts): return [vec(p.x, c0.y - n.z*(p.z - c0.z)/n.y, p.z) for p in pts]
        pts_round, pts_up, pts_left, pts_middle = map(onto, (pts_round, pts_up, pts_left, pts_middle))

        w = Part.Wire(
            du.connect_edges_with_lines([
                Part.BSplineCurve(pts_up).toShape(), 
                Part.BSplineCurve(pts_left).toShape(),
                Part.BSplineCurve(pts_middle).toShape(),
                Part.BSplineCurve(pts_round).toShape(),
                Part.BSplineCurve(list(map(du.flip_x, reversed(pts_middle)))).toShape(),
                Part.BSplineCurve(list(map(du.flip_x, reversed(pts_left)))).toShape(),
                Part.BSplineCurve(list(map(du.flip_x, reversed(pts_up)))).toShape(),
            ], True))
        f = Part.Face(w)
        return f

    def _cover_fold_frame(self, side):
        """Where the cover's fold on side 0, left, or 1, right, runs: its end points
        pt0 at the flash and pt1 at the bottom, the unit direction vt from pt0 to pt1,
        the back plate's axis pointing down, v, the fold's drop along it, v2, its
        width square to it toward the middle, and the snapper hole centers."""
        pt0, pt1 = self.flash_side_point, self.diffuser_bottom_margin_point
        if side == 0:
            pt0, pt1 = du.flip_x(pt0), du.flip_x(pt1)
        vt = (pt1 - pt0).normalize()
        axis = self.back_plate_plane.Axis
        if axis.z > 0:
            axis = -axis
        v = axis*self.P.mountOffset
        v2 = axis.cross(vt)*self.P.coverFoldWidth
        if abs(pt0.x + v2.x) > abs(pt0.x - v2.x):
            v2 = -v2
        i = self.P.coverFoldHoleInset
        holes = du.linspace(pt0 + v + v2/2 + i*vt, pt1 + v + v2/2 - i*vt, 2)
        return pt0, pt1, vt, axis, v, v2, holes

    # side 0 is left, side 1 is right
    def cover_fold(self, side):
        pt0, pt1, vt, axis, v, v2, holes = self._cover_fold_frame(side)

        # flap going slightly down
        pts = [pt0,pt0+v,pt1+v, pt1, pt0]
        if side==0:
            pts.reverse()
        f1 = Part.Face(Part.makePolygon(pts))

        # folded flap at the bottom (going to the center)
        pts = [p + v for p in [pt0, pt0+v2, pt1+v2, pt1, pt0]]
        pc  = pts[1:3]
        if side==0:
            pts.reverse()

        w = du.round_corners(Part.makePolygon(pts), pc, 6)
        f2 = Part.Face(w)

        f = Part.makeCompound([f1, f2])

        # holes to connect bottom with the cover
        for pt in holes:
            f = f.cut(Part.Face(Part.Wire(Part.makeCircle(self.P.snapHoleDia/2, pt, axis))))

        # holes marking the corners
        r = self.P.cornerMarkDia/2
        for pt in [pt0 + v, pt1 + v]:
            c = Part.Sphere()
            c.Center = pt
            c.Radius = r
            f = f.cut( Part.Solid(Part.Shell([c.toShape()])) )
        return f

    def make_cover_holes(self, side):
        """Cutters for the holes through the back plate matching the cover fold's
        snapper holes on side 0, left, or 1, right."""
        *_, axis, _, _, holes = self._cover_fold_frame(side)
        return [
            Part.Face(Part.Wire(Part.makeCircle(self.P.snapHoleDia/2, pt, axis))).extrude(-12*axis)
            for pt in holes
        ]

    def back_plate_slot(self, us):
        """The back plate's slit for the diffuser's tab at us along back_plate_rim."""
        slot_edge = Part.Edge(
            self.back_plate_rim.Curve,
            *map(du.lerp_fn(*self.back_plate_rim.ParameterRange), us)
        )
        return self._dart_slit(slot_edge, self.back_plate_plane.Axis, self.P.tabCutWidth)

    def _dart_slit(self, slot_edge, plate_axis, cut):
        """The slit for a dart tab standing on slot_edge, in the plane square to
        plate_axis, its stem cut in from both ends: its middle the tab's stem exactly,
        between the undercuts, the very piece of the edge; its ends past it only as far
        along the edge as the tab, cut, the dart's head: circular arcs leaving the edge at
        slotEndAngle and ending slotEndOffset off it, both to the same side; w wide, its
        ends rounded. As a face."""
        u_inner_start, u_inner_end = (
            du.edge_at_dist(slot_edge, cut, from_end)
            for from_end in (False, True)
        )
        stem = Part.Edge(slot_edge.Curve, u_inner_start, u_inner_end)
        w = self.P.thickness + self.P.slotClearance         # the slit's width

        def end_arc(u, sign):
            """The end on from the stem at u, its end, sign 1, or its start, -1, from the
            stem outward: an arc, a line where it comes out straight."""
            p = stem.valueAt(u)
            t = stem.tangentAt(u).normalize()*sign        # along the curve, outward
            side = plate_axis.cross(stem.tangentAt(u)).normalize()
            # its rounded end, w/2 round, reaching just the tab's end
            q = p + t*(cut - w/2) + side*self.P.slotEndOffset
            a = math.radians(self.P.slotEndAngle)
            d = t*math.cos(a) + side*math.sin(a)          # leaving the curve
            v = q - p
            m = v - d*v.dot(d)                            # square to d, toward q
            if m.Length < 1e-6:
                return Part.makeLine(p, q)
            m.normalize()
            r = v.dot(v)/(2*v.dot(m))                     # the circle touching d at p, through q
            c = p + m*r
            mid = c + ((p + q)*0.5 - c).normalize()*r
            return Part.Arc(p, mid, q).toShape()

        start, end = end_arc(u_inner_start, -1), end_arc(u_inner_end, 1)
        start.reverse()                                   # from its far end to the stem
        path = Part.Wire([start, stem, end])

        # the slit, w wide round it, its ends rounded
        return Part.Face(path.makeOffset2D(w/2, openResult=False))

    @cached_property
    def back_plate_complete(self):
        """The final back plate shape with cuts for the inner flaps; and for the
        bib's snap holes where withBib."""
        return self.back_plate.cut([
            *self.make_cover_holes(1),
            *self.make_cover_holes(0),
            *map(self.back_plate_slot, self.back_plate_tab_params),
            *self.inner_layer_plate_slits,
            *(self._bib.snap_holes if self.P.withBib else []),
        ])

    def cover_flash_flap(self, side):
        depth = self.P.flashFlapDepth
        heightFromBottom = heightFromTop = self.P.flashFlapInset
        cv = self.cover_back_rim

        # extrude cover_back_rim backwards and cut from it
        p1, p2 = [ cv.Curve.parameterAtDistance(d) for d in [heightFromBottom,self.P.flashHeadHeight-heightFromTop]]
        pts = [ cv.valueAt(p1), cv.valueAt(p2) ]
        pts += [pts[1]-depth*Y,pts[0]-depth*Y,pts[0]]

        # "moving" to center (eliminate X)
        pts = [ vec(0,pt.y,pt.z) for pt in pts ]
        w = du.round_corners(Part.makePolygon(pts), pts[2:4], 5)

        sidevec = X * (100 if side == 1 else -100)
        cutter = Part.Face(w).extrude(sidevec)

        # cutting holes for the tightening strap
        strapWidth, strapThickness, strapMargin = self.P.strapWidth, self.P.strapThickness, self.P.strapMargin
        scutters = []
        for pt in du.lerp_list(pts[0], pts[1], [0.35, 0.65]):
            spts = [ pt + j*strapThickness/2*Z - (strapMargin+i*strapWidth)*Y for i,j in [ (0,-1), (1,-1), (1,1), (0,1) , (0,-1) ]]
            w = du.round_corners(Part.makePolygon(spts), spts, 0.5)
            scutters.append(Part.Face(w).extrude(sidevec))

        return cv.extrude(-(depth+10)*Y).common(cutter).cut(scutters)

    @cached_property
    def cover(self):
        """Builds the cover with cuts for the flaps and other features."""

        # small spheres marking flash head corners
        pt0 = self.flash_point + self.P.flashHeadWidth/2*X
        pt1 = pt0 + Z*(self.P.flashHeadHeight+2)
        flashMarks = [ Part.makeSphere(2.5).translate(pt) for pt in [pt0, pt1, du.flip_x(pt0), du.flip_x(pt1)] ]

        appendages = []
        for side in (0, 1):
            appendages.append( self.cover_flash_flap(side))
            appendages.append( self.cover_fold(side) )

        return self.cover_base.fuse(appendages).cut(self.cover_front_slots + flashMarks)

    @cached_property
    def cover_front_slots(self):
        """Builds the cutting shapes for the cover front flaps."""
        return [ dt.slotFace(du.sub_edge(self.front_rim, ps), self.cover_base.Surface, self.P.thickness) for ps in self.front_tab_params ]

    @cached_property
    def inner_layer_axis(self):
        """The inner layer's axis, along X: a point on it, at x = 0, through the middle
        of the flash head's front, innerLayerAxisBehind behind it."""
        return self.flash_point + Z*(self.P.flashHeadHeight/2) - Y*self.P.innerLayerAxisBehind

    @cached_property
    def inner_layer(self):
        """The inner layer, a second diffusing layer between the flash and the diffuser: a
        cylinder innerLayerRadius about inner_layer_axis, along X, kept where it's inside:
        in front of the back plate, in front of the cover's back edge, its XZ plane, and
        under the cover, its main surface; the piece in front of the flash, a hood round
        its front from the cover down to the back plate. Its seam behind, toward the
        back plate, where it's cut away, so the hood is one face."""
        R, c = self.P.innerLayerRadius, self.inner_layer_axis
        seam = self.back_plate_normal          # square to X, the plate holding the X direction
        start = c + seam*R - X*FAR
        cyl = Part.makeLine(start, start + X*(2*FAR)).revolve(c, X, 360)
        cyl = cyl.cut([self.back_plate_half_space, self._half_space(self.cover_back_point, -Y)])
        front = Part.Vertex(c + Y*R)
        d_cut = cyl.distToShape(front)[0] if cyl.Faces else None
        # split by the cover, its main surface; the piece holding the hood's front, at x = 0.
        # From the split's result itself, its map leaving the cut cylinder's pieces out: the
        # cover's pieces among them, but the front's ~30 mm below the cover
        split, _ = cyl.generalFuse([self.cover_base])
        faces = split.Faces
        dists = [f.distToShape(front)[0] for f in faces]
        if not faces or min(dists) > 0.01:
            print(f"inner layer: {len(cyl.Faces)} face(s) after the plate's and the back edge's cuts, "
                  f"its front {d_cut} mm off them; {len(faces)} face(s) after the cover's split, its own among them:")
            for f, d in zip(faces, dists):
                b = f.BoundBox
                print(f"  {f.Area:.0f} mm², {d:.2f} mm off its front, x {b.XMin:.1f} … {b.XMax:.1f}, "
                      f"y {b.YMin:.1f} … {b.YMax:.1f}, z {b.ZMin:.1f} … {b.ZMax:.1f}")
            raise ValueError(f"inner layer: no piece of it through its front, {front.Point}, under the cover")
        hood = faces[dists.index(min(dists))]
        # never touching the diffuser, the outer layer, its tabs and all
        gap = hood.distToShape(self.diffuser)[0]
        if gap < self.P.innerLayerMinGap:
            raise ValueError(f"inner layer: only {gap:.1f} mm from the diffuser, less than innerLayerMinGap, "
                             f"{self.P.innerLayerMinGap:g} mm: make innerLayerRadius smaller")
        return hood

    @cached_property
    def inner_layer_edges(self):
        """The inner layer's edges: (its bottom, on the back plate, a straight line along X;
        its top, along the cover, its pieces chained into one spline from left, -x, to
        right)."""
        hood, n, p0 = self.inner_layer, self.back_plate_normal, self.back_plate_point

        def on_plate(e):
            return all(abs((e.valueAt(u) - p0).dot(n)) < 1e-3 for u in du.linspace(*e.ParameterRange, 4))
        bottom = [e for e in hood.Edges if on_plate(e)]
        top = [e for e in hood.Edges if not on_plate(e) and e.distToShape(self.cover_base)[0] < 1e-2]
        if len(bottom) != 1 or not top:
            raise ValueError(f"inner layer: {len(bottom)} edge(s) on the back plate, {len(top)} along the cover; "
                             f"one and some wanted")
        pts = Part.Wire(Part.__sortEdges__(top)).discretize(Distance=1.0)
        if pts[0].x > pts[-1].x:
            pts.reverse()
        return bottom[0], self._spline_through(pts)

    @staticmethod
    def _edge_piece(e, a, b):
        """The piece of the edge e from a to b mm along it."""
        return Part.Edge(e.Curve, *(e.Curve.parameterAtDistance(l, e.FirstParameter) for l in (a, b)))

    @cached_property
    def inner_layer_tab_edges(self):
        """Where the inner layer's tabs go, as the pieces of its edges they stand on,
        innerLayerTabWidth long: {"plate": two on its bottom, innerLayerPlateTabInset in
        from its corners; "cover": two on its top, at its upper corners, where the cover
        turns from its sides to its top, the edge running at 45° there, seen from the
        front}."""
        P, w = self.P, self.P.innerLayerTabWidth
        bottom, top = self.inner_layer_edges
        L = bottom.Length
        if L < 2*(P.innerLayerPlateTabInset + w):
            print(f"warning: inner layer: its bottom edge, {L:.1f} mm, too short for two tabs "
                  f"{P.innerLayerPlateTabInset:g} mm in from its corners")
        i = P.innerLayerPlateTabInset
        plate = [self._edge_piece(bottom, i, i + w), self._edge_piece(bottom, L - i - w, L - i)]
        # the upper corners: on each half, where the edge runs at 45° between up and across
        n = max(2, round(top.Length))
        ls = [top.Length*k/n for k in range(n + 1)]
        def slant(l):
            t = top.tangentAt(top.Curve.parameterAtDistance(l, top.FirstParameter))
            return abs(abs(t.x) - abs(t.z))
        corners = [min((l for l in ls if l < top.Length/2), key=slant),
                   min((l for l in ls if l > top.Length/2), key=slant)]
        cover = [self._edge_piece(top, c - w/2, c + w/2) for c in corners]
        for name, es in (("back plate", plate), ("cover", cover)):
            for e in es:
                m = e.valueAt((e.FirstParameter + e.LastParameter)/2)
                print(f"inner layer: a tab into the {name} at x {m.x:.1f}, y {m.y:.1f}, z {m.z:.1f}")
        return {"plate": plate, "cover": cover}

    def _dart_tab(self, e, sfc, body, depth, cut, cut_depth):
        """A dart tab on the surface sfc along the edge e of body, reaching depth out past
        it in its middle, less toward its ends; its stem notched at both ends, cut wide
        along the edge, cut_depth out from it: the sheet it goes through, its barbs
        catching behind it. Out is the side away from body."""
        # tabFaceRec's offsets run along the edge's secant crossed with the surface's
        # normal: out the side its probe doesn't overlap body
        probe = dt.tabFaceRec(e, sfc, [0, 2])
        s = 1 if probe.common(body).Area < 0.5*probe.Area else -1
        tab = dt.tabFaceCurved(e, sfc, [-s*1.0, s*depth])      # 1 mm into the body, so they surely join
        notches = []
        for from_end in (False, True):
            if from_end:
                u0, u1 = du.edge_at_dist(e, e.Length - cut), du.lerp(*e.ParameterRange, 1.1)
            else:
                u0, u1 = du.lerp(*e.ParameterRange, -0.1), du.edge_at_dist(e, cut)
            notches.append(dt.tabFaceRec(Part.Edge(e.Curve, u0, u1), sfc, [0, s*cut_depth]))
        return tab.cut(notches)

    @cached_property
    def inner_layer_complete(self):
        """The inner layer with its dart tabs: into the back plate, notched for its
        thickness, and into the cover, notched for the sheet's."""
        P, hood = self.P, self.inner_layer
        sfc, edges = hood.Surface, self.inner_layer_tab_edges
        tabs = ([self._dart_tab(e, sfc, hood, P.innerLayerTabDepth, P.innerLayerTabCut, P.backPlateThickness)
                 for e in edges["plate"]]
                + [self._dart_tab(e, sfc, hood, P.innerLayerTabDepth, P.innerLayerTabCut, P.thickness)
                   for e in edges["cover"]])
        return hood.fuse(tabs).removeSplitter()

    @cached_property
    def inner_layer_plate_slits(self):
        """The back plate's slits for the inner layer's tabs, as the diffuser's."""
        return [self._dart_slit(e, self.back_plate_plane.Axis, self.P.innerLayerTabCut)
                for e in self.inner_layer_tab_edges["plate"]]

    def cover_to_flat(self, p):
        """A point on the cover in 3D, on the flat cover."""
        L = self.cover_dev_layout
        return self._dev_map(p, L["tris3d"], L["tris2d"])

    @cached_property
    def cover_dev_inner_slits(self):
        """The flat cover's slits for the inner layer's tabs: each tab's edge along the
        cover taken onto the flat cover, a spline, the slit then made there as the back
        plate's, in the XY plane."""
        slits = []
        for e in self.inner_layer_tab_edges["cover"]:
            pts = [self.cover_to_flat(p) for p in e.discretize(Number=20)]
            flat = self._spline_through([vec(p.x, p.y, 0) for p in pts])
            slits.append(self._dart_slit(flat, Z, self.P.innerLayerTabCut))
        return slits

    @cached_property
    def flash_head(self):
        """Builds the box representing the flash head: from its front, at flash_point,
        flashHeadDepth back, its back above the lens's mount."""
        w = self.P.flashHeadWidth
        d = self.P.flashHeadDepth
        h = self.P.flashHeadHeight
        box = Part.makeBox(w, d, h)     # from its corner toward +Y, forward: moved back by its depth
        box.translate(-w/2*X + (self.P.topHeight - self.P.flashHeadHeight)*Z - Y*(self.P.flashBehindLens + d))
        return box

    @cached_property
    def diffuser_top_point(self):
        z = self.P.lensDia/2
        return vec(0, self._back_plate_y(z), z)

    @cached_property
    def diffuser_bottom_point(self):
        x = self.P.diffuserBottomOverhang + self.P.lensDia/2
        z = -self.P.diffuserBottomDrop*self.P.lensDia
        return vec(x, self._back_plate_y(z), z)

    @cached_property
    def diffuser_bottom_margin_point(self):
        ptUp = self.flash_side_point
        ptBottom = self.diffuser_bottom_point
        return ptBottom + (ptBottom-ptUp).normalize()*self.P.coverFrontMargin

    @cached_property
    def middle_front_tab_params(self):
        """Parameters on the front rim of the ends of the front tab in its middle, or
        None where no tab is there."""
        rim = self.front_rim
        mid = rim.Curve.parameterAtDistance(rim.Length/2, rim.FirstParameter)
        for u0, u1 in self.front_tab_params:
            if min(u0, u1) <= mid <= max(u0, u1):
                return u0, u1
        return None

    @cached_property
    def _cover_unrolled(self):
        """The whole cover laid flat, and the function mapping a point on its body to
        the flat."""
        flat, _, misfits, to_flat = unroll_composite(self.cover, mapper=True, report=True)
        for i, err in misfits:
            if err > 0.05:
                print(f"warning: cover: fold {i} fits only within {err:.2f} mm")
        return flat, to_flat     # one outline already, merged by unroll_composite

    @cached_property
    def cover_flat(self):
        """The whole cover laid flat, uncut, in the flat's own placement."""
        return self._cover_unrolled[0]

    @cached_property
    def cover_flat_guides(self):
        """Where the cover is cut in the flat, in the flat's own placement: a dict of
        c0 and d, a point on the cover's flat middle line and its direction, n square
        to it toward the +x side, reach, how far the middle front tab's slot reaches
        from the middle, cut and overlap, the distances from the middle of the cut
        and of the edge of the overlap past it, and lines, edges to show them.

        The middle line is the line best fitting the flat image of the cover's
        middle, its section with the plane x = 0; straight where the cover's
        symmetric and developable."""
        P = self.P
        flat, to_flat = self._cover_unrolled
        base = self.cover_base
        sfc = base.Surface

        # how symmetric the cover is in 3D: its mirrored points' distance from it
        u_min, u_max, v_min, v_max = base.ParameterRange
        asym = max((lambda q: (sfc.value(*sfc.parameter(q)) - q).Length)(
                       du.flip_x(base.valueAt(du.lerp(u_min, u_max, ku), du.lerp(v_min, v_max, kv))))
                   for ku in du.linspace(0.05, 0.95, 10) for kv in du.linspace(0.1, 0.9, 5))
        if asym > 0.1:
            print(f"warning: cover: its surface is symmetric only within {asym:.2f} mm")

        # the middle's flat image, and the line fitting it
        middle = [to_flat(p) for p in self._cover_cut(0).discretize(Number=60)]
        c0 = sum(middle, vec())*(1/len(middle))
        sxx = sum((m.x - c0.x)**2 for m in middle)
        syy = sum((m.y - c0.y)**2 for m in middle)
        sxy = sum((m.x - c0.x)*(m.y - c0.y) for m in middle)
        a = 0.5*math.atan2(2*sxy, sxx - syy)
        d = vec(math.cos(a), math.sin(a))
        n = vec(-d.y, d.x)
        probe = self._cover_cut(5)
        if (to_flat(probe.valueAt((probe.FirstParameter + probe.LastParameter)/2)) - c0).dot(n) < 0:
            n = -n
        bent = max(abs((m - c0).dot(n)) for m in middle)
        if bent > 0.5:
            print(f"warning: cover: its middle laid flat is straight only within {bent:.2f} mm")

        # the middle front tab's slot: the hole of the flat cover across the middle line,
        # else the tab's ends mapped to the flat
        reach = None
        outer = max(flat.Faces, key=lambda f: f.Area).OuterWire
        for face in flat.Faces:
            for w in face.Wires:
                if w.isSame(outer):
                    continue
                offs = [(p - c0).dot(n) for p in w.discretize(Number=24)]
                if min(offs) < 0 < max(offs):
                    r = max(abs(o) for o in offs)
                    reach = r if reach is None else max(reach, r)
        if reach is None:
            ps = self.middle_front_tab_params
            if ps is None:
                print("warning: cover: no middle front tab")
                reach = 0.0
            else:
                print("warning: cover: no hole across its middle; the middle front tab's ends mapped")
                rim = du.sub_edge(self.front_rim, ps)
                reach = P.thickness + max(abs((to_flat(p) - c0).dot(n)) for p in rim.discretize(Number=20))
        cut = reach + P.coverSplitGap
        overlap = cut + P.coverStitch.margin

        L = 2*FAR
        def line(off): return Part.makeLine(c0 + d*(-L) + n*off, c0 + d*L + n*off)
        lines = {"middle": line(0), "cut": line(cut), "overlap": line(overlap),
                 "middle-section": Part.makePolygon(middle)}
        return dict(c0=c0, d=d, n=n, reach=reach, cut=cut, overlap=overlap, bent=bent, lines=lines)

    @cached_property
    def cover_flat_halves(self):
        """The cover laid flat and cut in two there: (the part with the slits, the
        part with the tabs), in the flat's own placement.

        The cut is a straight line parallel to the flat cover's axis of symmetry, its
        middle, coverSplitGap past the slot of the middle front tab, toward +x; see
        cover_flat_guides. The part with the slits keeps the middle, slot and front
        tab whole, and reaches coverStitch.margin past the cut over the other; its
        slits lie along the cut, and the other part's tabs reach from its edge
        through them, spread along the seam as Stitch spreads them, tabIndent in
        from its ends."""
        P = self.P
        flat = self.cover_flat
        g = self.cover_flat_guides
        c0, d, n, cut = g["c0"], g["d"], g["n"], g["cut"]
        L = 10*FAR     # past the whole flat cover

        def band(lo, hi):
            """The flat cover's part between the lines lo and hi from the middle along n."""
            pts = [c0 + d*a + n*b for a, b in ((-L, lo), (L, lo), (L, hi), (-L, hi), (-L, lo))]
            return flat.common(Part.Face(Part.makePolygon(pts)))

        slit_part = band(-L, g["overlap"])
        tab_part = band(cut, L)
        print(f"cover: flat {flat.Area:.0f} mm², the part with the slits {slit_part.Area:.0f} mm², "
              f"the part with the tabs {tab_part.Area:.0f} mm² before its tabs")
        if tab_part.Area < 1 or slit_part.Area < 1:
            raise ValueError("cover: a part of the cut is empty")

        # the seam: where the cut's line crosses the flat cover
        seam = g["lines"]["cut"].common(flat)
        ts = [(v.Point - c0).dot(d) for v in seam.Vertexes]
        if not ts:
            bb = flat.BoundBox
            raise ValueError(f"cover: the cut, {cut:.1f} mm from the middle, misses the flat cover "
                             f"(x {bb.XMin:.0f}…{bb.XMax:.0f}, y {bb.YMin:.0f}…{bb.YMax:.0f}; "
                             f"middle through ({c0.x:.0f}, {c0.y:.0f}) along ({d.x:.2f}, {d.y:.2f}))")
        p0 = c0 + d*min(ts) + n*cut
        print(f"cover: middle slot reaches {g['reach']:.1f} mm from the middle, cut at {cut:.1f}, "
              f"overlap to {g['overlap']:.1f}, seam {max(ts) - min(ts):.1f} mm long "
              f"in {len(seam.Edges)} piece(s)")
        stitch = st.FlatStitch(p0, d, -n, max(ts) - min(ts), st.Params(
            tabIndent=P.coverStitch.tabIndent, numTabs=P.coverStitch.numTabs,
            shift=P.coverStitch.shift, thickness=P.thickness, tabHeight=P.coverStitch.tabHeight))
        # one outline each, ready to cut; closing only what overlaps, not the 0.1 mm
        # between a tab and its stopper
        slit_part = merge_flat(slit_part, 0.02).cut(stitch.slots())
        tab_part = merge_flat(Part.makeCompound(tab_part.Faces + stitch.tabs() + stitch.stopper_tabs()), 0.02)
        return slit_part, tab_part

    def lay_out(self, flat, cost=landscape_diagonal):
        """A flat part turned to the angle with the lowest cost of its bounding box, see
        rotate_until, at z = 0."""
        flat = rotate_until(flat.copy(), du.linspace(0, 180, 360), cost)
        return flat.translate(vec(z=-flat.BoundBox.ZMin))

    def _cover_cut(self, x):
        """The edge where the plane at x, square to the X axis, crosses the cover's
        surface: a line parallel to the cover's middle seen from above, straight on
        its flat top. One edge across the whole cover, as the stitch needs."""
        section = self.cover_base.section(Part.Plane(vec(x, 0, 0), X).toShape())
        edges = section.Edges
        if len(edges) == 1:
            e = edges[0]
        else:
            bs = Part.BSplineCurve()
            bs.interpolate(Part.Wire(Part.__sortEdges__(edges)).discretize(Distance=1.0))
            e = bs.toShape()
        # running from the cover's back edge to its front, as the stitch's tabs expect
        back = self.cover_back_rim
        first, last = e.valueAt(e.FirstParameter), e.valueAt(e.LastParameter)
        if back.distToShape(Part.Vertex(first))[0] > back.distToShape(Part.Vertex(last))[0]:
            e = du.reverse_edge(e)
        return e

