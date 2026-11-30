"""Exact development of faces on developable surfaces: planes, cylinders, cones,
and ruled surfaces, exactly where they're developable, closely where nearly.

A cylinder or a cone can be laid flat without stretching, so every point of it
has its exact place on the flat sheet, and back; a ruled surface is laid flat
strip by strip, see RuledDev. A Development holds that mapping
for one surface; unroll() lays a face flat as a true face, holes and all, its
edges matched to the original ones, and wrap() puts a flat face back onto the
surface. check() compares the areas and edge lengths, which developing keeps.

    dev = development(face)
    flat, edge_map = unroll(face, dev)
    print(check(face, flat))

The flat sheet is the XY plane. On a cylinder x runs along the circumference
from the surface's angle 0, y along the axis; on a cone the apex is at the
origin, and a point at distance s from it, at angle u around the axis, lies at
distance s from the origin, at angle u·sin(half angle).
"""

import math
from itertools import accumulate

import FreeCAD, Part

from diffuser.util import vec

Vector2d = FreeCAD.Base.Vector2d

TOL = 1e-4      # mm, deviation still taken as a line or an arc

class Development:
    """The mapping between a face's surface and the flat sheet. u is the surface's
    angle around its axis, kept continuous around u0, the middle of the face, so a
    face across the surface's seam isn't torn apart."""

    def __init__(self, surface, u0, v0):
        self.surface = surface
        self.u0 = u0
        self.v0 = v0    # a parameter on the face, where the reference directions are taken

    def uv(self, p):
        """Surface parameters of a point on the surface, u continuous around u0."""
        u, v = self.surface.parameter(p)
        return u + 2*math.pi*round((self.u0 - u)/(2*math.pi)), v

    def to_flat(self, p):
        """Flat point of a point on the surface."""
        raise NotImplementedError

    def to_surface(self, x, y):
        """Point on the surface of a flat point, and its u."""
        raise NotImplementedError

class PlaneDev(Development):
    """A plane is flat already: its own parameters."""

    def uv(self, p):
        return self.surface.parameter(p)

    def to_flat(self, p):
        u, v = self.uv(p)
        return vec(u, v)

    def to_surface(self, x, y):
        return self.surface.value(x, y), x

class _RevolutionDev(Development):
    """Common to surfaces around an axis: the turn by u about it, in the sense the
    surface's u goes."""

    def __init__(self, surface, u0, v0, axis_point, axis_dir):
        super().__init__(surface, u0, v0)
        self.axis_point = axis_point
        self.axis_dir = vec(*axis_dir).normalize()
        p0, p1 = surface.value(0, v0), surface.value(1e-3, v0)
        r0 = self._radial(p0)
        self.sense = 1 if self.axis_dir.dot(r0.cross(p1 - p0)) > 0 else -1

    def _radial(self, p):
        """Direction from the axis to p, square to it."""
        d = p - self.axis_point
        return (d - self.axis_dir*d.dot(self.axis_dir)).normalize()

    def _turn(self, v, u):
        return FreeCAD.Rotation(self.axis_dir, math.degrees(self.sense*u)).multVec(v)

class CylinderDev(_RevolutionDev):
    def __init__(self, surface, u0, v0, axis_point, axis_dir, radius):
        super().__init__(surface, u0, v0, axis_point, axis_dir)
        self.radius = radius
        self.r0 = self._radial(surface.value(0, v0))

    def to_flat(self, p):
        u, _ = self.uv(p)
        return vec(self.radius*u, (p - self.axis_point).dot(self.axis_dir))

    def to_surface(self, x, y):
        u = x/self.radius
        return self.axis_point + self.axis_dir*y + self._turn(self.r0, u)*self.radius, u

class ConeDev(_RevolutionDev):
    def __init__(self, surface, u0, v0, axis_point, axis_dir, apex, sin_half):
        super().__init__(surface, u0, v0, axis_point, axis_dir)
        self.apex = apex
        self.sin_half = sin_half
        self.g0 = (surface.value(0, v0) - apex).normalize()     # along the generator at u = 0

    def to_flat(self, p):
        u, _ = self.uv(p)
        s, a = (p - self.apex).Length, u*self.sin_half
        return vec(s*math.cos(a), s*math.sin(a))

    def to_surface(self, x, y):
        a0 = self.u0*self.sin_half     # flat angle of the face's middle, a's kept continuous around
        a = math.atan2(y, x)
        a += 2*math.pi*round((a0 - a)/(2*math.pi))
        u = a/self.sin_half
        return self.apex + self._turn(self.g0, u)*math.hypot(x, y), u

def _cross2(a, b):
    return a.x*b.y - a.y*b.x

def _place(p, q, r1, r2, side):
    """Flat point at distance r1 from p and r2 from q, to the left of p→q for side 1,
    to the right for -1: the third corner of a triangle laid down on the edge p, q."""
    d = q - p
    L = d.Length
    e = d*(1/L)
    a = (r1*r1 - r2*r2 + L*L)/(2*L)
    h = math.sqrt(max(r1*r1 - a*a, 0))
    return p + e*a + vec(-e.y, e.x)*(h*side)

class RuledDev(Development):
    """Development of a ruled surface, S(t, s) = C(t) + s·d(t), straight along s: its
    parameters u, v, whichever is straight being s. Exact where the surface is
    developable, close where it nearly is.

    The surface is cut into thin strips between rulings, every step mm along its
    edge at s's low end, and each strip is laid flat as two triangles, hinged to
    the previous strip along their shared ruling, so all their edges keep their
    lengths. A point maps to the flat by its place in its strip, bilinearly between
    the strip's laid corners; points past the surface's edges are extrapolated,
    along the rulings or past the end strips, as tabs need.

    nonplanarity is the largest distance, in mm, of a strip's fourth corner from the
    plane of the other three: about zero for a developable surface. crossings lists
    the strips whose two rulings cross in the flat, where the surface would fold
    over itself."""

    def __init__(self, surface, u_range, v_range, step=1.0):
        (umin, umax), (vmin, vmax) = u_range, v_range
        super().__init__(surface, (umin + umax)/2, (vmin + vmax)/2)
        if self._straight(surface, u_range, v_range, along_v=True):
            self.swap = False
        elif self._straight(surface, u_range, v_range, along_v=False):
            self.swap = True
        else:
            raise NotImplementedError(f"not a ruled surface: {type(surface).__name__}")
        (t0, t1), (self.s0, self.s1) = (v_range, u_range) if self.swap else (u_range, v_range)

        # strips every step mm along the edge at s0
        fine = [self._point(t0 + (t1 - t0)*k/200, self.s0) for k in range(201)]
        length = sum((q - p).Length for p, q in zip(fine, fine[1:]))
        n = max(20, int(math.ceil(length/step)))
        self.ts = [t0 + (t1 - t0)*k/n for k in range(n + 1)]
        A = [self._point(t, self.s0) for t in self.ts]
        B = [self._point(t, self.s1) for t in self.ts]

        # Each strip's triangles turn the way its own plane does, the normal of its first
        # triangle, A, B, A' (A', B' the next ruling's ends); so all are laid the same way
        # round, and none depends on the surface's normal, undefined where the surface
        # degenerates. A strip too thin to have a plane takes its neighbor's.
        normals = []
        self.nonplanarity, self.crossings = 0.0, []
        for i in range(n):
            own = (B[i] - A[i]).cross(A[i + 1] - A[i])
            if own.Length > 1e-12:
                normals.append(own.normalize())
                self.nonplanarity = max(self.nonplanarity, abs((B[i + 1] - A[i]).dot(normals[-1])))
            else:
                normals.append(None)
        for i in range(n):          # fill the gaps from neighbors
            if normals[i] is None:
                normals[i] = next((normals[j] for j in sorted(range(n), key=lambda j: abs(j - i))
                                   if normals[j] is not None), vec(0, 0, 1))

        def side(i, P, Q, R):
            return 1 if normals[i].dot((Q - P).cross(R - P)) >= 0 else -1

        # Laid out from the ruling halfway along the edge, out to both ends, so a not
        # quite developable surface's error spreads evenly to both sides, and a
        # symmetric surface lays flat symmetric.
        steps = [0] + list(accumulate((q - p).Length for p, q in zip(A, A[1:])))
        m = min(range(n + 1), key=lambda i: abs(steps[i] - steps[-1]/2))
        a, b = [None]*(n + 1), [None]*(n + 1)
        a[m], b[m] = vec(0, 0), vec(0, (B[m] - A[m]).Length)
        for i in range(m, n):       # toward the end
            a[i + 1] = _place(a[i], b[i], (A[i + 1] - A[i]).Length, (A[i + 1] - B[i]).Length,
                              side(i, A[i], B[i], A[i + 1]))
            b[i + 1] = _place(a[i + 1], b[i], (B[i + 1] - A[i + 1]).Length, (B[i + 1] - B[i]).Length,
                              side(i, A[i + 1], B[i], B[i + 1]))
        for i in range(m, 0, -1):   # toward the start, the mirror of the above
            a[i - 1] = _place(a[i], b[i], (A[i - 1] - A[i]).Length, (A[i - 1] - B[i]).Length,
                              side(i - 1, A[i], B[i], A[i - 1]))
            b[i - 1] = _place(a[i - 1], b[i], (B[i - 1] - A[i - 1]).Length, (B[i - 1] - B[i]).Length,
                              side(i - 1, A[i - 1], B[i], B[i - 1]))
        for i in range(n):
            if self._rulings_cross(a[i], b[i], a[i + 1], b[i + 1]):
                self.crossings.append(i)
        self.a, self.b = a, b
        # the side of each ruling, a→b, the following ones lie on
        self.forward = 1 if _cross2(b[0] - a[0], a[1] - a[0]) > 0 else -1

    @staticmethod
    def _straight(surface, u_range, v_range, along_v):
        """Whether the surface's lines along v (or u) are straight."""
        (umin, umax), (vmin, vmax) = u_range, v_range
        for k in (0.1, 0.3, 0.5, 0.7, 0.9):
            if along_v:
                u = umin + (umax - umin)*k
                p, m, q = (surface.value(u, v) for v in (vmin, (vmin + vmax)/2, vmax))
            else:
                v = vmin + (vmax - vmin)*k
                p, m, q = (surface.value(u, v) for u in (umin, (umin + umax)/2, umax))
            if (m - (p + q)*0.5).Length > TOL*10:
                return False
        return True

    @staticmethod
    def _rulings_cross(a0, b0, a1, b1):
        """Whether the flat segments a0-b0 and a1-b1 cross."""
        d0, d1 = b0 - a0, b1 - a1
        den = _cross2(d0, d1)
        if abs(den) < 1e-12:
            return False
        w = a1 - a0
        k0, k1 = _cross2(w, d1)/den, _cross2(w, d0)/den
        return 0 < k0 < 1 and 0 < k1 < 1

    def _uv(self, t, s):
        return (s, t) if self.swap else (t, s)

    def _ts(self, u, v):
        return (v, u) if self.swap else (u, v)

    def _point(self, t, s):
        return self.surface.value(*self._uv(t, s))

    def _strip(self, t):
        """Index of the strip t lies in, the end ones for t past the ends."""
        ts = self.ts
        lo, hi = 0, len(ts) - 2
        if (ts[-1] - ts[0])*(t - ts[0]) <= 0:
            return 0
        while lo < hi:
            m = (lo + hi + 1)//2
            if (ts[m] - t)*(ts[-1] - ts[0]) <= 0:
                lo = m
            else:
                hi = m - 1
        return lo

    def _corners(self, i):
        return self.a[i], self.b[i], self.a[i + 1], self.b[i + 1]

    def flat_uv(self, u, v):
        """Flat point of surface parameters u, v."""
        t, s = self._ts(u, v)
        i = self._strip(t)
        al = (t - self.ts[i])/(self.ts[i + 1] - self.ts[i])
        be = (s - self.s0)/(self.s1 - self.s0)
        a0, b0, a1, b1 = self._corners(i)
        return (a0*(1 - be) + b0*be)*(1 - al) + (a1*(1 - be) + b1*be)*al

    def params(self, x, y):
        """Surface parameters u, v of a flat point: its strip found between the flat
        rulings, its place in it by inverting the bilinear map."""
        q = vec(x, y)
        n = len(self.ts) - 1

        def ahead(j):       # q on the side of ruling j the following rulings lie on
            return self.forward*_cross2(self.b[j] - self.a[j], q - self.a[j]) >= 0

        if not ahead(0):
            i = 0
        elif ahead(n):
            i = n - 1
        else:
            lo, hi = 0, n       # ahead(lo), not ahead(hi)
            while hi - lo > 1:
                m = (lo + hi)//2
                if ahead(m):
                    lo = m
                else:
                    hi = m
            i = lo

        a0, b0, a1, b1 = self._corners(i)
        r = b0 - a0
        al, be = 0.5, (q - a0).dot(r)/r.dot(r)
        for _ in range(30):
            f = (a0*(1 - be) + b0*be)*(1 - al) + (a1*(1 - be) + b1*be)*al - q
            ja = (a1 - a0)*(1 - be) + (b1 - b0)*be
            jb = (b0 - a0)*(1 - al) + (b1 - a1)*al
            det = _cross2(ja, jb)
            if abs(det) < 1e-15:
                break
            dal, dbe = _cross2(f, jb)/det, _cross2(ja, f)/det
            al, be = al - dal, be - dbe
            if abs(dal) + abs(dbe) < 1e-12:
                break
        t = self.ts[i] + al*(self.ts[i + 1] - self.ts[i])
        return self._uv(t, self.s0 + be*(self.s1 - self.s0))

    def uv(self, p):
        return self.surface.parameter(p)

    def to_flat(self, p):
        return self.flat_uv(*self.surface.parameter(p))

    def to_surface(self, x, y):
        u, v = self.params(x, y)
        return self.surface.value(u, v), u

def development(face, u0=None):
    """The Development of the face's surface: a plane, a cylinder, a cone, or a
    line revolved about an axis, which is one of the two. u0, the angle the
    face's u is kept continuous around, is the middle of the face by default."""
    s = face.Surface
    umin, umax, vmin, vmax = face.ParameterRange
    v0 = (vmin + vmax)/2
    if u0 is None:
        u0 = (umin + umax)/2
    if isinstance(s, Part.Plane):
        return PlaneDev(s, u0, v0)
    if isinstance(s, Part.Cylinder):
        return CylinderDev(s, u0, v0, s.Center, s.Axis, s.Radius)
    if isinstance(s, Part.Cone):
        return ConeDev(s, u0, v0, s.Apex, s.Axis, s.Apex, abs(math.sin(s.SemiAngle)))
    if isinstance(s, Part.SurfaceOfRevolution):
        b = s.BasisCurve
        p, q = b.value(0), b.value(1)
        mid = b.value(0.5)
        d = q - p
        if d.Length < 1e-12 or (mid - (p + q)/2).Length > TOL:
            raise NotImplementedError("revolved curve isn't a line")
        A, D = s.Location, vec(*s.Direction).normalize()
        d.normalize()
        sin_half = d.cross(D).Length
        if sin_half < 1e-9:     # parallel to the axis
            w = p - A
            return CylinderDev(s, u0, v0, A, D, (w - D*w.dot(D)).Length)
        # apex: where the line meets the axis, the closest points of the two
        w0 = p - A
        b_, dd, e = d.dot(D), d.dot(w0), D.dot(w0)
        t = (b_*e - dd)/(1 - b_*b_)
        return ConeDev(s, u0, v0, A, D, p + d*t, sin_half)
    # anything else ruled, a BSpline surface from Part.makeRuledSurface say; raises
    # NotImplementedError where it isn't
    return RuledDev(s, (umin, umax), (vmin, vmax))

def _collinear(pts):
    a, b = pts[0], pts[-1]
    d = b - a
    if d.Length < TOL:
        return False
    d.normalize()
    return all(((p - a) - d*(p - a).dot(d)).Length < TOL for p in pts)

def _arc(pts):
    """The arc through pts if they all lie on one, or None."""
    if len(pts) < 3:
        return None
    try:
        arc = Part.ArcOfCircle(pts[0], pts[len(pts)//2], pts[-1])
    except Exception:       # collinear points
        return None
    c, r = arc.Center, arc.Radius
    return arc if all(abs((p - c).Length - r) < TOL for p in pts) else None

def _curve_through(pts, closed):
    """Edge through points in order: a line or an arc where they lie on one, a
    periodic spline for a closed edge, otherwise a spline."""
    if closed:
        bs = Part.BSplineCurve()
        bs.interpolate(pts[:-1], PeriodicFlag=True)
        return bs.toShape()
    if _collinear(pts):
        return Part.LineSegment(pts[0], pts[-1]).toShape()
    arc = _arc(pts)
    if arc:
        return arc.toShape()
    bs = Part.BSplineCurve()
    bs.interpolate(pts)
    return bs.toShape()

def _samples(edge, step):
    return edge.discretize(Number=max(8, int(math.ceil(edge.Length/step)) + 1))

def _face(wires):
    """Face from an outer wire and the wires of its holes."""
    return Part.makeFace(wires, "Part::FaceMakerBullseye").Faces[0]

def unroll(face, dev=None, step=1.0):
    """The face laid flat, exactly, holes and all, and its edges matched to the
    original ones as (original, flat) pairs. step is the spacing, in mm, of the
    points a curved edge is followed by."""
    dev = dev or development(face)
    edge_map = []

    def flat_wire(wire):
        edges = []
        for e in wire.Edges:
            raw = _samples(e, step)
            # the ends snapped to the edge's vertices: after booleans, the edges meeting
            # at a vertex may end a hair apart from it, within its tolerance, and a gap
            # mapped flat leaves the wire open; snapped, they map to the same point
            if not e.isClosed():
                raw[0] = min(e.Vertexes, key=lambda v: (v.Point - raw[0]).Length).Point
                raw[-1] = min(e.Vertexes, key=lambda v: (v.Point - raw[-1]).Length).Point
            pts = [dev.to_flat(p) for p in raw]
            fe = _curve_through(pts, e.isClosed())
            edges.append(fe)
            edge_map.append((e, fe))
        w = Part.Wire(Part.__sortEdges__(edges))
        if not w.isClosed():    # any hair's breadth gap left closed
            w.fixWire(None, 0.01)
        return w

    outer = flat_wire(face.OuterWire)
    holes = [flat_wire(w) for w in face.Wires if not w.isSame(face.OuterWire)]
    return _face([outer] + holes), edge_map

def unroll_shape(shape, step=1.0):
    """All faces of a shape laid flat together, as one face where they join; for a
    part made of several faces on one surface, split, say, along the surface's
    seam. Their u is kept continuous around the middle of them all. Returns the
    flat shape and the edge pairs."""
    faces = shape.Faces
    if len(faces) == 1:
        return unroll(faces[0], step=step)
    ref = faces[0].Surface
    if not all(_on_surface(f, ref) for f in faces[1:]):
        raise NotImplementedError("faces on different surfaces")
    dev = shape_development(shape)
    flats, edge_map = [], []
    for f in faces:
        flat, em = unroll(f, dev, step)
        flats.append(flat)
        edge_map += em
    return flats[0].fuse(flats[1:]).removeSplitter(), edge_map

def _fit_rigid(src, dst, reflect):
    """The turn and shift about Z, after mirroring y if reflect, best moving the flat
    points src onto dst, as a function on points, and the largest distance left."""
    s = [vec(p.x, -p.y) if reflect else p for p in src]
    cs, cd = sum(s, vec())*(1/len(s)), sum(dst, vec())*(1/len(dst))
    ang = math.atan2(sum(_cross2(a - cs, b - cd) for a, b in zip(s, dst)),
                     sum((a - cs).dot(b - cd) for a, b in zip(s, dst)))
    rot = FreeCAD.Rotation(vec(0, 0, 1), math.degrees(ang))
    shift = cd - rot.multVec(cs)

    def apply(p):
        return rot.multVec(vec(p.x, -p.y) if reflect else p) + shift

    def move(shape):
        shape = shape.mirror(vec(), vec(0, 1, 0)) if reflect else shape.copy()
        return shape.rotate(vec(), vec(0, 0, 1), math.degrees(ang)).translate(shift)

    return apply, move, max((apply(p) - d).Length for p, d in zip(src, dst))

def merge_flat(shape, close=0.05, deflection=0.01):
    """A flat shape in the XY plane made of pieces, a part laid flat from several
    surfaces, its tabs added, merged into its bare outline and holes, without the
    pieces' inner edges, so it can be cut as one. Each piece is redrawn as polygons
    within deflection of its edges, grown by close, the grown ones fused, and the
    result shrunk back by close: cracks between pieces narrower than 2·close close,
    and the outline is kept. Holes and slits must be wider than 2·close. Where
    merging fails, the pieces as polygons side by side, with a warning."""
    faces = shape.Faces
    if not faces:
        return shape
    # done on polygons, deflection close to the curves: booleans on long fitted
    # splines are slow and fragile, on straight segments fast and sure
    polys = [_polygonal(f, deflection) for f in faces]
    total = sum(p.Area for p in polys)

    def grown_together():
        # the 2D offset's collective mode: the grown pieces that overlap come out
        # merged, a union without a general fuse
        return _faces_of(Part.makeCompound(polys).makeOffset2D(close, join=2, intersection=True))

    def grown_and_fused():
        grown = [g for p in polys for g in _faces_of(p.makeOffset2D(close, join=2))]
        return (grown[0].fuse(grown[1:]).removeSplitter() if len(grown) > 1 else grown[0]).Faces

    for how in (grown_together, grown_and_fused):
        try:
            merged = [g for f in how() for g in _faces_of(f.makeOffset2D(-close, join=2))]
        except Exception as e:
            print(f"warning: merging flat pieces, {how.__name__} failed: {type(e).__name__}: {e}")
            continue
        area = sum(f.Area for f in merged)
        # the union can only be smaller than the pieces' total, by their overlaps
        if merged and 0.5*total < area < 1.01*total:
            return merged[0] if len(merged) == 1 else Part.makeCompound(merged)
        print(f"warning: merging flat pieces, {how.__name__} gave {area:.0f} mm² of {total:.0f}")
    print("warning: flat pieces not merged; kept apart")
    return Part.makeCompound(polys)

def _faces_of(shape):
    return shape.Faces or ([shape] if isinstance(shape, Part.Face) else [])

def _polygonal(face, deflection):
    """A flat face redrawn with straight segments, within deflection of its edges."""
    wires = []
    for w in [face.OuterWire] + [w for w in face.Wires if not w.isSame(face.OuterWire)]:
        pts = w.discretize(Deflection=deflection)
        if (pts[0] - pts[-1]).Length > 1e-9:
            pts.append(pts[0])
        wires.append(Part.makePolygon(pts))
    return _face(wires)

def fuse_checked(faces, fuzz):
    """The flat faces fused into one, checked: first as they are, then with fuzz, a
    tolerance for the two sides of a fold, each refitted on its own, lying a few
    hundredths of a mm apart. A fuse counts only if it keeps the faces' total area
    and extent; booleans on nearly matching edges can give a scrap instead. If
    none does, the faces as a compound, with a warning. Invalid faces are fixed
    first."""
    fixed = []
    for f in faces:
        if not f.isValid():
            f = f.copy()
            f.fix(1e-3, 1e-3, 1e-3)
            if not f.isValid():
                print("warning: a flat piece is invalid even after fixing")
        fixed.append(f)
    if len(fixed) == 1:
        return fixed[0]
    total = sum(f.Area for f in fixed)
    extent = Part.makeCompound(fixed).BoundBox.DiagonalLength
    for tolerance in (0.0, fuzz):
        try:
            fused = fixed[0].fuse(fixed[1:], tolerance).removeSplitter()
        except Exception:
            continue
        if abs(fused.Area - total) < 0.01*total and fused.BoundBox.DiagonalLength > 0.99*extent:
            return fused
    print("warning: the flat pieces didn't fuse into one; kept side by side")
    return Part.makeCompound(fixed)

def _centroid(shapes):
    """Area-weighted center of the faces of the shapes; a compound has no CenterOfMass."""
    faces = [f for s in shapes for f in s.Faces]
    total = sum(f.Area for f in faces)
    return sum((f.CenterOfMass*f.Area for f in faces), vec())*(1/total)

def unroll_composite(shape, step=1.0, samples=20, mapper=False, fuzz=0.05, report=False):
    """A part made of faces on several developable surfaces, joined along shared
    edges as folds, the cover with its folds and flaps say, laid flat as one.

    Its faces are grouped by surface and each group laid flat by its own
    development. The largest group stays where it's laid; each other group, in
    turn, is turned and shifted, mirrored where needed, to fit best along its
    shared edges onto a group already placed, lying on the far side of them. A
    straight fold fits exactly; a curved one only where the part can be folded
    from a flat sheet. Returns the flat part, the edge pairs, and for each group
    placed, its fold's misfit, the largest distance, in mm, between the two
    sides' flat images of the shared edges. Raises NotImplementedError where a
    surface can't be developed or a group shares no edge with the rest. With mapper,
    also the function mapping a point on the largest group's surface to the flat."""
    # groups: faces on one surface and joined to each other, by shared edges; faces
    # on one surface but apart, two flaps lying in one plane say, are groups apart
    faces = shape.Faces
    group_of = list(range(len(faces)))

    def find(i):
        while group_of[i] != i:
            group_of[i] = group_of[group_of[i]]
            i = group_of[i]
        return i

    for i, f in enumerate(faces):
        for j in range(i):
            g = faces[j]
            if find(i) != find(j) and type(f.Surface) is type(g.Surface) and _on_surface(f, g.Surface) \
                    and any(e.isSame(h) for e in f.Edges for h in g.Edges):
                group_of[find(i)] = find(j)
    by_root = {}
    for i, f in enumerate(faces):
        by_root.setdefault(find(i), []).append(f)
    groups = list(by_root.values())

    laid = []       # per group: its development, flat faces, edge pairs
    for g in groups:
        dev = shape_development(Part.makeCompound(g))
        flats, em = [], []
        for f in g:
            flat, pairs = unroll(f, dev, step)
            flats.append(flat)
            em += pairs
        laid.append((dev, flats, em))

    def touching(a, b):
        """Points along the edges of group a lying on group b's faces."""
        other = Part.makeCompound(groups[b])
        pts = []
        for f in groups[a]:
            for e in f.Edges:
                mid = e.valueAt((e.FirstParameter + e.LastParameter)/2)
                if other.distToShape(Part.Vertex(mid))[0] < 1e-3:
                    pts += e.discretize(Number=samples)
        return pts

    root = max(range(len(groups)), key=lambda i: sum(f.Area for f in groups[i]))
    place = {root: lambda p: laid[root][0].to_flat(p)}     # group: 3D point → final flat point
    flats = {root: laid[root][1]}
    misfits, joined = [], {}
    while len(place) < len(groups):
        progress = False
        for i in range(len(groups)):
            if i in place:
                continue
            for j in list(place):
                pts = touching(i, j)
                if len(pts) < 2:
                    continue
                dev = laid[i][0]
                src = [dev.to_flat(p) for p in pts]
                dst = [place[j](p) for p in pts]
                # the fold's line, between the two farthest apart of its points
                p0 = dst[0]
                p1 = max(dst, key=lambda d: (d - p0).Length)
                def side(c): return _cross2(p1 - p0, c - p0)
                there = side(_centroid(flats[j]))
                best = None
                for reflect in (False, True):
                    apply, move, err = _fit_rigid(src, dst, reflect)
                    moved = [move(f) for f in laid[i][1]]
                    far = side(_centroid(moved))*there < 0
                    key = (not far, err)
                    if best is None or key < best[0]:
                        best = (key, apply, moved, err)
                _, apply, moved, err = best
                place[i] = (lambda dev, apply: lambda p: apply(dev.to_flat(p)))(dev, apply)
                flats[i] = moved
                misfits.append((i, err))
                joined[i] = j
                progress = True
                break
        if not progress:
            raise NotImplementedError("faces sharing no edge with the rest")

    all_flats = [f for i in sorted(flats) for f in flats[i]]
    # merged into one outline, closing the cracks along the folds: their sides lie as
    # far apart as the folds' misfits, a little more drawn as polygons
    close = max(fuzz, 2*max((err for _, err in misfits), default=0))
    flat = merge_flat(Part.makeCompound(all_flats), close)
    if report:
        holes = sum(len(f.Wires) - 1 for f in flat.Faces)
        print(f"merged, closing cracks up to {2*close:.2f} mm: {len(flat.Faces)} face(s), {holes} hole(s)")
    edge_map = [pair for _, _, em in laid for pair in em]

    if report:
        err = dict(misfits)
        print(f"laid flat in {len(groups)} groups, by surface:")
        for i, g in enumerate(groups):
            how = "kept as laid" if i == root else f"joined to {joined[i]}, misfit {err[i]:.3f} mm"
            dev = laid[i][0]
            strips = f", strips off flat by up to {dev.nonplanarity:.2f} mm" \
                     + (f", {len(dev.crossings)} folding over" if dev.crossings else "") \
                     if isinstance(dev, RuledDev) else ""
            print(f"  {i}: {type(g[0].Surface).__name__}, {len(g)} face(s), "
                  f"{sum(f.Area for f in g):.0f} mm², {how}{strips}")
    if len(flat.Faces) > 1:
        print(f"warning: laid flat in {len(flat.Faces)} pieces, not one")
    if mapper:
        return flat, edge_map, misfits, place[root]
    return flat, edge_map, misfits

def _on_surface(face, surface, tol=1e-3):
    """Whether the face lies on the surface, judged by a point in the middle of it."""
    umin, umax, vmin, vmax = face.ParameterRange
    p = face.valueAt((umin + umax)/2, (vmin + vmax)/2)
    return (surface.value(*surface.parameter(p)) - p).Length < tol

def shape_development(shape):
    """The Development of the surface all the shape's faces lie on, one for them
    all: on a cone or cylinder u kept continuous around the middle of them all, on
    a ruled surface the strips laid over all of them. What unroll_shape lays them
    flat by, and so what wraps them back."""
    faces = shape.Faces
    if len(faces) == 1:
        return development(faces[0])
    mids = [(f.ParameterRange[0] + f.ParameterRange[1])/2 for f in faces]
    u0 = math.atan2(sum(math.sin(m) for m in mids), sum(math.cos(m) for m in mids))
    dev = development(faces[0], u0)
    if isinstance(dev, RuledDev):
        ranges = [f.ParameterRange for f in faces]
        dev = RuledDev(faces[0].Surface, (min(r[0] for r in ranges), max(r[1] for r in ranges)),
                       (min(r[2] for r in ranges), max(r[3] for r in ranges)))
    return dev

def wrap(flat, dev, step=1.0, depth=5.0):
    """A flat face in the XY plane put onto the development's surface: its outline
    drawn on the surface, its holes cut through square to it, depth to each side."""
    sfc = dev.surface

    def on_surface(wire):
        edges = []
        for e in wire.Edges:
            uv = []
            for p in _samples(e, step):
                if hasattr(dev, "params"):      # straight to the surface's parameters
                    uv.append(Vector2d(*dev.params(p.x, p.y)))
                else:
                    q, u = dev.to_surface(p.x, p.y)
                    uv.append(Vector2d(u, sfc.parameter(q)[1]))
            if e.isClosed() or not _collinear([vec(w.x, w.y) for w in uv]):
                seg = Part.Geom2d.BSplineCurve2d()
                seg.interpolate(uv)
            else:
                seg = Part.Geom2d.Line2dSegment(uv[0], uv[-1])
            edges.append(seg.toShape(sfc))
        return Part.Wire(Part.__sortEdges__(edges))

    def cutter(wire):
        """Solid around a wire on the surface, reaching depth to both sides of it."""
        sides = []
        for k in (-depth, depth):
            pts = []
            for e in wire.Edges:
                for p in _samples(e, step)[:-1]:
                    pts.append(p + sfc.normal(*sfc.parameter(p))*k)
            bs = Part.BSplineCurve()
            bs.interpolate(pts, PeriodicFlag=True)
            sides.append(Part.Wire(bs.toShape()))
        return Part.makeLoft(sides, True, True)

    face = Part.Face(sfc, on_surface(flat.OuterWire))
    holes = [cutter(on_surface(w)) for w in flat.Wires if not w.isSame(flat.OuterWire)]
    return max(face.cut(holes).Faces, key=lambda f: f.Area) if holes else face

def to_flat_point(dev, p):
    """Where a point on the surface lies on the flat sheet."""
    return dev.to_flat(p)

def to_3d_point(dev, x, y):
    """Where a point of the flat sheet lies on the surface."""
    return dev.to_surface(x, y)[0]

def check(original, flat, edge_map=None):
    """How far the flat shape is from what developing keeps: the relative difference
    of the areas, and the largest difference, in mm, of matched edges' lengths.
    Relative to the length it'd make the fitted short edges, a hole's say, look
    worse than they are."""
    da = abs(flat.Area - original.Area)/original.Area
    dl = max((abs(f.Length - e.Length) for e, f in edge_map or []), default=0.0)
    return da, dl
