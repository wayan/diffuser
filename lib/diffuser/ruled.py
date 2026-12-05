"""A ruled surface between two curves, as developable as the curves allow.

The curves are given as points in order, front and back. Its rulings, the straight
lines joining them, are found by least twist: of all the ways to pair the points
going along both curves, never going back, so the rulings never cross, the one in
which the surface turns least along its rulings, the angle between its tangent
planes at each ruling's two ends; zero where it's developable. Holding one point
while the other curve goes on makes a fan, a cone.

From the rulings it gives the surface in place, smooth: the fans true cones, ruled
lofts from their held point, the stretches between them ruled faces; and laid flat:
triangle after triangle along the rulings, every edge keeping its length, and the
mapping between the flat and the surface in place.

    strip = RuledStrip(front_points, back_points)
    strip.path, strip.off_flat      # the rulings, how far off flat it is, mm
    Part.makeCompound(strip.faces())
    F2, B2 = strip.flat             # the curves' points laid flat
    strip.to_3d(p)                  # a flat point on the surface in place
"""

import math
from functools import cached_property

import FreeCAD, Part

def vec(x=0, y=0, z=0):
    return FreeCAD.Vector(x, y, z)

def directions(pts):
    """Each point's direction along the polyline, from its neighbors."""
    return [(pts[min(i + 1, len(pts) - 1)] - pts[max(i - 1, 0)]) for i in range(len(pts))]

def barycentric(p, a, b, c):
    """p's barycentric coordinates in the triangle a, b, c, p taken into its plane;
    and p's distance from that plane."""
    v0, v1, v2 = b - a, c - a, p - a
    d00, d01, d11 = v0.dot(v0), v0.dot(v1), v1.dot(v1)
    d20, d21 = v2.dot(v0), v2.dot(v1)
    den = d00*d11 - d01*d01
    v = (d11*d20 - d01*d21)/den
    w = (d00*d21 - d01*d20)/den
    n = v0.cross(v1)
    return (1 - v - w, v, w), abs(v2.dot(n))/n.Length


class RuledStrip:
    """A ruled surface between the points front and back, see the module. fan_min:
    how many steps one curve must go on while the other holds a point for the
    surface to be a cone there."""

    def __init__(self, front, back, fan_min=3):
        self.front, self.back = list(front), list(back)
        self.fan_min = fan_min

    # ── the rulings ──────────────────────────────────────────────────────────────

    @staticmethod
    def least_twist_path(pf, tf, pb, tb):
        """A developable ruled surface's rulings between two curves, given by their
        points pf, pb and directions there tf, tb, in order: a path from both starts
        to both ends, each step on along one curve or both, so its rulings never
        cross; of all such paths, the one whose rulings twist least in all. As
        (front index, back index) pairs."""
        nf, nb = len(pf) - 1, len(pb) - 1

        def twist(i, j):
            r = pb[j] - pf[i]
            a, c = tf[i].cross(r), tb[j].cross(r)
            if a.Length < 1e-9 or c.Length < 1e-9:
                return 0.0
            return math.degrees(math.acos(min(1.0, abs(a.dot(c))/(a.Length*c.Length))))

        # cost[i][j]: the least twist in all of a path from (0, 0) to ruling (i, j)
        inf = float("inf")
        cost = [[inf]*(nb + 1) for _ in range(nf + 1)]
        step = [[None]*(nb + 1) for _ in range(nf + 1)]
        for i in range(nf + 1):
            for j in range(nb + 1):
                t = twist(i, j)
                if i == 0 and j == 0:
                    cost[0][0] = t
                    continue
                best, came = inf, None
                for di, dj in ((1, 1), (1, 0), (0, 1)):
                    if i >= di and j >= dj and cost[i - di][j - dj] < best:
                        best, came = cost[i - di][j - dj], (i - di, j - dj)
                cost[i][j], step[i][j] = best + t, came
        path, ij = [], (nf, nb)
        while ij:
            path.append(ij)
            ij = step[ij[0]][ij[1]]
        path.reverse()
        return path

    @cached_property
    def raw_path(self):
        """The rulings by least twist, as least_twist_path found them, a step along one
        curve or both."""
        pf, pb = self.front, self.back
        return self.least_twist_path(pf, directions(pf), pb, directions(pb))

    @cached_property
    def runs(self):
        """raw_path in runs of like steps, as (kind, first ruling's index, last one's):
        "both" steps along both curves, a stretch where both points go on, one
        developable surface; "back" the back curve on one point while the front goes
        on, a fan; "front" the other way round, a fan. Each run one face, however
        short."""
        path, out = self.raw_path, []
        for k, ((i, j), (i1, j1)) in enumerate(zip(path, path[1:])):
            kind = "both" if i1 != i and j1 != j else "back" if i1 != i else "front"
            if out and out[-1][0] == kind:
                out[-1] = (kind, out[-1][1], k + 1)
            else:
                out.append((kind, k, k + 1))
        return out

    @cached_property
    def _paths(self):
        """The rulings by least twist, each step along one curve only, a step along both
        split in two, the front first; and how far, in mm, the quads of the steps
        along both were off flat, at most."""
        pf, pb = self.front, self.back
        path = self.raw_path
        out, off = path[:1], 0.0
        for i, j in path[1:]:
            i0, j0 = out[-1]
            if i != i0 and j != j0:
                n = (pb[j0] - pf[i0]).cross(pf[i] - pf[i0])
                if n.Length > 1e-12:
                    off = max(off, abs((pb[j] - pf[i0]).dot(n.normalize())))
                out.append((i, j0))
            out.append((i, j))
        return out, off

    @property
    def path(self):
        """The rulings, (front index, back index) pairs, each step along one curve only."""
        return self._paths[0]

    @property
    def off_flat(self):
        """How far, in mm, the surface's quads are off flat, at most: 0 developable."""
        return self._paths[1]

    @cached_property
    def segments(self):
        """The surface's patches along path, as (kind, first ruling's index, last one's):
        "back" a fan, the back curve on one point while the front goes on fan_min
        steps or more, "front" the other way round, "ruled" a stretch between fans.
        Neighbors share their boundary ruling."""
        path = self.path
        segments, k, start = [], 0, 0
        while k < len(path) - 1:
            i, j = path[k]
            m = k                               # the front going on, the back on one point
            while m + 1 < len(path) and path[m + 1][1] == j:
                m += 1
            fan = ("back", m) if path[m][0] - i >= self.fan_min else None
            if fan is None:
                m = k                           # the back going on, the front on one point
                while m + 1 < len(path) and path[m + 1][0] == i:
                    m += 1
                fan = ("front", m) if path[m][1] - j >= self.fan_min else None
            if fan is None:
                k += 1
                continue
            which, m = fan
            if k > start:
                segments.append(("ruled", start, k))
            segments.append((which, k, m))
            k = start = m
        if start < len(path) - 1:
            segments.append(("ruled", start, len(path) - 1))
        return segments

    # ── the surface in place ─────────────────────────────────────────────────────

    def faces(self):
        """The surface in place, smooth, a few faces: each fan a true cone, lofted ruled
        from its held point to the other curve's stretch; each stretch between fans
        one ruled face through the rulings whose ends both moved on since the last
        kept, so neither curve is drawn through a point twice, both with the same
        parameters, so each ruling joins its own ends."""
        pf, pb, path = self.front, self.back, self.path

        def curve(pts, ts=None):
            if len(pts) == 2:
                return Part.makeLine(pts[0], pts[1])
            bs = Part.BSplineCurve()
            if ts is None:
                bs.interpolate(pts)
            else:
                bs.interpolate(Points=pts, Parameters=ts)
            return bs.toShape()

        def cone(apex, base):
            """A cone from the point apex to the curve through base, a ruled loft."""
            return Part.makeLoft([Part.Vertex(apex), Part.Wire([curve(base)])], False, True).Faces

        def ruled(nodes):
            """One ruled face through the rulings of nodes whose ends both moved on."""
            kept = [nodes[0]]
            for i, j in nodes[1:]:
                if i > kept[-1][0] and j > kept[-1][1]:
                    kept.append((i, j))
            if kept[-1] != nodes[-1]:
                if len(kept) > 1:
                    kept.pop()
                kept.append(nodes[-1])
            while len(kept) > 2 and not (kept[-1][0] > kept[-2][0] and kept[-1][1] > kept[-2][1]):
                kept.pop(-2)
            (i0, j0), (i1, j1) = kept[0], kept[-1]
            if i0 == i1:                        # a stall too short to be a fan: still a cone
                return cone(pf[i0], [pb[j] for j in range(j0, j1 + 1)])
            if j0 == j1:
                return cone(pb[j0], [pf[i] for i in range(i0, i1 + 1)])
            F, B = [pf[i] for i, _ in kept], [pb[j] for _, j in kept]
            run = [0.0]
            for k in range(1, len(kept)):
                run.append(run[-1] + ((F[k] - F[k - 1]).Length + (B[k] - B[k - 1]).Length)/2)
            ts = [r/run[-1] for r in run]
            return Part.makeRuledSurface(curve(F, ts), curve(B, ts)).Faces

        faces = []
        for kind, k0, k1 in self.segments:
            (i, j), (i1, j1) = path[k0], path[k1]
            if kind == "ruled":
                faces += ruled(path[k0:k1 + 1])
            elif kind == "back":
                faces += cone(pb[j], [pf[a] for a in range(i, i1 + 1)])
            else:
                faces += cone(pf[i], [pb[b] for b in range(j, j1 + 1)])
        return faces

    # ── laid flat ────────────────────────────────────────────────────────────────

    @staticmethod
    def lay(A, B, dA, dB, away):
        """The point dA from A and dB from B, in the XY plane, on the side of AB away
        from the point away, or either where it's None."""
        L = (B - A).Length
        e = (B - A)*(1/L)
        along = (dA*dA - dB*dB + L*L)/(2*L)
        h = math.sqrt(max(0.0, dA*dA - along*along))
        nrm = vec(-e.y, e.x, 0)
        if away is not None and nrm.dot(away - A) > 0:
            nrm = -nrm
        return A + e*along + nrm*h

    @classmethod
    def lay_path(cls, pf, pb, path):
        """A ruled surface's rulings, path of (front index, back index) pairs between
        the points pf and pb, each step along one only, laid flat in the XY plane,
        every edge keeping its length: from a ruling in the middle, long enough to
        lay against, on to both ends, each new point against the ruling it steps on
        from. As the flat front and back points."""
        F2, B2 = [None]*len(pf), [None]*len(pb)
        m = len(path)//2
        while (pf[path[m][0]] - pb[path[m][1]]).Length < 1e-6:
            m += 1
        i, j = path[m]
        F2[i], B2[j] = vec(0, 0, 0), vec(0, (pf[i] - pb[j]).Length, 0)

        def step(k, k1, away):
            """Lay the point ruling k1 has and ruling k hasn't, against ruling k; return it."""
            (i, j), (i1, j1) = path[k], path[k1]
            if i1 != i:
                F2[i1] = cls.lay(F2[i], B2[j], (pf[i1] - pf[i]).Length, (pf[i1] - pb[j]).Length, away)
                return F2[i1]
            B2[j1] = cls.lay(F2[i], B2[j], (pb[j1] - pf[i]).Length, (pb[j1] - pb[j]).Length, away)
            return B2[j1]

        first = None
        behind = None
        for k in range(m, len(path) - 1):           # on to the end
            new = step(k, k + 1, behind)
            # what's left behind: the point ruling k had and k + 1 hasn't
            (i, j), (i1, j1) = path[k], path[k + 1]
            behind = F2[i] if i1 != i else B2[j]
            if first is None:
                first = new
        behind = first
        for k in range(m, 0, -1):                   # back to the start
            new = step(k, k - 1, behind)
            (i, j), (i1, j1) = path[k], path[k - 1]
            behind = F2[i] if i1 != i else B2[j]
        return F2, B2

    @cached_property
    def flat(self):
        """The front and back points laid flat, see lay_path."""
        return self.lay_path(self.front, self.back, self.path)

    @cached_property
    def triangles(self):
        """The surface's triangles along path, in place and laid flat, corner for corner:
        (in place, laid flat)."""
        pf, pb = self.front, self.back
        F2, B2 = self.flat
        tris3d, tris2d = [], []
        for (i, j), (i1, j1) in zip(self.path, self.path[1:]):
            if i1 != i:
                tris3d.append((pf[i], pb[j], pf[i1]))
                tris2d.append((F2[i], B2[j], F2[i1]))
            else:
                tris3d.append((pf[i], pb[j], pb[j1]))
                tris2d.append((F2[i], B2[j], B2[j1]))
        return tris3d, tris2d

    @staticmethod
    def map_point(p, src, dst):
        """The point p, given on the triangles src, on the triangles dst, corner for
        corner; see TriangleLocator."""
        return map_point(p, src, dst)

    def to_3d(self, p):
        """A point laid flat, on the surface in place."""
        tris3d, tris2d = self.triangles
        return self.map_point(p, tris2d, tris3d)

    def to_flat(self, p):
        """A point on the surface in place, laid flat."""
        tris3d, tris2d = self.triangles
        return self.map_point(p, tris3d, tris2d)


class TriangleLocator:
    """Finding which of a strip's triangles a point lies in, and mapping it to the same
    triangles elsewhere, corner for corner: from the triangles in place to them laid
    flat, or back. The triangles must be in the strip's order, each (its ruling's
    front end, its back end, the next ruling's new point): each starts from the
    ruling the one before ended at, and its third corner lies ahead of it.

    The rulings don't cross, so going along the strip whether a point lies ahead of
    ruling k changes once: bisecting finds the rulings round it in about log2 of the
    triangles' count steps, the triangle between them. Points in a row, along a cut
    or an outline, mostly lie in the triangle the last one did or a neighbor: those
    are tried first. Points past the strip's curves land between the right rulings
    too, their nearest triangle, extended linearly."""

    def __init__(self, src, dst):
        self.src, self.dst = src, dst
        # each triangle's normal, the way its third corner lies ahead of its ruling;
        # too thin ones take a neighbor's
        normals = [(s[1] - s[0]).cross(s[2] - s[0]) for s in src]
        good = [k for k, n in enumerate(normals) if n.Length > 1e-12]
        self.normals = [n if n.Length > 1e-12 else normals[min(good, key=lambda g: abs(g - k))]
                        for k, n in enumerate(normals)] if good else normals
        self.last = 0

    def ahead(self, k, p):
        """Whether p lies ahead of triangle k's ruling, its first two corners."""
        a, b, _ = self.src[k]
        return (b - a).cross(p - a).dot(self.normals[k]) >= 0

    def score(self, k, p):
        """How well triangle k holds p: its smallest barycentric coordinate, scaled to the
        triangle's size, less p's distance from its plane; positive inside it."""
        s = self.src[k]
        if (s[1] - s[0]).cross(s[2] - s[0]).Length < 1e-9:     # too thin to hold anything
            return float("-inf"), None
        bary, dist = barycentric(p, *s)
        return min(bary)*((s[1] - s[0]).Length + (s[2] - s[0]).Length) - dist, bary

    def find(self, p):
        """The index of the triangle p lies in, or is nearest, and p's barycentric
        coordinates in it."""
        n = len(self.src)
        # the last one found and its neighbors first: mostly enough, along a row of points
        for k in (self.last, self.last + 1, self.last - 1):
            if 0 <= k < n:
                sc, bary = self.score(k, p)
                if bary is not None and min(bary) >= -1e-9 and sc > -1.0:
                    self.last = k
                    return k, bary
        # else bisect: the last triangle whose ruling p lies ahead of
        lo, hi = 0, n - 1
        while lo < hi:
            mid = (lo + hi + 1)//2
            if self.ahead(mid, p):
                lo = mid
            else:
                hi = mid - 1
        # it, or a neighbor where the side test is unsure, near a fan's point
        k, (_, bary) = max(((k, self.score(k, p)) for k in range(max(0, lo - 1), min(n, lo + 2))),
                           key=lambda kb: kb[1][0])
        self.last = k
        return k, bary

    def map(self, p):
        """The point p, on the triangles src, on the triangles dst, by its barycentric
        coordinates in the triangle it lies in or is nearest."""
        k, (k0, k1, k2) = self.find(p)
        d = self.dst[k]
        return d[0]*k0 + d[1]*k1 + d[2]*k2

# a locator for each pair of triangle lists mapped between, kept with them
_locators = {}

def map_point(p, src, dst):
    """The point p, on the triangles src, on the triangles dst, corner for corner; see
    TriangleLocator. Its locator is made once for the pair and kept."""
    key = (id(src), id(dst))
    if key not in _locators or _locators[key][0] is not src or _locators[key][1] is not dst:
        _locators[key] = (src, dst, TriangleLocator(src, dst))
    return _locators[key][2].map(p)
