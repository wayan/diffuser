"""A laser-cut graded flash baffle, in mm.

Its outline a rounded rectangle, a superellipse, with a sawtooth "sunburst" edge;
perforated with a hex grid of holes whose size grows from the middle to the edge,
so the open area rises smoothly from about f0 in the middle to the most the web
allows. Its size covers the flash window and the spread of the direct beam's core
over the baffle's distance from it.

The geometry is plain Python; shape() makes it a FreeCAD face, holes cut, in the XY
plane, its middle at the origin; svg() draws it as cutting paths.

    from diffuser.baffle import Baffle
    from diffuser.baffle_params import BaffleParams
    b = Baffle(BaffleParams(dist=35, offsetY=4))
    Part.show(b.shape())
"""

import math
from functools import cached_property

from diffuser.baffle_params import BaffleParams


class Baffle:
    def __init__(self, P=None):
        self.P = P or BaffleParams()
        P = self.P
        # its half-size: the flash window and the beam core's spread over the distance
        spread = P.dist*math.tan(math.radians(P.coreAngle))
        self.A, self.B = P.winW/2 + spread, P.winH/2 + spread

    def se_r(self, x, y):
        """The superellipse's "radius": 0 in the middle, 1 on the nominal outline."""
        n = self.P.n
        return (abs(x/self.A)**n + abs(y/self.B)**n)**(1/n)

    @cached_property
    def _outline(self):
        """The toothed outline, its points counterclockwise, and the teeth's count: the
        superellipse resampled at even arc length, the sawtooth pushed in along the
        normal, a whole number of teeth so it closes seamlessly."""
        P, A, B, n = self.P, self.A, self.B, self.P.n
        N = 20000
        raw = []
        for i in range(N):
            t = 2*math.pi*i/N
            c, s = math.cos(t), math.sin(t)
            raw.append((A*math.copysign(abs(c)**(2/n), c), B*math.copysign(abs(s)**(2/n), s)))
        cum = [0.0]
        for i in range(N):
            cum.append(cum[-1] + math.dist(raw[i], raw[(i + 1) % N]))
        perim = cum[-1]
        teeth = max(1, round(perim/P.toothPitch))
        M = teeth*40
        pts, k = [], 0
        for i in range(M):
            target = perim*i/M
            while cum[k + 1] < target:
                k += 1
            w = (target - cum[k])/(cum[k + 1] - cum[k])
            (x0, y0), (x1, y1) = raw[k], raw[(k + 1) % N]
            pts.append((x0 + w*(x1 - x0), y0 + w*(y1 - y0)))
        outline = []
        for i in range(M):
            (x0, y0), (x2, y2) = pts[i - 1], pts[(i + 1) % M]
            L = math.hypot(x2 - x0, y2 - y0)
            nx, ny = (y2 - y0)/L, -(x2 - x0)/L      # outward normal, counterclockwise
            tri = 1 - abs(2*((i/40) % 1.0) - 1)     # 0 at a tooth's tip, 1 at a valley
            x, y = pts[i]
            outline.append((x - nx*P.toothDepth*tri, y - ny*P.toothDepth*tri))
        return outline, teeth

    @property
    def outline(self):
        """The toothed outline's points, counterclockwise."""
        return self._outline[0]

    @property
    def teeth(self):
        return self._outline[1]

    def inside(self, x, y):
        """Whether the point is inside the toothed outline, even-odd."""
        c, out = False, self.outline
        for i in range(len(out)):
            (x1, y1), (x2, y2) = out[i - 1], out[i]
            if (y1 > y) != (y2 > y) and x < x1 + (y - y1)*(x2 - x1)/(y2 - y1):
                c = not c
        return c

    def edge_dist(self, x, y):
        return min(math.hypot(x - px, y - py) for px, py in self.outline)

    @property
    def hex_fill(self):
        """A hole's open fraction of its grid cell, for its size the pitch: its diameter,
        or for hexagons its size across the flats."""
        return 1.0 if self.P.hexHoles else math.pi/(2*math.sqrt(3))

    @property
    def f_max(self):
        """The open fraction at most, the holes as big as the web allows."""
        P = self.P
        return self.hex_fill*((P.pitch - P.web)/P.pitch)**2

    @cached_property
    def holes(self):
        """The holes, (x, y, size), on a hex grid, their size from the open fraction there:
        smallest near the beam's axis, f0, growing to f_max round the teeth's valleys;
        shrunk where they crowd the edge. Where a hole would be smaller than minHole, the
        smallest a hole can open, minHole holes on only some of the grid's sites, as many
        as the open fraction asks, chosen by error diffusion, the sites taken row by row,
        what one leaves over, open too much or too little, passed on to its neighbor on
        the right and the two in the next row: so the open fraction goes smoothly down to
        nothing, not in a step at minHole, the grid kept, so the web too."""
        P, A, B = self.P, self.A, self.B
        R_K = 1/math.sqrt(3) if P.hexHoles else 0.5     # the outer radius per unit size
        d_max = P.pitch - P.web
        r_full = 1 - P.toothDepth/min(A, B)
        f_min = self.hex_fill*(P.minHole/P.pitch)**2    # the open fraction of minHole holes on every site
        holes, carry = [], {}
        row_h = P.pitch*math.sqrt(3)/2
        for j in range(-math.ceil(B/row_h), math.ceil(B/row_h) + 1):
            y = j*row_h
            xoff = P.pitch/2 if j % 2 else 0.0
            # the next row's two sites below this row's site i: its index i - 1 and i on an
            # even row, i and i + 1 on an odd one, the rows shifted half a pitch
            below = (-1, 0) if j % 2 == 0 else (0, 1)
            for i in range(-math.ceil(A/P.pitch) - 1, math.ceil(A/P.pitch) + 1):
                x = i*P.pitch + xoff
                if self.se_r(x, y) > 1 or not self.inside(x, y):
                    continue
                u = min(1.0, self.se_r(x - P.offsetX, y - P.offsetY)/r_full)
                f = P.f0 + (self.f_max - P.f0)*u**P.gamma
                D = min(P.pitch*math.sqrt(f/self.hex_fill), d_max)
                if D < P.minHole:
                    # too small to cut: a minHole hole here or not, as the open fraction
                    # asks, with what the sites before left over
                    want = f/f_min + carry.pop((j, i), 0.0)
                    put = want >= 0.5
                    left = want - (1.0 if put else 0.0)
                    carry[(j, i + 1)] = carry.get((j, i + 1), 0.0) + left*7/16
                    for di in below:
                        carry[(j + 1, i + di)] = carry.get((j + 1, i + di), 0.0) + left*4.5/16
                    if not put:
                        continue
                    D = P.minHole
                D = min(D, (self.edge_dist(x, y) - P.web)/R_K)
                if D >= P.minHole:
                    holes.append((x, y, D))
        return holes

    def hole_points(self, x, y, D):
        """A hexagonal hole's corners, pointy top, its flats facing its six neighbors."""
        R = D/math.sqrt(3)
        return [(x + R*math.cos(math.radians(90 + 60*k)), y + R*math.sin(math.radians(90 + 60*k)))
                for k in range(6)]

    def shape(self):
        """The baffle as a FreeCAD face in the XY plane, its middle at the origin, the
        holes cut: round ones circles, hexagonal ones hexagons."""
        import FreeCAD, Part
        V = FreeCAD.Vector
        out = [V(x, y, 0) for x, y in self.outline]
        wires = [Part.makePolygon(out + out[:1])]
        for x, y, D in self.holes:
            if self.P.hexHoles:
                pts = [V(px, py, 0) for px, py in self.hole_points(x, y, D)]
                wires.append(Part.makePolygon(pts + pts[:1]))
            else:
                wires.append(Part.Wire(Part.makeCircle(D/2, V(x, y, 0), V(0, 0, 1))))
        return Part.Face(wires)

    def summary(self):
        P = self.P
        return (f"baffle {2*self.A:.1f} × {2*self.B:.1f} mm at {P.dist} mm, {len(self.holes)} holes, "
                f"open {P.f0:.0%} → {self.f_max:.0%}, {self.teeth} teeth")

    def svg(self):
        """The baffle as SVG, its outline and holes as cutting paths, red, 0.1 mm."""
        P, A, B, m = self.P, self.A, self.B, self.P.margin
        W, H = 2*A + 2*m, 2*B + 2*m
        st = 'fill="none" stroke="#ff0000" stroke-width="0.1"'
        out = [
            f'<svg xmlns="http://www.w3.org/2000/svg" width="{W:.2f}mm" height="{H:.2f}mm" '
            f'viewBox="{-A - m:.3f} {-B - m:.3f} {W:.3f} {H:.3f}">',
            f"<!-- {self.summary()} -->",
            f'<path {st} d="M' + " L".join(f"{x:.3f},{y:.3f}" for x, y in self.outline) + ' Z"/>',
        ]
        for x, y, D in self.holes:
            if P.hexHoles:
                v = " ".join(f"{px:.3f},{py:.3f}" for px, py in self.hole_points(x, y, D))
                out.append(f'<polygon {st} points="{v}"/>')
            else:
                out.append(f'<circle {st} cx="{x:.3f}" cy="{y:.3f}" r="{D/2:.3f}"/>')
        out.append("</svg>")
        return "\n".join(out)
