"""The lens's view as a frustum: the pyramid of what the camera sees, which a
diffuser in front of the lens must stay out of.

It's held as its tip, on the lens's axis, the Y axis, and its horizontal and
vertical half-angles: the view is the four side planes through the tip, right,
left, top and bottom, the chip's width along X, its height along Z. Two margins
keep things safely outside it: an angle, turning each plane outward about the
tip, for framing tolerance, and an offset, moving each plane outward, for an
uncertain tip, which matters most near the lens.

    view = ViewFrustum.measured((50, 74, 55), (150, 218, 163), lens_front_y=0)
    view = ViewFrustum.from_lens(17.3, 13.0, 12, tip_behind=35)
    view.inside(p, margin_angle=1.5, margin_offset=2)
    Part.show(view.solid(0, 300, 1.5, 2))
"""

import math
from dataclasses import dataclass

import FreeCAD, Part

def vec(x=0, y=0, z=0):
    return FreeCAD.Vector(x, y, z)

@dataclass
class ViewFrustum:
    tip: FreeCAD.Vector     # where the view's planes meet, the lens's entrance pupil
    half_h: float           # half the horizontal angle of view, radians, across X
    half_v: float           # half the vertical one, across Z

    @classmethod
    def from_lens(cls, sensor_width, sensor_height, focal, tip_behind, lens_front_y=0):
        """From the chip's size and the lens's focal length, focused at infinity, its
        widest; the tip tip_behind the lens's front, which lies at lens_front_y. A
        real wide lens's tip, its entrance pupil, often isn't where a thin lens's
        would be: measured is the surer way."""
        return cls(vec(0, lens_front_y - tip_behind, 0),
                   math.atan(sensor_width/2/focal), math.atan(sensor_height/2/focal))

    @classmethod
    def measured(cls, near, far, lens_front_y=0):
        """From what the camera sees at two distances in front of the lens's front:
        near and far as (distance, visible width, visible height). The visible size
        grows linearly with the distance, w = 2·tan(half)·(d + tip_behind), so two
        readings give both the half-angle and how far behind the front the tip is;
        width and height each give the tip, the two averaged."""
        (d1, w1, h1), (d2, w2, h2) = near, far
        tan_h, tan_v = (w2 - w1)/(2*(d2 - d1)), (h2 - h1)/(2*(d2 - d1))
        behind_h, behind_v = w1/(2*tan_h) - d1, h1/(2*tan_v) - d1
        if abs(behind_h - behind_v) > 2:
            print(f"warning: the view's tip from its width and its height differ by "
                  f"{abs(behind_h - behind_v):.1f} mm; averaged")
        return cls(vec(0, lens_front_y - (behind_h + behind_v)/2, 0), math.atan(tan_h), math.atan(tan_v))

    def _from(self, y_near):
        """Where a solid or line starting at y_near may start: not behind the tip, where
        the view's rectangle would turn inside out."""
        return max(y_near, self.tip.y + 0.01)

    @property
    def angles(self):
        """The full horizontal and vertical angles of view, in degrees."""
        return 2*math.degrees(self.half_h), 2*math.degrees(self.half_v)

    def planes(self, margin_angle=0, margin_offset=0):
        """The four side planes, right, left, top and bottom, as (point, outward unit
        normal): turned outward by margin_angle degrees about the tip, moved outward
        by margin_offset mm. A point is inside the view where it's behind all four."""
        h = self.half_h + math.radians(margin_angle)
        v = self.half_v + math.radians(margin_angle)
        normals = [vec(math.cos(h), -math.sin(h), 0), vec(-math.cos(h), -math.sin(h), 0),
                   vec(0, -math.sin(v), math.cos(v)), vec(0, -math.sin(v), -math.cos(v))]
        return [(self.tip + n*margin_offset, n) for n in normals]

    def clearance(self, p, margin_angle=0, margin_offset=0):
        """How far, in mm, the point is outside the view, by its nearest side plane;
        negative inside. Points behind the tip count as outside."""
        if p.y <= self.tip.y:
            return float("inf")
        return max((p - q).dot(n) for q, n in self.planes(margin_angle, margin_offset))

    def inside(self, p, margin_angle=0, margin_offset=0):
        return self.clearance(p, margin_angle, margin_offset) < 0

    def rectangle_at(self, y, margin_angle=0, margin_offset=0):
        """The corners of what's seen in the plane at y, counterclockwise from top
        right, seen from the front: where the side planes cross it."""
        h = self.half_h + math.radians(margin_angle)
        v = self.half_v + math.radians(margin_angle)
        d = y - self.tip.y
        # a side plane at distance d ahead: x·cos h - d·sin h = margin_offset
        x = (margin_offset + d*math.sin(h))/math.cos(h)
        z = (margin_offset + d*math.sin(v))/math.cos(v)
        return [vec(sx*x, y, sz*z) for sx, sz in ((1, 1), (-1, 1), (-1, -1), (1, -1))]

    def solid(self, y_near, y_far, margin_angle=0, margin_offset=0):
        """The view between the planes at y_near and y_far, with its margins, as a
        solid: the rectangles there joined, flat-sided, as the planes are."""
        near = self.rectangle_at(self._from(y_near), margin_angle, margin_offset)
        far = self.rectangle_at(y_far, margin_angle, margin_offset)
        faces = [Part.Face(Part.makePolygon(near + near[:1])),
                 Part.Face(Part.makePolygon(far + far[:1]))]
        for i in range(4):
            j = (i + 1) % 4
            faces.append(Part.Face(Part.makePolygon([near[i], near[j], far[j], far[i], near[i]])))
        return Part.Solid(Part.Shell(faces))

    def inside_rounded(self, p, margin_angle=0, margin_offset=0, rounding=0):
        """Whether the point lies inside the view with its margins, its rectangle rounded
        as rounded_outline."""
        if p.y <= self.tip.y:
            return False
        c = self.rectangle_at(p.y, margin_angle, margin_offset)[0]
        x0, z0 = c.x, c.z
        r = (p.y - self.tip.y)*math.tan(math.radians(rounding))
        x, z = abs(p.x), abs(p.z)
        return (x <= x0 + r and z <= z0) or (x <= x0 and z <= z0 + r) or \
               (x - x0)**2 + (z - z0)**2 <= r*r

    def rounded_outline(self, y, margin_angle=0, margin_offset=0, rounding=0, segments=16):
        """The view's rectangle at y, with its margins, rounded: its sides moved out by
        r, the distance from the tip times tan(rounding degrees), and its corners
        arcs of radius r around the rectangle's corners; so it holds the whole
        rectangle and its outline is smooth. Points counterclockwise from the top of
        the right side, seen from the front, each corner arc in segments pieces."""
        x0, _, z0 = (lambda c: (c.x, c.y, c.z))(self.rectangle_at(y, margin_angle, margin_offset)[0])
        r = (y - self.tip.y)*math.tan(math.radians(rounding))
        pts = []
        for k, (sx, sz) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
            start = 90*k
            for i in range(segments + 1):
                a = math.radians(start + 90*i/segments)
                pts.append(vec(sx*x0 + r*math.cos(a), y, sz*z0 + r*math.sin(a)))
        if r < 1e-9:    # no rounding: the bare rectangle, each corner once
            pts = pts[::segments + 1]
        return pts

    def rounded_solid(self, y_near, y_far, margin_angle=0, margin_offset=0, rounding=0, segments=16):
        """The view between y_near and y_far, with its margins, its rectangle rounded as
        rounded_outline: a cutter holding the whole view whose edge on a surface
        comes out smooth, without the bare view's sharp corners."""
        near = self.rounded_outline(self._from(y_near), margin_angle, margin_offset, rounding, segments)
        far = self.rounded_outline(y_far, margin_angle, margin_offset, rounding, segments)
        return Part.makeLoft([Part.makePolygon(near + near[:1]), Part.makePolygon(far + far[:1])],
                             True, True)

    def sides(self, y_near, y_far, margin_angle=0, margin_offset=0):
        """The view's four side faces between y_near and y_far, open at both ends, for
        showing: from its tip, give y_near at or behind the tip."""
        near = self.rectangle_at(self._from(y_near), margin_angle, margin_offset)
        far = self.rectangle_at(y_far, margin_angle, margin_offset)
        return Part.makeCompound([Part.Face(Part.makePolygon([near[i], near[(i + 1) % 4], far[(i + 1) % 4],
                                                              far[i], near[i]]))
                                  for i in range(4)])

    def corner_lines(self, y_far, margin_angle=0, margin_offset=0):
        """The view's four corner edges, where neighboring side planes meet, from the
        lens's front plane, y = 0, to y_far."""
        near = self.rectangle_at(self._from(0), margin_angle, margin_offset)
        far = self.rectangle_at(y_far, margin_angle, margin_offset)
        return [Part.makeLine(a, b) for a, b in zip(near, far)]
