"""Export of flat parts to SVG or PDF, as cutting paths for a laser cutter.

Each wire of the parts becomes one path: lines as lines, circular arcs as arcs
(Bezier curves in PDF), anything else, splines and ellipses, followed by short
lines. Paths are stroked only, a hairline in one color, with no fill and no
border round the drawing. The drawing is the area size, in mm, with its lower
left corner at origin; by default the shapes' bounding box. Both formats keep
the true size: SVG in mm, PDF in points.

    from diffuser.cutfile import export_svg, export_pdf
    export_svg([p.shape for p in placed], "nested.svg", size=(610, 1200))
    export_pdf([p.shape for p in placed], "nested.pdf", size=(610, 1200))
"""

import math

import Part

HAIRLINE = 0.01     # mm, the stroke width laser cutter software takes for a cut line
PDF_HAIRLINE = 0.001    # mm, the same in PDFs, thinner: 0.0028 pt
PT = 72/25.4        # PDF points per mm

def _paths(shapes, deflection):
    """The shapes' wires, and loose edges, as paths: lists of segments ("M", p),
    ("L", p), ("A", edge, start, end) for a circular arc or circle, and ("Z",)."""
    paths = []
    for shape in shapes:
        in_wires = set()
        for wire in shape.Wires:
            paths.append(_wire_path(wire, deflection))
            in_wires.update(e.hashCode() for e in wire.Edges)
        for e in shape.Edges:       # loose edges, in no wire
            if e.hashCode() not in in_wires:
                paths.append(_wire_path(Part.Wire([e]), deflection))
    return paths

def _wire_path(wire, deflection):
    """A wire's edges followed in order from vertex to vertex."""
    edges = wire.OrderedEdges
    verts = [v.Point for v in wire.OrderedVertexes]
    if wire.isClosed() and len(verts) == len(edges):
        verts.append(verts[0])
    path = [("M", verts[0])]
    for e, start, end in zip(edges, verts, verts[1:]):
        c = e.Curve
        if isinstance(c, (Part.Line, Part.LineSegment)):
            path.append(("L", end))
        elif isinstance(c, Part.Circle):
            path.append(("A", e, start, end))
        else:
            pts = e.discretize(Deflection=deflection)
            if (pts[0] - start).Length > (pts[-1] - start).Length:
                pts.reverse()
            path += [("L", p) for p in pts[1:]]
    if wire.isClosed():
        path.append(("Z",))
    return path

def _area(shapes, size, origin):
    if size is None:
        bb = Part.makeCompound(list(shapes)).BoundBox
        return (bb.XLength, bb.YLength), (bb.XMin, bb.YMin)
    return size, origin

def export_svg(shapes, path, size=None, origin=(0, 0), color=(255, 0, 0),
               stroke_width=HAIRLINE, deflection=0.01):
    """Write the flat shapes, lying in the XY plane, to an SVG file at path.

    size: (width, height) of the drawing in mm, with its lower left corner at
    origin; by default the shapes' bounding box. color: the stroke's RGB, 0-255.
    stroke_width in mm. deflection: how close, in mm, the short lines following
    curves keep to them. Returns the drawing's size."""
    (width, height), (ox, oy) = _area(shapes, size, origin)

    def xy(p): return p.x - ox, height - (p.y - oy)     # SVG's y points down
    def pt(p): return "{:.4f} {:.4f}".format(*xy(p))

    def arc(e, start, end):
        r = e.Curve.Radius
        u0, u1 = e.FirstParameter, e.LastParameter
        if e.isClosed():    # a whole circle: two half arcs
            opposite = e.valueAt(u0 + math.pi)
            sweep = _sweep(xy(start), xy(e.valueAt(u0 + math.pi/2)), xy(opposite))
            return f"A {r:.4f} {r:.4f} 0 0 {sweep} {pt(opposite)} A {r:.4f} {r:.4f} 0 0 {sweep} {pt(end)}"
        large = 1 if u1 - u0 > math.pi else 0
        sweep = _sweep(xy(start), xy(e.valueAt((u0 + u1)/2)), xy(end))
        return f"A {r:.4f} {r:.4f} 0 {large} {sweep} {pt(end)}"

    def command(seg):
        kind = seg[0]
        if kind == "A":
            return arc(*seg[1:])
        return "Z" if kind == "Z" else f"{kind} {pt(seg[1])}"

    r, g, b = color
    with open(path, "w") as f:
        f.write('<?xml version="1.0" encoding="UTF-8"?>\n')
        f.write(f'<svg xmlns="http://www.w3.org/2000/svg" width="{width:.4f}mm" height="{height:.4f}mm" '
                f'viewBox="0 0 {width:.4f} {height:.4f}">\n')
        f.write(f'<g fill="none" stroke="rgb({r},{g},{b})" stroke-width="{stroke_width}">\n')
        for p in _paths(shapes, deflection):
            f.write(f'<path d="{" ".join(command(s) for s in p)}"/>\n')
        f.write('</g>\n</svg>\n')
    return width, height

def _sweep(a, m, b):
    """SVG's sweep flag of an arc from a through m to b, in SVG's coordinates: 1
    where it turns the way angles grow there, y pointing down."""
    return 1 if (m[0] - a[0])*(b[1] - m[1]) - (m[1] - a[1])*(b[0] - m[0]) > 0 else 0

def export_pdf(shapes, path, size=None, origin=(0, 0), color=(255, 0, 0),
               stroke_width=PDF_HAIRLINE, deflection=0.01):
    """Write the flat shapes, lying in the XY plane, to a one page PDF file at path,
    the page the drawing's size; the parameters as export_svg's, but color may be a
    list too, one RGB for each shape. Arcs become Bezier curves, at most a quarter
    circle each. Returns the drawing's size."""
    (width, height), (ox, oy) = _area(shapes, size, origin)

    def pt(p): return f"{(p.x - ox)*PT:.4f} {(p.y - oy)*PT:.4f}"   # PDF's y points up, like the model's

    def arc(e, start, end):
        """Bezier curves along the arc from start to end."""
        u0, u1 = e.FirstParameter, e.LastParameter
        forward = (e.valueAt(u0) - start).Length <= (e.valueAt(u1) - start).Length
        if not forward:
            u0, u1 = u1, u0
        n = max(1, math.ceil(abs(u1 - u0)/(math.pi/2)))
        k = 4/3*math.tan(abs(u1 - u0)/n/4)*e.Curve.Radius     # control arm of a Bezier arc
        s = 1 if forward else -1
        def tangent(u):     # along growing u, whatever the edge's orientation
            d = 1e-6
            return (e.valueAt(u + d) - e.valueAt(u - d)).normalize()
        out = []
        for i in range(n):
            a, b = u0 + (u1 - u0)*i/n, u0 + (u1 - u0)*(i + 1)/n
            pa, pb = e.valueAt(a), e.valueAt(b)
            c1, c2 = pa + tangent(a)*(s*k), pb - tangent(b)*(s*k)
            out.append(f"{pt(c1)} {pt(c2)} {pt(end if i == n - 1 else pb)} c")
        return "\n".join(out)

    def command(seg):
        kind = seg[0]
        if kind == "M":
            return f"{pt(seg[1])} m"
        if kind == "L":
            return f"{pt(seg[1])} l"
        return arc(*seg[1:]) if kind == "A" else "h"

    colors = color if isinstance(color, list) else [color]*len(shapes)
    lines = [f"{stroke_width*PT:.4f} w", "1 J 1 j"]
    for shape, (r, g, b) in zip(shapes, colors):
        lines.append(f"{r/255:.4f} {g/255:.4f} {b/255:.4f} RG")
        for p in _paths([shape], deflection):
            lines += [command(s) for s in p] + ["S"]
    stream = "\n".join(lines).encode("ascii")

    W, H = width*PT, height*PT
    objects = [
        b"<< /Type /Catalog /Pages 2 0 R >>",
        b"<< /Type /Pages /Kids [3 0 R] /Count 1 >>",
        f"<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {W:.4f} {H:.4f}] /Contents 4 0 R "
        f"/Resources << >> >>".encode("ascii"),
        f"<< /Length {len(stream)} >>\nstream\n".encode("ascii") + stream + b"\nendstream",
    ]
    out = bytearray(b"%PDF-1.4\n")
    offsets = []
    for i, body in enumerate(objects, 1):
        offsets.append(len(out))
        out += f"{i} 0 obj\n".encode("ascii") + body + b"\nendobj\n"
    xref = len(out)
    out += f"xref\n0 {len(objects) + 1}\n0000000000 65535 f \n".encode("ascii")
    out += b"".join(f"{o:010d} 00000 n \n".encode("ascii") for o in offsets)
    out += f"trailer\n<< /Size {len(objects) + 1} /Root 1 0 R >>\nstartxref\n{xref}\n%%EOF\n".encode("ascii")
    with open(path, "wb") as f:
        f.write(out)
    return width, height
