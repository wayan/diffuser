import FreeCAD, Part, Mesh, MeshPart, math, ImportGui, FreeCADGui, copy

def vec(x=0,y=0,z=0):
    return FreeCAD.Vector(x,y,z)

X = vec(1)
Y = vec(0,1)
Z = vec(0,0,1)
O = vec()

Vector2d = FreeCAD.Base.Vector2d

# poly2d can accept list of tuples or 2d points
def poly2d(pts):
    return [ line2d(p,q) for p,q in zip(pts,pts[1:]) ]

def line2d(p, q):
    return Part.Geom2d.Line2dSegment(pt2d(p), pt2d(q)) 

# bez2d can accept list of tuples or 2d points
def bez2d(poles, periodic=False):
    b = Part.Geom2d.BSplineCurve2d()
    b.buildFromPoles([ pt2d(p) for p in poles], periodic)
    return b

def pt2d(p):
    return Vector2d(*p) if isinstance(p,tuple) else p

def circle2d(sfc, center, r, n=10): 
    uv = sfc.parameter(center)
    x, y = [ r * v for v in sfc.tangent(*uv) ]

    def pt2(angle):
        pt = center + angle_vec(angle, x, y)
        return Vector2d(*sfc.parameter(pt)) 

    bez = bez2d([ pt2(a) for a in linspace(0,360,n) ], True)
    w = Part.Wire([ bez.toShape(sfc) ])
    return Part.Face(sfc, w)

def thicken(shp, direction):
    return shp.extrude(direction).translate(-direction/2)

# clone vector
def cvec(p,x=None,y=None,z=None):
    return FreeCAD.Vector( p.x if x is None else x, p.y if y is None else y, p.z if z is None else z )

def recXZ(w, h): 
    return Part.Face(  Part.makePolygon([vec(),vec(w),vec(w,z=h), vec(z=h), vec()]) )

def halfSpace(x=0,y=0,z=0,l=300):
    sx,sy,sz = [ (0 if d > 0 else (-l if d < 0 else -l/2)) for d in [x,y,z]]
    box = Part.makeBox(l,l,l).translate(vec(sx,sy,sz))
    return box

def nutPocket(dia, height):
    r = dia / 2
    poly = Part.makePolygon([
        FreeCAD.Rotation( vec(z=1), angle ).multVec(vec(r) )
          for angle in range(30, 400, 60)
    ])

    f = Part.Face( Part.Wire(poly) ).extrude( vec(0, 0, height) ).removeSplitter()
    f.tessellate(0.01)

    edges = [ e for e in f.Edges if e.BoundBox.ZLength >= height - 1 ]
    if len(edges) > 0:
        f = f.makeFillet(0.1, edges)
    return f

# "orthogonal" rectangle
def ortoRecPts(p1, p3):
    p2, p4 = [ vec(p.x, p.y, p.z) for p in [p1,p1]]
    if p1.x == p3.x:
        p2.y = p3.y
        p4.z = p3.z
    elif p1.y == p3.y:
        p2.x = p3.x
        p4.z = p3.z
    elif p1.z == p3.z:
        p2.x = p3.x
        p4.y = p3.y
    else:
        raise Exception("Sorry, the points does not lie in X or Y or Z planes")
    return [p1, p2, p3, p4, p1]

def ortoRecPoly(p1,p3):
    return Part.makePolygon(ortoRecPts(p1,p3))

def ortoRecFace(p1,p3):
    return Part.Face(ortoRecPoly(p1,p3))

def rads(deg):
    return deg*math.pi/180        

def angle_vec(deg, xv=None, yv=None):
    r = math.radians(deg)
    return math.cos(r)*( vec(1,0,0) if xv is None else xv) + math.sin(r)*( vec(0,1,0) if yv is None else yv)

def recPoints(left=-1, top=-1, right=1, bottom=1):
    return [[left,top], [left,bottom], [right,bottom], [right,top], [left,top]]

def unwrapShape(doc, shp):
    mesh = MeshPart.meshFromShape(Shape = shp, LinearDeflection=0.03, AngularDeflection=0.174533, Relative=False)
    meshobj = doc.addObject("Mesh::Feature")
    meshobj.Mesh = mesh

    l = len(doc.Objects)
    FreeCADGui.Selection.clearSelection()
    FreeCADGui.Selection.addSelection(doc.Name, meshobj.Name)
    FreeCADGui.runCommand('MeshPart_CreateFlatMesh', 0)

    ret = Part.makeCompound([o.Shape for o in doc.Objects[l:]])
    for o in doc.Objects[l:]:
        doc.removeObject(o.Name)
    doc.removeObject(meshobj.Name)
    return ret

def flip_x(p):
    return vec(-p.x,p.y,p.z)

def flip_y(p):
    return vec(p.x,-p.y,p.z)

def flip_z(p):
    return vec(p.x,p.y,-p.z)

def symBy(v):
    def sym(p):
        return p + 2*vec().projectToLine(p,v)
    return sym

def secant(curve, uMin, uMax):
     return (curve.valueAt(uMax) - curve.valueAt(uMin)).normalize()

def edgeSecant(e):
     return (e.valueAt(e.LastParameter) - e.valueAt(e.FirstParameter)).normalize()

# replace the corner in wire by BSplineCurve
def round_corner(w, pt, r=2):
    tolerance = 1e-6
    for i, es in enumerate(zip(w.Edges, w.Edges[1:] + w.Edges[0:1])):
        e1,e2 = es
        if not(isinstance(e1.Curve, Part.Line) and isinstance(e2.Curve, Part.Line)):
            continue

        # first and last points on both lines
        p1 = e1.valueAt(e1.LastParameter)
        p2 = e2.valueAt(e2.FirstParameter)
        if not((p1-pt).Length < tolerance and (p2-pt).Length < tolerance and e1.Length > r and e2.Length > r):
            continue

        p0 = e1.valueAt(e1.FirstParameter) 
        p3 = e2.valueAt(e2.LastParameter)
        p1prev = p1 + r*((p0-p1).normalize())
        p2next = p2 + r*((p3-p2).normalize())

        repl = [  Part.makeLine(p0,p1prev), Part.BSplineCurve([p1prev,p2,p2next]).toShape(), Part.makeLine(p2next, p3) ]
        if i < len(w.Edges) - 1:
            return Part.Wire( w.Edges[:i] + repl + w.Edges[i+2:])
        return Part.Wire( w.Edges[1:i] + repl )

    # unchanged
    return w

def circumcenter(A, B, C):
    """Calculates the circumcenter of three points."""
    return Part.ArcOfCircle(A, B, C).Location

def round_corners(w, pts, r=2):
    for pt in pts:
        w = round_corner(w,pt,r)
    return w

def rounded_polygon(pts, closed=True):
    """Polygon wire through pts. A point given as (pt, r) gets a rounded corner:
    both edges are cut back by r and joined by a curve tangent to them,
    the same curve round_corner makes. A point given as (pt, r_in, r_out) gets
    an asymmetrical one: the incoming edge, from the previous point, is cut back
    by r_in, the outgoing one by r_out. Plain points stay sharp."""
    def vert(p):
        if not isinstance(p, tuple):
            return p, 0, 0
        return (p[0], p[1], p[1]) if len(p) == 2 else p
    verts = [vert(p) for p in pts]
    n = len(verts)

    corners = []    # per vertex: (where the incoming edge ends, where the outgoing edge starts, curve)
    for i, (p, r_in, r_out) in enumerate(verts):
        if (r_in == 0 and r_out == 0) or (not closed and i in (0, n-1)):
            corners.append((p, p, None))
            continue
        a = p + (verts[i-1][0] - p).normalize()*r_in
        b = p + (verts[(i+1) % n][0] - p).normalize()*r_out
        corners.append((a, b, Part.BSplineCurve([a, p, b]).toShape()))

    edges = []
    for i in range(n if closed else n-1):
        _, start, curve = corners[i]
        if curve:
            edges.append(curve)
        end = corners[(i+1) % n][0]
        if (end - start).Length > 1e-7:     # none left when a corner is cut back all the way
            edges.append(Part.makeLine(start, end))
    return Part.Wire(edges)

def round_curve_corner(e1, e2, r_in, r_out=None, exact=False, tol=1e-6):
    """Round the corner where two edges meet, lines, arcs or splines alike: both are
    cut back from the shared vertex, e1 by r_in and e2 by r_out (r_in if None),
    measured along them, and joined by a curve tangent to both there, the same
    curve rounded_polygon makes. With exact and equal cut-backs, a true arc of
    radius r_in tangent to both is tried first, through the kernel's 2D fillet;
    its radius then sets where it meets them, not the cut-back. The edges must lie
    in a plane, and the cut-backs be shorter than they are.

    Returns e1 and e2 trimmed back, and the rounding between them."""
    r_out = r_in if r_out is None else r_out

    def at_corner(e, other):
        """Whether e ends at the corner (else it starts there), and the corner."""
        for p, end in ((e.Vertexes[-1].Point, True), (e.Vertexes[0].Point, False)):
            if any((p - q.Point).Length < 1e-5 for q in other.Vertexes):
                return end, p
        raise ValueError("the edges don't meet")

    end1, corner = at_corner(e1, e2)
    end2, _ = at_corner(e2, e1)

    if exact and r_in == r_out:
        try:
            a, b = e1.valueAt(e1.FirstParameter if end1 else e1.LastParameter), \
                   e2.valueAt(e2.FirstParameter if end2 else e2.LastParameter)
            normal = (a - corner).cross(b - corner)
            api = Part.ChFi2d.FilletAPI()
            api.init(e1, e2, Part.Plane(corner, normal))
            if api.perform(r_in) and api.numberOfResults(corner) > 0:
                fillet, t1, t2 = api.result(corner)
                return t1, fillet, t2
        except Exception:
            pass    # fall back to cutting back

    def cut_back(e, at_end, r):
        """Parameter r back from the corner along e, the point there, the direction
        from it toward the corner, and e trimmed to it."""
        if r >= e.Length:
            raise ValueError(f"cut-back {r} not shorter than the edge, {e.Length:.3f}")
        u = e.getParameterByLength(e.Length - r if at_end else r)
        d = e.tangentAt(u)*(1 if at_end else -1)
        trimmed = Part.Edge(e.Curve, e.FirstParameter, u) if at_end else Part.Edge(e.Curve, u, e.LastParameter)
        return e.valueAt(u), d, trimmed

    a, da, t1 = cut_back(e1, end1, r_in)
    b, db, t2 = cut_back(e2, end2, r_out)

    # middle control point: where the tangents at a and b meet, ahead of both; else,
    # nearly tangent edges or a curve bending back within the cut-back, the corner
    w = a - b
    k = da.dot(db)
    denom = 1 - k*k
    p = corner
    if denom > tol:
        s = (k*db.dot(w) - da.dot(w))/denom     # along da from a
        t = (db.dot(w) - k*da.dot(w))/denom     # along db from b
        q = a + da*s
        if 0 < s < 10*max(r_in, r_out) and 0 < t < 10*max(r_in, r_out) and (q - (b + db*t)).Length < 1e-3:
            p = q
    return t1, Part.BSplineCurve([a, p, b]).toShape(), t2

def _ends_at(e, p):
    return (e.Vertexes[-1].Point - p).Length < 1e-5

def round_wire_corners(wire, r, min_angle=1.0):
    """Closed planar wire with its corners rounded by round_curve_corner, each edge
    cut back by r; corners where the edges turn by less than min_angle degrees,
    already smooth, are left alone."""
    edges = Part.__sortEdges__(wire.Edges)
    n = len(edges)
    if n < 2:
        return wire
    fillets = [None]*n
    for i in range(n):
        e1, e2 = edges[i], edges[(i + 1) % n]
        corner = next(v.Point for v in e1.Vertexes if any((v.Point - w.Point).Length < 1e-5 for w in e2.Vertexes))
        # directions of e1 into the corner and of e2 out of it
        d1 = e1.tangentAt(e1.LastParameter) if _ends_at(e1, corner) else -e1.tangentAt(e1.FirstParameter)
        d2 = -e2.tangentAt(e2.LastParameter) if _ends_at(e2, corner) else e2.tangentAt(e2.FirstParameter)
        if math.degrees(d1.getAngle(d2)) < min_angle:
            continue
        edges[i], fillets[i], edges[(i + 1) % n] = round_curve_corner(e1, e2, r)
    out = []
    for e, f in zip(edges, fillets):
        out += [e, f] if f else [e]
    return Part.Wire(Part.__sortEdges__(out))

def round_face_corners(face, r, min_angle=1.0):
    """Planar face with the corners of its outline rounded, see round_wire_corners;
    its holes kept as they are."""
    outer = round_wire_corners(face.OuterWire, r, min_angle)
    holes = [w for w in face.Wires if not w.isSame(face.OuterWire)]
    return Part.makeFace([outer] + holes, "Part::FaceMakerBullseye").Faces[0]

def by_length(e, n=120):
    """The edge redrawn as a spline through n + 1 points spread evenly along its
    length, so its parameter runs evenly along it, from its start to its end."""
    # the ends taken as they are: by length, rounding can step just past them
    pts = [e.valueAt(e.FirstParameter)] + \
          [e.valueAt(e.getParameterByLength(min(e.Length*k/n, e.Length))) for k in range(1, n)] + \
          [e.valueAt(e.LastParameter)]
    bs = Part.BSplineCurve()
    bs.interpolate(pts)
    return bs.toShape()

def sub_edge(e, uns):
    return Part.Edge(e.Curve, *lerp_list(*e.ParameterRange, uns))

def edge_at_dist(e,l,from_end=False):
    if from_end:
        l = e.Length-l
    return e.Curve.parameterAtDistance(l, e.FirstParameter)

def lerp(p1, p2, k):
    """Linear interpolation lerp p1 and p2 by factor k (0 to 1)."""
    return p1 * (1 - k) + p2 * k

def lerp_fn(p1, p2):
    def l(k):
        """Linear interpolation lerp p1 and p2 by factor k (0 to 1)."""
        return p1 * (1 - k) + p2 * k
    return l

def lerp_tuple(t1, t2, k):
    return tuple(lerp(p1,p2,k) for p1,p2 in zip(t1,t2))

def lerp_list(p1, p2, ks):
    """Linear interpolation for a list of factors."""
    return [p1 * (1 - k) + p2 * k for k in ks]

def lerp_tuple_list(t1, t2, ks):
    return [lerp_tuple(t1,t2,k) for k in ks]

def linspace(f, to, n):
    return [ lerp(f,to, i/n ) for i in range(n+1) ]

def linspace_minlen(f, to, minlen):
    n = math.ceil(abs(to-f) / minlen)
    return linspace(f,to,n)

def line_cut(wire, r=0.01):
    e = wire.Edges[0]
    circle = Part.makeCircle(r, e.valueAt(e.FirstParameter), e.tangentAt(e.FirstParameter))
    profile = Part.Wire([circle])

    # Sweep the circle along the wire to create a solid 'hair'
    return wire.makePipe(Part.Face(profile))

# Step 2 — find the edge that passes through pt1
def point_on_edge(pt, edge, tol=1e-4):
    """Check if a point lies on an edge within tolerance."""
    dist, _, _ = edge.distToShape(Part.Vertex(pt))
    return dist < tol

def project_to_plane(v, axis):
    u_norm = FreeCAD.Vector(axis)  # copy
    u_norm.normalize()
    return v - u_norm * v.dot(u_norm)

def connect_edges_with_lines(edges, closed=False, tolerance=1e-6):
    result = []

    def append_edge(e_current, e_next):
        result.append(e_current)

        end_pt   = e_current.valueAt(e_current.LastParameter)
        start_pt = e_next.valueAt(e_next.FirstParameter)

        if end_pt.distanceToPoint(start_pt) > tolerance:
            result.append(Part.makeLine(end_pt, start_pt))

    for e_current, e_next in zip(edges, edges[1:]):
        append_edge(e_current, e_next)

    if closed:
        append_edge(edges[-1], edges[0])
    else:
        result.append(edges[-1])

    return result

def param_at_dist(edge):
    def param(d, from_right=False):
        if from_right:
            d = edge.Length - d
        return edge.Curve.parameterAtDistance(d, edge.FirstParameter)
    return param

def reverse_edge(edge):
    c = edge.Curve.copy()
    c.reverse()
    # the old ends' parameters on the reversed curve come in descending order
    return c.toShape(*sorted(map(c.parameter, map(edge.valueAt, edge.ParameterRange))))

sym_x_matrix = FreeCAD.Base.Matrix()
sym_x_matrix.A11 = -1
