"""The turning profile of a turned body (the SDK's -nv output): the body's
half-section through its axis, and the material a lathe removes from the
stock cylinder, split into cells.

Coordinates are L (along the axis, 0 at the back end) and R (distance from
the axis). The removed region (stock rectangle minus the section) is cut by
horizontal chords: from every corner of the section, along constant R, as far
as the region goes. Each resulting cell is
- a bore when it reaches the axis,
- a step when it opens on an end of the stock (front = the larger L),
- a groove otherwise;
and inner (inside the material, in a bore) or lateral (outside it).
Volumes are of the cells revolved about the axis.

Segment numbering differs from the SDK's (its start point and direction
follow its own section algorithm, not the geometry): ours runs
counter-clockwise from the lowest point of the front end."""
import math

from OCP.Bnd import Bnd_Box
from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Cut, BRepAlgoAPI_Splitter
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepBuilderAPI import (BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace,
                                BRepBuilderAPI_MakeVertex, BRepBuilderAPI_MakeWire)
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepGProp import BRepGProp
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepTools import BRepTools, BRepTools_WireExplorer
from OCP.GC import GC_MakeArcOfCircle
from OCP.GProp import GProp_GProps
from OCP.GeomAbs import GeomAbs_BSplineSurface, GeomAbs_Circle
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp, TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopTools import TopTools_IndexedMapOfShape, TopTools_ListOfShape
from OCP.TopoDS import TopoDS
from OCP.gp import gp_Ax3, gp_Dir, gp_Pln, gp_Pnt, gp_Trsf, gp_Vec

from . import geom

TOL = 1e-6  # mm: points closer than this are the same
ON_FACE = 1e-6  # mm: a point this close to a face lies on it
FULL_TURN = 2 * math.pi - 1e-3
SMOOTH = 1.0  # degrees: a join turning less than this is not a corner
FLAT = 1e-9  # a segment whose R changes less than this (relative) is horizontal
# ...and one whose L changes less than this per unit of R is vertical (the SDK
# calls near-planes vertical, but keeps near-cylinders angled).
VERTICAL = 1e-3
MAX_SECTIONS = 24  # half-planes tried at most, when the first crosses a milled feature
EVEN_SECTIONS = 8
# Each section cuts the whole body: on a large body fewer are tried, at most
# SECTION_FACES // its faces (one each 32 s on a 24,524-face part).
SECTION_FACES = 25000
THREAD_SAMPLES = 512  # points along a surface that may be a thread (3 a turn on 170 turns)
PROBE = 1e-3  # mm: a chord starts only if this far along it is removed material
SLIVER = 1e-2  # mm: shorter chords, and cells thinner along the axis, are ignored
MESH_DEFLECTION = 0.01  # mm, for the GLB


def _perpendicular(d):
    a = min((abs(d.X()), gp_Dir(1, 0, 0)), (abs(d.Y()), gp_Dir(0, 1, 0)),
            (abs(d.Z()), gp_Dir(0, 0, 1)), key=lambda t: t[0])[1]
    return gp_Vec(d).Crossed(gp_Vec(a)).Normalized()


def _turn(a, b):
    """Absolute change of direction between two headings, in degrees."""
    return abs((b - a + 180.0) % 360.0 - 180.0)


class _Seg:
    """A section boundary piece, in counter-clockwise order (material on
    the left): a line, or an arc with centre and radius."""

    def __init__(self, p0, p1, face, centre=None, radius=None, ccw=None):
        self.p0, self.p1, self.face = p0, p1, face
        self.centre, self.radius, self.ccw = centre, radius, ccw

    def split(self, p):
        a = _Seg(self.p0, p, self.face, self.centre, self.radius, self.ccw)
        b = _Seg(p, self.p1, self.face, self.centre, self.radius, self.ccw)
        return a, b

    def angle(self, p):
        return math.atan2(p[1] - self.centre[1], p[0] - self.centre[0])

    def sweep(self):
        """Signed angle from p0 to p1 about the centre (arcs)."""
        a = self.angle(self.p1) - self.angle(self.p0)
        if self.ccw:
            return a % (2 * math.pi)
        return -((-a) % (2 * math.pi))

    def contains_angle(self, a):
        """True when angle a is strictly inside the arc."""
        a0 = self.angle(self.p0)
        d = (a - a0) % (2 * math.pi) if self.ccw else (a0 - a) % (2 * math.pi)
        return TOL < d < abs(self.sweep()) - TOL

    def polyline(self, pieces=32):
        if self.centre is None:
            return [self.p0, self.p1]
        a0, sweep = self.angle(self.p0), self.sweep()
        cx, cy = self.centre
        mid = [(cx + self.radius * math.cos(a0 + sweep * k / pieces),
                cy + self.radius * math.sin(a0 + sweep * k / pieces)) for k in range(1, pieces)]
        return [self.p0] + mid + [self.p1]

    def length(self):
        if self.centre is None:
            return math.dist(self.p0, self.p1)
        return self.radius * abs(self.sweep())

    def hits(self, y):
        """x of the points of this segment at height y."""
        if self.centre is None:
            (x0, y0), (x1, y1) = self.p0, self.p1
            if abs(y1 - y0) < TOL:
                return []
            t = (y - y0) / (y1 - y0)
            return [x0 + t * (x1 - x0)] if -TOL <= t <= 1 + TOL else []
        cx, cy = self.centre
        h = self.radius ** 2 - (y - cy) ** 2
        if h < 0:
            return []
        out = []
        for x in {cx - math.sqrt(h), cx + math.sqrt(h)}:
            p = (x, y)
            if (math.dist(p, self.p0) < TOL or math.dist(p, self.p1) < TOL
                    or self.contains_angle(self.angle(p))):
                out.append(x)
        return out

    def on(self, p, tol=1e-5):
        """True when p lies on this segment (within tol)."""
        if self.centre is None:
            (x0, y0), (x1, y1) = self.p0, self.p1
            dx, dy = x1 - x0, y1 - y0
            n = math.hypot(dx, dy)
            if n < TOL:
                return math.dist(p, self.p0) < TOL
            t = ((p[0] - x0) * dx + (p[1] - y0) * dy) / n ** 2
            return -TOL <= t <= 1 + TOL and abs((p[0] - x0) * dy - (p[1] - y0) * dx) / n < tol
        return (abs(math.dist(p, self.centre) - self.radius) < tol
                and (math.dist(p, self.p0) < TOL or math.dist(p, self.p1) < TOL
                     or self.contains_angle(self.angle(p))))

    def tangent(self, p):
        """Direction of travel at p, in degrees."""
        if self.centre is None:
            return math.degrees(math.atan2(self.p1[1] - self.p0[1], self.p1[0] - self.p0[0]))
        a = self.angle(p) + (math.pi / 2 if self.ccw else -math.pi / 2)
        return math.degrees(math.atan2(math.sin(a), math.cos(a)))


def _edge_seg(edge, face_id):
    curve = BRepAdaptor_Curve(edge)
    t0, t1 = curve.FirstParameter(), curve.LastParameter()
    if edge.Orientation() == TopAbs_REVERSED:
        t0, t1 = t1, t0
    p0, p1 = curve.Value(t0), curve.Value(t1)
    a, b = (p0.X(), p0.Y()), (p1.X(), p1.Y())
    if curve.GetType() == GeomAbs_Circle:
        c = curve.Circle()
        pm = curve.Value((t0 + t1) / 2)
        centre = (c.Location().X(), c.Location().Y())
        # Counter-clockwise when the arc bulges to the right of its chord.
        cross = (pm.X() - a[0]) * (b[1] - a[1]) - (pm.Y() - a[1]) * (b[0] - a[0])
        return _Seg(a, b, face_id, centre, c.Radius(), cross > 0)
    return _Seg(a, b, face_id)  # lines (other curves, of faces not turned, as lines)


class Profile:
    def __init__(self, segs, face, trsf, direction, kinds):
        self.segs, self.face, self.trsf, self.direction = segs, face, trsf, direction
        self.kinds = kinds
        xs = [p[0] for s in segs for p in (s.p0, s.p1)]
        self.x0, self.x1 = min(xs), max(xs)
        self.rmax = max(p[1] for s in segs for p in (s.p0, s.p1))
        # Chords start at corners and at the ends of convex rounds, not where
        # a concave round runs smoothly into its neighbours (the SDK keeps a
        # rounded groove bottom in its groove).
        self.chords = self._chords([b.p0 for a, b in zip(segs[-1:] + segs[:-1], segs)
                                    if _turn(a.tangent(a.p1), b.tangent(b.p0)) > SMOOTH
                                    or a.ccw or b.ccw])
        for x, y, x_end in self.chords:
            self._split_at((x_end, y))
        self._number()
        self.cells = self._cells()

    # -- the section ------------------------------------------------------

    def _split_at(self, p):
        for i, s in enumerate(self.segs):
            if math.dist(p, s.p0) > TOL and math.dist(p, s.p1) > TOL and s.on(p):
                self.segs[i:i + 1] = list(s.split(p))
                return

    def _inside(self, p):
        """True when p is in the material: crossings of the ray to +x, each
        piece counted half-open in y so a corner is counted once."""
        count = 0
        for s in self.segs:
            pts = s.polyline()
            for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
                if (y0 > p[1]) != (y1 > p[1]):
                    count += x0 + (p[1] - y0) * (x1 - x0) / (y1 - y0) > p[0]
        return count % 2 == 1

    def _chords(self, corners):
        """(x, y, x_end) for every chord: from a corner of the section along
        constant y through removed material, to the section or the stock end."""
        corners = {(round(x, 9), round(y, 9)): (x, y) for x, y in corners}
        chords = set()
        for x, y in sorted(corners.values()):
            if y < TOL or y > self.rmax - TOL:
                continue
            for step in (1, -1):
                probe = (x + step * PROBE, y)
                if not self.x0 < probe[0] < self.x1 or self._inside(probe):
                    continue
                if any(s.on(probe, 1e-9) for s in self.segs):
                    continue  # runs along the section (not just beside a shallow taper)
                end = self.x1 if step > 0 else self.x0
                for s in self.segs:
                    for hx in s.hits(y):
                        if (hx - x) * step > PROBE / 2 and (hx - end) * step < 0:
                            end = hx
                if abs(end - x) < SLIVER:
                    continue
                chords.add((round(min(x, end), 9), round(y, 9), round(max(x, end), 9)))
        return sorted(chords)

    def _number(self):
        """Ids counter-clockwise from the lowest point of the front end."""
        front = [i for i, s in enumerate(self.segs) if abs(s.p0[0] - self.x1) < TOL]
        start = min(front, key=lambda i: self.segs[i].p0[1]) if front else 0
        # When the back end reaches lower, numbering starts at the back end
        # with the segment arriving at its lowest point.
        back = [i for i, s in enumerate(self.segs) if abs(s.p1[0] - self.x0) < TOL]
        if back and front:
            low = min(back, key=lambda i: self.segs[i].p1[1])
            if self.segs[low].p1[1] < self.segs[start].p0[1] - TOL:
                start = low
        self.segs = self.segs[start:] + self.segs[:start]
        for i, s in enumerate(self.segs, start=1):
            s.id = i
        # Listed as the SDK lists them: from segment 1 round to the back
        # end, then the other side from front to back.
        back = max((i for i, s in enumerate(self.segs) if abs(s.p1[0] - self.x0) < TOL),
                   default=len(self.segs) - 1)
        self.order = self.segs[:back + 1] + self.segs[back + 1:][::-1]

    # -- cells ------------------------------------------------------------

    def _plane_face(self, x0, x1, y0, y1):
        return BRepBuilderAPI_MakeFace(gp_Pln(), x0, x1, y0, y1).Face()

    def _cells(self):
        stock = self._plane_face(self.x0, self.x1, 0.0, self.rmax)
        removed = BRepAlgoAPI_Cut(stock, self.face).Shape()
        tools = TopTools_ListOfShape()
        for x, y, x_end in self.chords:
            tools.Append(BRepBuilderAPI_MakeEdge(gp_Pnt(x, y, 0), gp_Pnt(x_end, y, 0)).Edge())
        if tools.Size():  # (the splitter gives nothing without tools)
            args = TopTools_ListOfShape()
            args.Append(removed)
            splitter = BRepAlgoAPI_Splitter()
            splitter.SetArguments(args)
            splitter.SetTools(tools)
            splitter.Build()
            removed = splitter.Shape()
        cells = []
        exp = TopExp_Explorer(removed, TopAbs_FACE)
        while exp.More():
            cell = self._cell(TopoDS.Face_s(exp.Current()))
            if cell is not None:
                cells.append(cell)
            exp.Next()
        rank = {s.id: k for k, s in enumerate(self.order)}
        cells.sort(key=lambda c: (not c["segs"], min((rank[i] for i in c["segs"]), default=0)))
        for k, c in enumerate(cells, start=1):
            c["cellId"] = k
        return cells

    def _cell(self, face):
        props = GProp_GProps()
        BRepGProp.SurfaceProperties_s(face, props)
        area = props.Mass()
        box = Bnd_Box()
        BRepBndLib.AddOptimal_s(face, box, False, False)
        x0, y0, _, x1, y1, _ = box.Get()
        if area < TOL ** 2 or x1 - x0 < SLIVER:
            return None  # e.g. between the stock end and an end face a hair off square
        segs, front, back, axis = set(), False, False, False
        edges = TopTools_IndexedMapOfShape()
        TopExp.MapShapes_s(face, TopAbs_EDGE, edges)
        for i in range(1, edges.Extent() + 1):
            edge = TopoDS.Edge_s(edges.FindKey(i))
            curve = BRepAdaptor_Curve(edge)
            if curve.LastParameter() - curve.FirstParameter() < TOL:
                continue
            m = curve.Value((curve.FirstParameter() + curve.LastParameter()) / 2)
            p = (m.X(), m.Y())
            if abs(p[0] - self.x1) < TOL:
                front = True
            elif abs(p[0] - self.x0) < TOL:
                back = True
            elif abs(p[1]) < TOL:
                axis = True
            else:
                segs |= {s.id for s in self.segs if s.on(p)}
        # Inner when material lies above the cell (it is inside a bore).
        px = props.CentreOfMass().X()
        heights = [hy for s in self.segs for hy in self._heights(s, px)]
        inner = axis or any(hy > y1 - TOL for hy in heights)
        position = [w for w, on in (("back", back), ("front", front)) if on]
        if inner and any(hy < y0 + TOL for hy in heights) and position:
            # Material above and below, open at an end: a face groove.
            return self._record("nvGrooves", face, segs, position, props, (x0, y0, x1, y1))
        position.append("inner" if inner else "lateral")
        kind = "nvBores" if axis else "nvSteps" if (front or back) else "nvGrooves"
        return self._record(kind, face, segs, position, props, (x0, y0, x1, y1))

    def _record(self, kind, face, segs, position, props, box):
        x0, y0, x1, y1 = box
        area = props.Mass()
        rank = {s.id: k for k, s in enumerate(self.order)}
        return {
            "kind": kind,
            "face": face,
            "segs": sorted(segs, key=rank.get),
            "basicPosition": position,
            "volume": 2 * math.pi * props.CentreOfMass().Y() * area,
            "minDiameter": 2 * max(y0, 0.0),
            "maxDiameter": 2 * y1,
            "maxLength": x1 - x0,
        }

    @staticmethod
    def _heights(seg, x):
        """y of the points of a segment at abscissa x."""
        if seg.centre is None:
            (x0, y0), (x1, y1) = seg.p0, seg.p1
            if abs(x1 - x0) < TOL or not min(x0, x1) - TOL <= x <= max(x0, x1) + TOL:
                return []
            return [y0 + (x - x0) / (x1 - x0) * (y1 - y0)]
        cx, cy = seg.centre
        h = seg.radius ** 2 - (x - cx) ** 2
        if h < 0:
            return []
        return [y for y in (cy - math.sqrt(h), cy + math.sqrt(h)) if seg.on((x, y))]

    # -- output -----------------------------------------------------------

    def _segment(self, s):
        (xa, ya), (xb, yb) = s.p0, s.p1
        la, lb = xa - self.x0, xb - self.x0
        span = max(self.x1 - self.x0, self.rmax, 1.0)
        kind = self.kinds.get(s.face)
        out = {"segmentId": s.id}
        if s.centre is not None:
            # Counter-clockwise (material on the left): the centre is in the
            # material, a convex round.
            out["surfaceLineType"] = "circularConvex" if s.ccw else "circularConcave"
        elif kind == geom.PLANE or abs(xb - xa) <= VERTICAL * abs(yb - ya):
            out["surfaceLineType"] = "straightVertical"
        elif kind == geom.CYLINDER or s.face is None or abs(yb - ya) < FLAT * span:
            out["surfaceLineType"] = "straightHorizontal"
        else:
            out["surfaceLineType"] = "straightAngled"
        if s.face is not None:
            out["faceId"] = s.face
        out["Lsl"] = s.length()
        if out["surfaceLineType"] == "straightVertical":
            # One L for the plane; (L1, R1) is where the segment ends, going
            # counter-clockwise.
            lm = (la + lb) / 2
            out.update(L1=lm, L2=lm, R1=yb, R2=ya)
        elif out["surfaceLineType"] == "straightHorizontal":
            rm = (ya + yb) / 2
            out.update(L1=min(la, lb), L2=max(la, lb), R1=rm, R2=rm)
        elif la <= lb:
            out.update(L1=la, L2=lb, R1=ya, R2=yb)
        else:
            out.update(L1=lb, L2=la, R1=yb, R2=ya)
        if out["surfaceLineType"] == "straightVertical":
            out["Asl"] = 90.0 if yb > ya else -90.0
        elif out["surfaceLineType"] == "straightHorizontal":
            out["Asl"] = 180.0
        elif s.centre is None:
            out["Asl"] = s.tangent(s.p0)
        else:
            first, last = (s.p0, s.p1) if la <= lb else (s.p1, s.p0)

            def tangent(p):
                a = s.tangent(p)
                return 180.0 if abs(math.sin(math.radians(a))) < 1e-9 else a
            out.update({"Rsl": -s.radius if s.ccw else s.radius,
                        "Asl*": tangent(first), "Asl**": tangent(last)})
        return out

    def features(self):
        out = {"segments": [self._segment(s) for s in self.order],
               "nvSteps": [], "nvBores": [], "nvGrooves": []}
        for c in sorted(self.cells, key=lambda c: c["cellId"]):
            out[c["kind"]].append({
                "cellId": c["cellId"], "segmentIds": c["segs"],
                "basicPosition": c["basicPosition"], "volume": c["volume"],
                "minDiameter": c["minDiameter"], "maxDiameter": c["maxDiameter"],
                "maxLength": c["maxLength"],
            })
        return out

    def meshes(self):
        """[(name, [(positions, normals, triangles), ...])] in part
        coordinates, for the turning GLB: the section, then the cells."""
        back = self.trsf.Inverted()
        normal = gp_Dir(0, 0, 1).Transformed(back)
        groups = [("profile", [self.face])]
        for name, kind in (("nvStep", "nvSteps"), ("nvGroove", "nvGrooves"), ("nvHole", "nvBores")):
            faces = [c["face"] for c in sorted(self.cells, key=lambda c: c["cellId"]) if c["kind"] == kind]
            if faces:
                groups.append((name, faces))
        out = []
        for name, faces in groups:
            prims = []
            for face in faces:
                BRepMesh_IncrementalMesh(face, MESH_DEFLECTION, False, 0.5, True)
                loc = TopLoc_Location()
                tri = BRep_Tool.Triangulation_s(face, loc)
                if tri is None:
                    continue
                trsf = back.Multiplied(loc.Transformation())
                pts = [tri.Node(k).Transformed(trsf).Coord() for k in range(1, tri.NbNodes() + 1)]
                tris = [tri.Triangle(k).Get() for k in range(1, tri.NbTriangles() + 1)]
                if face.Orientation() == TopAbs_REVERSED:
                    tris = [(a, c, b) for a, b, c in tris]
                prims.append((pts, [normal.Coord()] * len(pts), [(a - 1, b - 1, c - 1) for a, b, c in tris]))
            out.append((name, prims))
        return out


def _section(solid, loc, direction, angle, turned):
    """(profile face, segments, trsf, bad, area) for the half-plane at the
    angle; bad counts boundary pieces from faces that are not turned."""
    u = _perpendicular(direction)
    v = gp_Vec(direction).Crossed(u)
    y = u.Multiplied(math.cos(angle)).Added(v.Multiplied(math.sin(angle)))
    z = gp_Vec(direction).Crossed(y)
    trsf = gp_Trsf()
    trsf.SetTransformation(gp_Ax3(loc, gp_Dir(z), direction))
    local = solid.Moved(TopLoc_Location(trsf))
    box = Bnd_Box()
    BRepBndLib.Add_s(local, box, False)
    x0, _, _, x1, y1, _ = box.Get()
    half = BRepBuilderAPI_MakeFace(gp_Pln(), x0 - 1, x1 + 1, 0.0, y1 + 1).Face()
    common = BRepAlgoAPI_Common(local, half)
    if not common.IsDone():
        return None
    faces = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(local, TopAbs_FACE, faces)
    boxes = _boxes(faces)
    # Only faces the plane crosses have section edges (asking every face
    # of a large part costs a minute a section).
    plane = gp_Pln()
    origin = [(e, i) for i in range(1, faces.Extent() + 1) if not boxes[i].IsOut(plane)
              for e in common.Generated(faces.FindKey(i))]
    best, best_area, pieces = None, 0.0, 0
    exp = TopExp_Explorer(common.Shape(), TopAbs_FACE)
    while exp.More():
        f = TopoDS.Face_s(exp.Current())
        props = GProp_GProps()
        BRepGProp.SurfaceProperties_s(f, props)
        pieces += props.Mass() > TOL
        if props.Mass() > best_area:
            best, best_area = f, props.Mass()
        exp.Next()
    if best is None:
        return None
    segs, bad = [], pieces - 1  # a turned section is in one piece
    wire = BRepTools_WireExplorer(BRepTools.OuterWire_s(best), best)
    while wire.More():
        edge = wire.Current()
        face_id = next((i for e, i in origin if e.IsSame(edge)), None)
        if face_id is None:  # e.g. along a seam: no history, so by position
            face_id = _face_on(geom.edge_mid(edge)[0], faces, boxes, turned)
        seg = _edge_seg(edge, face_id)
        bad += _foreign(seg, turned)
        if seg.length() > TOL:
            segs.append(seg)
        wire.Next()
    for a, b in zip(segs, segs[1:] + segs[:1]):
        b.p0 = a.p1  # one point per corner, so ray crossings count it once
    area = sum(a[0] * b[1] - b[0] * a[1] for a, b in ((s.p0, s.p1) for s in segs))
    if area < 0:  # make it counter-clockwise
        segs = [_Seg(s.p1, s.p0, s.face, s.centre, s.radius, None if s.ccw is None else not s.ccw)
                for s in segs[::-1]]
    bridged = _bridge(segs, turned)
    if len(bridged) < len(segs):
        segs, bad = bridged, sum(map(lambda s: _foreign(s, turned), bridged)) + pieces - 1
        best = _seg_face(segs)
        props = GProp_GProps()
        BRepGProp.SurfaceProperties_s(best, props)
        best_area = props.Mass()
    return best, segs, trsf, bad, best_area


def _foreign(seg, turned):
    """True for a piece of a face that is not turned (axis pieces aside)."""
    if seg.face is None:
        return not (abs(seg.p0[1]) < TOL and abs(seg.p1[1]) < TOL)
    return seg.face not in turned


def _bridge(segs, turned):
    """segs with every detour along faces that are not turned (a hole or
    slot across the axis, a cross hole in a wall) replaced by the line it
    leaves and rejoins, where that is one line (the axis, or one turned
    plane, cylinder or cone): the turned profile, as the SDK gives it."""
    good = [k for k, s in enumerate(segs) if not _foreign(s, turned)]
    if not good or len(good) == len(segs):
        return segs
    ring = segs[good[0]:] + segs[:good[0]]
    out, k = [], 0
    while k < len(ring):
        if not _foreign(ring[k], turned):
            out.append(ring[k])
            k += 1
            continue
        end = k
        while end < len(ring) and _foreign(ring[end], turned):
            end += 1
        a = out[-1]
        b = ring[end] if end < len(ring) else out[0]
        if (a.centre is None and b.centre is None and a.face == b.face
                and _on_line(b.p0, a) and _on_line(b.p1, a)):
            merged = _Seg(a.p0, b.p1, a.face)
            if end < len(ring):
                out[-1] = merged
                k = end + 1
            else:  # the detour closes the loop: b is the first piece
                out[0] = _Seg(a.p0, out[0].p1, a.face)
                out.pop()
                k = end
        else:
            out.extend(ring[k:end])
            k = end
    return out


def _on_line(p, seg, tol=1e-5):
    (x0, y0), (x1, y1) = seg.p0, seg.p1
    n = math.hypot(x1 - x0, y1 - y0)
    return n > TOL and abs((p[0] - x0) * (y1 - y0) - (p[1] - y0) * (x1 - x0)) / n < tol


def _seg_face(segs):
    """A planar face (z = 0) bounded by the segments."""
    wire = BRepBuilderAPI_MakeWire()
    for s in segs:
        a, b = gp_Pnt(*s.p0, 0), gp_Pnt(*s.p1, 0)
        if s.centre is None:
            wire.Add(BRepBuilderAPI_MakeEdge(a, b).Edge())
        else:
            m = gp_Pnt(*s.polyline(2)[1], 0)
            wire.Add(BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(a, m, b).Value()).Edge())
    return BRepBuilderAPI_MakeFace(wire.Wire(), True).Face()


def _boxes(faces):
    """{face index: bounding box, widened by ON_FACE} of a face map."""
    out = {}
    for i in range(1, faces.Extent() + 1):
        box = Bnd_Box()
        BRepBndLib.Add_s(faces.FindKey(i), box, False)
        box.Enlarge(ON_FACE)
        out[i] = box
    return out


def _face_on(point, faces, boxes, ids):
    """The face (of ids) the point lies on, or None. Only faces whose box
    holds the point are measured."""
    vertex = None
    for i in ids:
        if boxes[i].IsOut(point):
            continue
        vertex = vertex or BRepBuilderAPI_MakeVertex(point).Vertex()
        dist = BRepExtrema_DistShapeShape(vertex, faces.FindKey(i))
        if dist.IsDone() and dist.Value() < ON_FACE:
            return i
    return None


def _angles(solid, loc, direction, kinds):
    """Half-plane angles to try: 0; then through every turned face that does
    not go all the way round (milled features cut it: the turned surface is
    only there); then evenly round (for holes across the axis)."""
    u = _perpendicular(direction)
    v = gp_Vec(direction).Crossed(u)
    faces = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(solid, TopAbs_FACE, faces)
    out = [0.0]
    for fid, kind in sorted(kinds.items()):
        face = TopoDS.Face_s(faces.FindKey(fid))
        if kind == geom.PLANE or geom.u_span(face) >= FULL_TURN:
            continue
        surf = BRepAdaptor_Surface(face)
        u0, u1 = surf.FirstUParameter(), surf.LastUParameter()
        vm = (surf.FirstVParameter() + surf.LastVParameter()) / 2
        for t in (0.5, 0.1, 0.9, 0.25, 0.75):  # the middle may be cut away (a cross hole)
            w = gp_Vec(loc, surf.Value(u0 + t * (u1 - u0), vm))
            a = math.atan2(w.Dot(v), w.Dot(u))
            if all(abs(math.remainder(a - b, 2 * math.pi)) > 1e-3 for b in out):
                out.append(a)
    out = out[:MAX_SECTIONS - EVEN_SECTIONS]
    return out + [2 * math.pi * k / EVEN_SECTIONS for k in range(1, EVEN_SECTIONS)]


def _is_thread(face, loc, direction):
    """True for a freeform surface that winds round the axis a full turn or
    more without closing on itself: every half-plane crosses it."""
    surf = BRepAdaptor_Surface(face)
    if surf.GetType() != GeomAbs_BSplineSurface:
        return False
    x = _perpendicular(direction)
    y = gp_Vec(direction).Crossed(x)
    u0, u1 = surf.FirstUParameter(), surf.LastUParameter()
    v0, v1 = surf.FirstVParameter(), surf.LastVParameter()
    um, vm = (u0 + u1) / 2, (v0 + v1) / 2
    ts = [k / THREAD_SAMPLES for k in range(THREAD_SAMPLES + 1)]
    for points in ([surf.Value(u0 + t * (u1 - u0), vm) for t in ts],
                   [surf.Value(um, v0 + t * (v1 - v0)) for t in ts]):
        around = [gp_Vec(loc, p) for p in points]
        angles = [math.atan2(w.Dot(y), w.Dot(x)) for w in around]
        turned = sum(math.remainder(b - a, 2 * math.pi) for a, b in zip(angles, angles[1:]))
        if abs(turned) >= FULL_TURN and points[0].Distance(points[-1]) > SLIVER:
            return True
    return False


def _least_crossed(angles, faces, loc, direction):
    """The angle whose half-plane crosses the fewest of the faces, judged by
    the arc about the axis that each one's edges lie in."""
    u = _perpendicular(direction)
    v = gp_Vec(direction).Crossed(u)
    arcs = []
    for face in faces:
        points = [gp_Vec(loc, p) for p in geom.boundary_points(face)]
        around = sorted({math.atan2(w.Dot(v), w.Dot(u)) for w in points})
        # The arc is all but the widest gap between two neighbours.
        gap, start = max(((b - a) % (2 * math.pi), b) for a, b in zip(around[-1:] + around[:-1], around))
        arcs.append((start, 2 * math.pi - gap))
    return min(angles, key=lambda a: sum((a - start) % (2 * math.pi) <= arc for start, arc in arcs))


def build(solid, loc, direction, kinds):
    """The turning profile, or None when no section can be made. The axis
    is oriented so that the front (larger L) is the end whose end face
    reaches the smaller outer radius, or with equal ones the end face
    reaching less far in (as the SDK orients it). kinds: {face id: surface
    kind} of the turned faces."""
    faces = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(solid, TopAbs_FACE, faces)
    most = max(1, SECTION_FACES // faces.Extent())
    milled = [TopoDS.Face_s(faces.FindKey(i)) for i in range(1, faces.Extent() + 1) if i not in kinds]
    unthreaded = [f for f in milled if not _is_thread(f, loc, direction)]
    for attempt in range(2):
        found = None
        angles = _angles(solid, loc, direction, kinds)[:most]
        if len(unthreaded) < len(milled):
            # Every half-plane crosses a thread, and with threads each cut
            # takes up to half a minute: only the most promising one is made.
            angles = [_least_crossed(angles, unthreaded, loc, direction)]
        for angle in angles:
            sec = _section(solid, loc, direction, angle, kinds)
            # Milled features only take material away: a section crossing
            # none is the turned profile; else the one with the most material.
            if sec is not None and (found is None or sec[4] > found[4] + TOL or sec[3] == 0):
                found = sec
            if found is not None and found[3] == 0:
                break
        if found is None:
            return None
        face, segs, trsf, _, _ = found
        xs = [p[0] for s in segs for p in (s.p0, s.p1)]
        x0, x1 = min(xs), max(xs)

        def end_radii(x):
            rs = [p[1] for s in segs for p in (s.p0, s.p1) if abs(p[0] - x) < TOL] or [0.0]
            return max(rs), min(rs)

        (front_max, front_min), (back_max, back_min) = end_radii(x1), end_radii(x0)
        if attempt == 0 and (front_max > back_max + TOL
                             or (abs(front_max - back_max) <= TOL and front_min < back_min - TOL)):
            direction = direction.Reversed()
            continue
        profile = Profile(segs, face, trsf, direction, kinds)
        # A cavity on the axis reaching neither end is closed in: no tool
        # gets there, so the SDK leaves it out of the turning profile.
        by_id = {s.id: s for s in profile.segs}
        closed = {by_id[i].face for c in profile.cells if c["kind"] == "nvBores"
                  and not {"front", "back"} & set(c["basicPosition"]) for i in c["segs"]}
        filled = _bridge(segs, {f: k for f, k in kinds.items() if f not in closed})
        if closed and len(filled) < len(segs):
            profile = Profile(filled, _seg_face(filled), trsf, direction, kinds)
        return profile
    return None
