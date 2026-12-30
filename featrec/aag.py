"""Attributed adjacency graph: faces as nodes, shared edges classified as
convex / concave / smooth. Face ids are 1-based, in TopExp::MapShapes order."""
import math
from dataclasses import dataclass, field

from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Curve2d, BRepAdaptor_Surface
from OCP.BRepTools import BRepTools
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_WIRE
from OCP.TopExp import TopExp, TopExp_Explorer
from OCP.TopTools import TopTools_IndexedMapOfShape
from OCP.TopoDS import TopoDS

from . import geom

SMOOTH_TOL = math.radians(1.0)
CONVEX, CONCAVE, SMOOTH = "convex", "concave", "smooth"


@dataclass
class Link:
    kind: str            # convex / concave / smooth
    angle: float         # angle between the two face normals, radians
    edges: list = field(default_factory=list)  # edge ids


class AAG:
    def __init__(self, solid):
        self.solid = solid
        self.face_map = TopTools_IndexedMapOfShape()
        TopExp.MapShapes_s(solid, TopAbs_FACE, self.face_map)
        self.edge_map = TopTools_IndexedMapOfShape()
        TopExp.MapShapes_s(solid, TopAbs_EDGE, self.edge_map)
        self.n = self.face_map.Extent()
        self.kinds = {i: geom.surface_kind(self.face(i)) for i in self.ids()}
        self.links = {i: {} for i in self.ids()}
        self._sweeps = {}
        self._build()

    def ids(self):
        return range(1, self.n + 1)

    def face(self, fid):
        return TopoDS.Face_s(self.face_map.FindKey(fid))

    def edge(self, eid):
        return TopoDS.Edge_s(self.edge_map.FindKey(eid))

    def neighbors(self, fid):
        return self.links[fid]

    def outline(self, fid):
        """The edge ids of the face's outer boundary (not of the holes in it)."""
        return self._wire_edges(BRepTools.OuterWire_s(self.face(fid)))

    def openings(self, fid):
        """The edge ids of each hole in the face."""
        face, out = self.face(fid), []
        outer, exp = BRepTools.OuterWire_s(face), TopExp_Explorer(face, TopAbs_WIRE)
        while exp.More():
            if not exp.Current().IsSame(outer):
                out.append(self._wire_edges(exp.Current()))
            exp.Next()
        return out

    def _wire_edges(self, wire):
        out, exp = set(), TopExp_Explorer(wire, TopAbs_EDGE)
        while exp.More():
            out.add(self.edge_map.FindIndex(exp.Current()))
            exp.Next()
        return out

    def sweep(self, fid):
        """geom.sweep of a freeform face, worked out once."""
        if fid not in self._sweeps:
            self._sweeps[fid] = geom.sweep(self.face(fid))
        return self._sweeps[fid]

    @staticmethod
    def normal_on_edge(face, surf, edge, t):
        """Face normal at edge parameter t, read through the edge's curve on
        that face (much faster than projecting onto freeform surfaces)."""
        uv = BRepAdaptor_Curve2d(edge, face).Value(t)
        return geom.surface_normal_at(surf, face, uv.X(), uv.Y())

    def _classify(self, side1, side2):
        """(kind, angle) of the edge two faces share; a side is a face, its
        surface and the edge as oriented in it."""
        oe = side1[2]
        p, t = geom.edge_mid(oe)
        curve = BRepAdaptor_Curve(oe)
        mid = (curve.FirstParameter() + curve.LastParameter()) / 2
        n1 = self.normal_on_edge(*side1, mid)
        n2 = self.normal_on_edge(*side2, mid)
        if n1 is None or n2 is None or t.Magnitude() < 1e-12:
            return SMOOTH, 0.0
        angle = n1.Angle(n2)
        if angle < SMOOTH_TOL:
            return SMOOTH, angle
        # Material lies to the left of an oriented edge seen from the outward
        # normal, so n1 x t points into f1; the edge is convex when f2's normal
        # points away from f1's interior.
        inward1 = n1.Crossed(t)
        return (CONVEX if n2.Dot(inward1) < 0 else CONCAVE), angle

    def _build(self):
        edge_sides = {}  # {edge id: {face id: (face, its surface, the edge as oriented in it)}}
        for fid in self.ids():
            face = self.face(fid)
            surf = BRepAdaptor_Surface(face, False)
            exp = TopExp_Explorer(face, TopAbs_EDGE)
            while exp.More():
                sides = edge_sides.setdefault(self.edge_map.FindIndex(exp.Current()), {})
                sides.setdefault(fid, (face, surf, TopoDS.Edge_s(exp.Current())))
                exp.Next()
        for eid, sides in edge_sides.items():
            if len(sides) != 2:
                continue  # seam or free/non-manifold edge
            a, b = sides
            kind, angle = self._classify(sides[a], sides[b])
            for x, y in ((a, b), (b, a)):
                link = self.links[x].setdefault(y, Link(kind, angle))
                link.edges.append(eid)
