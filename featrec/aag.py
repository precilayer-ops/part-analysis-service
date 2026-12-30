"""Attributed adjacency graph: faces as nodes, shared edges classified as
convex / concave / smooth. Face ids are 1-based, in TopExp::MapShapes order."""
import math
from dataclasses import dataclass, field

from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Curve2d
from OCP.BRepTools import BRepTools
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE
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
        out, exp = set(), TopExp_Explorer(BRepTools.OuterWire_s(self.face(fid)), TopAbs_EDGE)
        while exp.More():
            out.add(self.edge_map.FindIndex(exp.Current()))
            exp.Next()
        return out

    def sweep(self, fid):
        """geom.sweep of a freeform face, worked out once."""
        if fid not in self._sweeps:
            self._sweeps[fid] = geom.sweep(self.face(fid))
        return self._sweeps[fid]

    def _oriented_edge(self, face, edge):
        exp = TopExp_Explorer(face, TopAbs_EDGE)
        while exp.More():
            if exp.Current().IsSame(edge):
                return TopoDS.Edge_s(exp.Current())
            exp.Next()
        return edge

    @staticmethod
    def _normal_on_edge(face, edge, t):
        """Face normal at edge parameter t, read through the edge's curve on
        that face (much faster than projecting onto freeform surfaces)."""
        uv = BRepAdaptor_Curve2d(edge, face).Value(t)
        return geom.face_normal_at(face, uv.X(), uv.Y())

    def _classify(self, f1, f2, edge):
        oe = self._oriented_edge(f1, edge)
        p, t = geom.edge_mid(oe)
        curve = BRepAdaptor_Curve(oe)
        mid = (curve.FirstParameter() + curve.LastParameter()) / 2
        n1 = self._normal_on_edge(f1, oe, mid)
        n2 = self._normal_on_edge(f2, self._oriented_edge(f2, edge), mid)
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
        edge_faces = {}
        for fid in self.ids():
            exp = TopExp_Explorer(self.face(fid), TopAbs_EDGE)
            while exp.More():
                faces = edge_faces.setdefault(self.edge_map.FindIndex(exp.Current()), [])
                if fid not in faces:
                    faces.append(fid)
                exp.Next()
        for eid, faces in edge_faces.items():
            if len(faces) != 2:
                continue  # seam or free/non-manifold edge
            a, b = faces
            kind, angle = self._classify(self.face(a), self.face(b), self.edge(eid))
            for x, y in ((a, b), (b, a)):
                link = self.links[x].setdefault(y, Link(kind, angle))
                link.edges.append(eid)
