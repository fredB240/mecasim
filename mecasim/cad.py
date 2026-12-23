"""Import STEP (OpenCASCADE via OCP) : pièces, maillage, entités géométriques, masses.

Toutes les grandeurs renvoyées sont en unités SI (mètres), dans le repère global
du fichier STEP.
"""
from __future__ import annotations

import os
from dataclasses import dataclass, field

import numpy as np

from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.STEPControl import STEPControl_Reader
from OCP.IFSelect import IFSelect_RetDone
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ShapeTool, XCAFDoc_ColorTool, XCAFDoc_ColorType
from OCP.TDF import TDF_Label
try:  # OCP >= 7.9 / 8
    from OCP.collections import Sequence_TDF_Label as TDF_LabelSequence
except ImportError:  # anciennes versions
    from OCP.TDF import TDF_LabelSequence
from OCP.TDataStd import TDataStd_Name
from OCP.TopLoc import TopLoc_Location
from OCP.Quantity import Quantity_Color
from OCP.TopoDS import TopoDS, TopoDS_Shape
from OCP.TopExp import TopExp, TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE, TopAbs_SOLID, TopAbs_REVERSED, TopAbs_EDGE
from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.GeomAbs import GeomAbs_Line, GeomAbs_Circle
try:
    from OCP.collections import IndexedMap_TopoDS_Shape_TopTools_ShapeMapHasher as _ShapeMap
except ImportError:
    from OCP.TopTools import TopTools_IndexedMapOfShape as _ShapeMap
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import (GeomAbs_Plane, GeomAbs_Cylinder, GeomAbs_Sphere,
                         GeomAbs_Cone, GeomAbs_Torus)
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib

_to_face = getattr(TopoDS, 'Face_s', None) or getattr(TopoDS, 'Face')
_to_edge = getattr(TopoDS, 'Edge_s', None) or getattr(TopoDS, 'Edge')

MM = 1e-3  # OpenCASCADE lit le STEP en millimètres

PALETTE = [(0.85, 0.55, 0.25), (0.30, 0.55, 0.85), (0.45, 0.75, 0.40), (0.80, 0.35, 0.40),
           (0.60, 0.45, 0.80), (0.85, 0.75, 0.30), (0.35, 0.75, 0.75), (0.65, 0.65, 0.65)]


@dataclass
class FaceFeature:
    """Entité géométrique d'une face (repère global, mètres)."""
    kind: str                      # plan, cylindre, cone, sphere, tore, autre
    point: np.ndarray              # point de référence (sur le plan / l'axe / centre)
    axis: np.ndarray | None        # normale (plan) ou direction de l'axe
    radius: float = 0.0

    def to_dict(self):
        return {"kind": self.kind, "point": self.point.tolist(),
                "axis": None if self.axis is None else self.axis.tolist(), "radius": self.radius}


@dataclass
class PartData:
    name: str
    color: tuple
    vertices: np.ndarray           # (N,3) m, repère global
    triangles: np.ndarray          # (M,3) int
    tri_face: np.ndarray           # (M,) indice de face pour chaque triangle
    features: list = field(default_factory=list)   # FaceFeature par face
    volume: float = 0.0            # m^3
    com: np.ndarray = None         # centre de gravité (m)
    inertia_unit: np.ndarray = None  # matrice d'inertie au CdG pour masse volumique 1 (m^5)
    edge_points: np.ndarray = None   # (K,3) points des arêtes (m)
    edge_segments: np.ndarray = None  # (S,2) indices des segments
    seg_edge: np.ndarray = None      # (S,) indice d'arête de chaque segment
    edge_features: list = field(default_factory=list)


def _label_name(label: TDF_Label) -> str:
    attr = TDataStd_Name()
    if label.FindAttribute(TDataStd_Name.GetID_s(), attr):
        try:
            return attr.Get().ToExtString()
        except Exception:
            pass
    return ""


def _label_color(ctool, label, shape):
    col = Quantity_Color()
    for t in (XCAFDoc_ColorType.XCAFDoc_ColorSurf, XCAFDoc_ColorType.XCAFDoc_ColorGen):
        for getter in (lambda: XCAFDoc_ColorTool.GetColor_s(label, t, col),
                       lambda: ctool.GetColor(shape, t, col)):
            try:
                if getter():
                    return (col.Red(), col.Green(), col.Blue())
            except Exception:
                pass
    return None


def _read_xcaf(path):
    """Renvoie [(nom, shape localisée, couleur)] en parcourant l'arbre d'assemblage."""
    doc = TDocStd_Document(TCollection_ExtendedString("MDTV-XCAF"))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    reader.SetColorMode(True)
    if reader.ReadFile(path) != IFSelect_RetDone:
        raise IOError(f"Lecture STEP impossible : {path}")
    reader.Transfer(doc)
    stool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    ctool = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    out = []

    def walk(label, loc, name, color):
        if XCAFDoc_ShapeTool.IsAssembly_s(label):
            comps = TDF_LabelSequence()
            XCAFDoc_ShapeTool.GetComponents_s(label, comps, False)
            for i in range(1, comps.Length() + 1):
                comp = comps.Value(i)
                ref = TDF_Label()
                XCAFDoc_ShapeTool.GetReferredShape_s(comp, ref)
                cloc = XCAFDoc_ShapeTool.GetLocation_s(comp)
                cname = _label_name(comp) or _label_name(ref)
                shp = XCAFDoc_ShapeTool.GetShape_s(ref)
                ccol = _label_color(ctool, comp, shp) or color
                walk(ref, loc.Multiplied(cloc), cname, ccol)
        else:
            shp = XCAFDoc_ShapeTool.GetShape_s(label)
            if shp.IsNull():
                return
            col = _label_color(ctool, label, shp) or color
            nm = _label_name(label) or name
            out.append((nm, shp.Moved(loc), col))

    free = TDF_LabelSequence()
    stool.GetFreeShapes(free)
    for i in range(1, free.Length() + 1):
        lab = free.Value(i)
        walk(lab, TopLoc_Location(), _label_name(lab), None)
    return out


def _read_plain(path):
    reader = STEPControl_Reader()
    if reader.ReadFile(path) != IFSelect_RetDone:
        raise IOError(f"Lecture STEP impossible : {path}")
    reader.TransferRoots()
    return [("", reader.OneShape(), None)]


def _solids(shape):
    exp = TopExp_Explorer(shape, TopAbs_SOLID)
    res = []
    while exp.More():
        res.append(exp.Current())
        exp.Next()
    return res


def face_feature(face) -> FaceFeature:
    surf = BRepAdaptor_Surface(face, True)
    t = surf.GetType()
    rev = face.Orientation() == TopAbs_REVERSED

    def v(p):
        return np.array([p.X(), p.Y(), p.Z()], float)

    if t == GeomAbs_Plane:
        pl = surf.Plane()
        n = v(pl.Axis().Direction())
        if rev:
            n = -n
        # point du plan : centre des sommets de la face (rempli plus tard) -> origine du plan
        return FaceFeature("plan", v(pl.Location()) * MM, n)
    if t == GeomAbs_Cylinder:
        c = surf.Cylinder()
        return FaceFeature("cylindre", v(c.Axis().Location()) * MM, v(c.Axis().Direction()), c.Radius() * MM)
    if t == GeomAbs_Cone:
        c = surf.Cone()
        return FaceFeature("cone", v(c.Apex()) * MM, v(c.Axis().Direction()), c.RefRadius() * MM)
    if t == GeomAbs_Sphere:
        s = surf.Sphere()
        return FaceFeature("sphere", v(s.Location()) * MM, None, s.Radius() * MM)
    if t == GeomAbs_Torus:
        s = surf.Torus()
        return FaceFeature("tore", v(s.Axis().Location()) * MM, v(s.Axis().Direction()), s.MajorRadius() * MM)
    return FaceFeature("autre", np.zeros(3), None)


def _mesh_shape(shape, deflection):
    BRepMesh_IncrementalMesh(shape, deflection, False, 0.35, True)
    faces = []
    exp = TopExp_Explorer(shape, TopAbs_FACE)
    while exp.More():
        faces.append(_to_face(exp.Current()))
        exp.Next()
    verts, tris, tface, feats = [], [], [], []
    off = 0
    for fi0, face in enumerate(faces):
        fi = fi0 + 1
        feats.append(face_feature(face))
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, loc)
        if tri is None:
            continue
        trsf = loc.Transformation()
        nb = tri.NbNodes()
        pts = np.empty((nb, 3))
        for k in range(1, nb + 1):
            p = tri.Node(k).Transformed(trsf)
            pts[k - 1] = (p.X(), p.Y(), p.Z())
        rev = face.Orientation() == TopAbs_REVERSED
        tt = np.empty((tri.NbTriangles(), 3), int)
        for k in range(1, tri.NbTriangles() + 1):
            a, b, c = tri.Triangle(k).Get()
            tt[k - 1] = (a, c, b) if rev else (a, b, c)
        verts.append(pts)
        tris.append(tt - 1 + off)
        tface.append(np.full(len(tt), fi - 1))
        off += nb
    if not verts:
        return np.zeros((0, 3)), np.zeros((0, 3), int), np.zeros(0, int), feats
    return (np.vstack(verts) * MM, np.vstack(tris), np.concatenate(tface), feats)


def edge_feature(curve) -> FaceFeature:
    t = curve.GetType()

    def v(p):
        return np.array([p.X(), p.Y(), p.Z()], float)
    if t == GeomAbs_Line:
        ln = curve.Line()
        p = curve.Value(curve.FirstParameter())
        return FaceFeature("droite", v(p) * MM, v(ln.Direction()))
    if t == GeomAbs_Circle:
        c = curve.Circle()
        return FaceFeature("cercle", v(c.Location()) * MM, v(c.Axis().Direction()), c.Radius() * MM)
    return FaceFeature("courbe", np.zeros(3), None)


def _mesh_edges(shape):
    emap = _ShapeMap()
    TopExp.MapShapes_s(shape, TopAbs_EDGE, emap)
    pts, segs, segedge, feats = [], [], [], []
    off = 0
    for k in range(1, emap.Extent() + 1):
        e = _to_edge(emap.FindKey(k))
        try:
            c = BRepAdaptor_Curve(e)
        except Exception:
            feats.append(FaceFeature("courbe", np.zeros(3), None))
            continue
        f = edge_feature(c)
        feats.append(f)
        n = 2 if f.kind == "droite" else (64 if f.kind == "cercle" else 32)
        u = np.linspace(c.FirstParameter(), c.LastParameter(), n)
        P = np.array([[q.X(), q.Y(), q.Z()] for q in (c.Value(x) for x in u)]) * MM
        pts.append(P)
        segs.append(np.column_stack([np.arange(n - 1), np.arange(1, n)]) + off)
        segedge.append(np.full(n - 1, k - 1))
        off += n
    if not pts:
        return np.zeros((0, 3)), np.zeros((0, 2), int), np.zeros(0, int), feats
    return np.vstack(pts), np.vstack(segs), np.concatenate(segedge), feats


def _mass(shape):
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, props)
    vol = props.Mass()
    c = props.CentreOfMass()
    m = props.MatrixOfInertia()   # au centre de gravité, masse volumique 1
    I = np.array([[m.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)])
    return abs(vol) * MM ** 3, np.array([c.X(), c.Y(), c.Z()]) * MM, np.sign(vol or 1) * I * MM ** 5


def load_step(path: str, split_solids: bool = True) -> list[PartData]:
    """Charge un fichier STEP et renvoie la liste des pièces."""
    path = os.path.abspath(path)
    try:
        items = _read_xcaf(path)
    except Exception:
        items = []
    if not items:
        items = _read_plain(path)

    # Fichier mono-pièce contenant plusieurs solides : on sépare
    if split_solids and len(items) == 1:
        sols = _solids(items[0][1])
        if len(sols) > 1:
            base = items[0][0] or os.path.splitext(os.path.basename(path))[0]
            items = [(f"{base}_{k + 1}", s, items[0][2]) for k, s in enumerate(sols)]

    # taille globale pour la finesse du maillage
    box = Bnd_Box()
    for _, s, _ in items:
        BRepBndLib.Add_s(s, box)
    pmin, pmax = box.CornerMin(), box.CornerMax()
    diag = float(np.linalg.norm([pmax.X() - pmin.X(), pmax.Y() - pmin.Y(), pmax.Z() - pmin.Z()])) or 1.0

    parts = []
    stem = os.path.splitext(os.path.basename(path))[0]
    for k, (name, shape, col) in enumerate(items):
        V, T, TF, feats = _mesh_shape(shape, diag * 0.002)
        if len(T) == 0:
            continue
        EP, ES, SE, efeats = _mesh_edges(shape)
        vol, com, I = _mass(shape)
        if vol < 1e-15:   # surface sans volume : CdG au centre des sommets
            com = V.mean(axis=0)
            I = np.eye(3) * 1e-12
        parts.append(PartData(name=name or f"{stem}_{k + 1}",
                              color=col or PALETTE[k % len(PALETTE)],
                              vertices=V, triangles=T, tri_face=TF, features=feats,
                              volume=vol, com=com, inertia_unit=I, edge_points=EP, edge_segments=ES,
                              seg_edge=SE, edge_features=efeats))
    # noms uniques
    seen = {}
    for p in parts:
        if p.name in seen:
            seen[p.name] += 1
            p.name = f"{p.name}_{seen[p.name]}"
        else:
            seen[p.name] = 1
    return parts
