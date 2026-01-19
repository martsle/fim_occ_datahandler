from typing import TYPE_CHECKING, List

from OCC.Core import gp, Geom, BRepBuilderAPI, BRepAlgoAPI, TopoDS, TopAbs, GeomAPI, GeomAdaptor, GeomConvert, GeomAbs, BRepTools, BRepExtrema, TopExp, ShapeAnalysis
from OCC.Core.BRep import BRep_Tool
from OCC.Core.TopTools import TopTools_IndexedDataMapOfShapeListOfShape
import math

if TYPE_CHECKING:
    from ..fimdata import BuiltElement
    from ..imex import FIMgraphConnection
    from ..geometry import Geometry, Plane, Axis3D, AdvancedBrep, AdvancedFace, Surface
    from neo4j.graph import Node


class Slicer:
    """
    Base class for slicing operations on a solid geometry.
    """
    def __init__(self, component: 'BuiltElement', FIMconnection: 'FIMgraphConnection', context: 'str' = 'Fabrication') -> None:
        """ Initialize the slicer with a component and FIM connection.
        :param component: The component to slice.
        :type component: BuiltElement
        :param FIMconnection: The connection to the FIM database.
        :type FIMconnection: FIMgraphConnection
        :param context: The context for the slicing operation.
        :type context: str
        """
        self._Component = component
        self._FIMconnection = FIMconnection
        self._context = context
        self._componentCircumference: List['AdvancedFace'] = self.sortComponentCircumference()
        self._analyser = ShapeAnalysis.ShapeAnalysis_ShapeContents()
    
    @property
    def solid(self) -> 'AdvancedBrep':
        """
        Get the solid representation of the component.
        """
        return self._Component.getRepresentation("Body")
    
    @property
    def bottomSurface(self) -> 'Surface':
        """
        Get the bottom surface of the solid.
        There should be a single bottom surface.
        """
        bs: 'AdvancedFace' = self._Component.getRepresentation('BottomSurface')[0]
        if bs:
            return bs.BasisSurface
        else:
            raise ValueError("Bottom surface does not exist.")

    @property
    def baseCF(self) -> 'Axis3D':
        """
        Get the base coordinate frame of the component.
        """
        return self.bottomSurface.Position

    def sortComponentCircumference(self) -> 'List[AdvancedFace]':
        """
        Get the circumference of the component.
        """
        topface: AdvancedFace = self._Component.getRepresentation('TopSurface')[0] # there is always just one top surface
        insideFaces: List[AdvancedFace] = [f for f in self._Component.getRepresentation('InsideSurfaces')]
        outsideFaces: List[AdvancedFace] = [f for f in self._Component.getRepresentation('OutsideSurfaces')]
        sideFaces: List[AdvancedFace] = [f for f in self._Component.getRepresentation('SideSurfaces')]
        openingFaces: List[AdvancedFace] = [f for f in self._Component.getRepresentation('OpeningSurfaces')]

        firstEdge = topface.adjacentEdge(sideFaces[0])

        circumference = [sideFaces[0]]
        fTypes = ['s']

        currentEdge = topface.nextEdge(firstEdge)
        while currentEdge != firstEdge:
            sF = currentEdge.adjacentFace(sideFaces)
            if sF:
                circumference.append(sF)
                fTypes.append('s')
                sideFaces.remove(sF)
                currentEdge = topface.nextEdge(currentEdge)
                continue
            inF = currentEdge.adjacentFace(insideFaces)
            if inF:
                circumference.append(inF)
                fTypes.append('i')
                insideFaces.remove(inF)
                currentEdge = topface.nextEdge(currentEdge)
                continue
            outF = currentEdge.adjacentFace(outsideFaces)
            if outF:
                circumference.append(outF)
                fTypes.append('o')
                outsideFaces.remove(outF)
                currentEdge = topface.nextEdge(currentEdge)
                continue
        
        for f in openingFaces:
            distTool = BRepExtrema.BRepExtrema_ExtFF(topface, f)
            if not distTool.IsParallel():
                circumference.append(f)
                fTypes.append('z')

        return circumference

    def _SurfaceAtLevel(self, level: float) -> 'Geometry':
        pass

    def sliceALL(self, dh: float = 0.01) -> 'Geometry':
        """ 
        Slice the solid at all levels defined by the slicing height `dh`.
        """
        h = self.solid.zDimension
        n = int(h / dh)
        slices = []
        for i in range(n):
            level = (i+1) * dh
            surface = self._SurfaceAtLevel(level)
            c_slice = self.sliceBySurface(surface)
            #cleaned_slice = self.cleanUpSlice(c_slice)

            if c_slice is not None:
                slices.append(c_slice)
        return slices


    def sliceBySurface(self, surf: 'Surface'):
        """
        Slice the solid using a specific surface.
        """
        return None
    
    def cleanUpSlice(self, c_slice: 'TopoDS.TopoDS_Compound') -> 'Geometry':
        """
        Sort the curves within the slices. ## TODO: implement for multiple sections!
        A slice can only contain edges and vertices.
        """
        content = []
        it = TopoDS.TopoDS_Iterator(c_slice)
        while it.More():
            if it.Value().ShapeType() == TopAbs.TopAbs_EDGE:
                edge = it.Value()
                curve, first, last = BRep_Tool.Curve(edge)
                content.append(edge)
            else:
                print("Ignoring shape of type:", it.Value().ShapeType())
            it.Next()
        return

    def createSliceSemantics(self, level: float, layerNumber: int, sectionCount: int) -> 'Node':
        """
        Create a semantic node for the slice at the specified level.
        """
        sliceNode = self._FIMconnection.createPrintingSlice(level, layerNumber, sectionCount)
        return sliceNode
    
    @staticmethod
    def dir2list(direction: 'gp.gp_Dir') -> List[float]:
        """
        Convert a gp.gp_Dir to a list of floats.
        """
        return [direction.X(), direction.Y(), direction.Z()]
    
    @staticmethod
    def vec2list(vector: 'gp.gp_Vec') -> List[float]:
        """
        Convert a gp.gp_Vec to a list of floats.
        """
        return [vector.X(), vector.Y(), vector.Z()]
    
    @staticmethod
    def pnt2list(point: 'gp.gp_Pnt') -> List[float]:
        """
        Convert a gp.gp_Pnt to a list of floats.
        """
        return [point.X(), point.Y(), point.Z()]

class PlanarSlicer(Slicer):
    def __init__(self, component: 'BuiltElement', FIMconnection: 'FIMgraphConnection'): 
        super().__init__(component, FIMconnection)

    def _SurfaceAtLevel(self, level: float) -> 'Plane':
        """
        Get a planar surface at the specified level.
        """
        planePosition = self.baseCF.Translated(gp.gp_Vec(0, 0, level))
        #planePosition.Rotate(gp.gp.OY(), 1/180*math.pi)
        if planePosition is None:
            raise ValueError("Position is not set for the bottom surface.")
        
        data = {
            'Location': self.pnt2list(planePosition.Location()),
            'Axis': self.dir2list(planePosition.Direction()),
            'RefDirection': self.dir2list(planePosition.XDirection())}
        plane = self._FIMconnection.createSlicingPlane(data)
        

        # Create a plane at the specified level
        return plane
    
    def sliceBySurface(self, surf: 'Plane'):
        """
        Slice the solid at a specific level.
        """
        curves = []
        verticeCoords = []
        face = BRepBuilderAPI.BRepBuilderAPI_MakeFace(surf.Pln()).Face()
        for cFace in self._componentCircumference:
            brbcut = BRepAlgoAPI.BRepAlgoAPI_Section(cFace, face)
            brbcut.ComputePCurveOn1(True)
            brbcut.ComputePCurveOn2(True)
            brbcut.Approximation(True)
            brbcut.Build()
            sliceSrf = brbcut.Shape()
            it = TopoDS.TopoDS_Iterator(sliceSrf)
            self._analyser.Perform(sliceSrf)
            #print(f"Slice analysis: {self._analyser.NbEdges()} edges, {self._analyser.NbVertices()} vertices.")
            while it.More():
                if it.Value().ShapeType() == TopAbs.TopAbs_EDGE:
                    edge = it.Value()
                    curve, first, last = BRep_Tool.Curve(edge)
                    adaptor = GeomAdaptor.GeomAdaptor_Curve(curve)
                    if adaptor.GetType() == GeomAbs.GeomAbs_BSplineCurve:
                        """
                        try to convert the BSpline curve to a circle or ellipse.
                        """
                        converter = GeomConvert.GeomConvert_CurveToAnaCurve()
                        c = converter.ComputeCircle(curve, 1E-5, first, last)
                        if not isinstance(c[0], Geom.Geom_Curve):
                            c = converter.ComputeEllipse(curve, 1E-5, first, last)
                        if isinstance(c[0], Geom.Geom_Curve):
                            p1 = c[0].Value(c[1])
                            p2 = c[0].Value(c[2])
                            v1 = BRepBuilderAPI.BRepBuilderAPI_MakeVertex(p1).Vertex()
                            v2 = BRepBuilderAPI.BRepBuilderAPI_MakeVertex(p2).Vertex()
                            edge = BRepBuilderAPI.BRepBuilderAPI_MakeEdge(c[0], v1, v2).Edge()
                    elif adaptor.GetType() != GeomAbs.GeomAbs_Line and adaptor.GetType() != GeomAbs.GeomAbs_Circle:
                        print(f"Unsupported curve type: {adaptor.GetType()}")
                    if edge:
                        edgeIter = TopoDS.TopoDS_Iterator(edge)
                        while edgeIter.More():
                            v = edgeIter.Value()
                            if v.ShapeType() == TopAbs.TopAbs_VERTEX:
                                verticeCoords.append(BRep_Tool.Pnt(v))
                            edgeIter.Next()
                        curves.append(edge)
                    else:
                        print("No edge found in the slice.")
                else:
                    print("Ignoring shape of type:", it.Value().ShapeType())
                it.Next()

        return curves
    

class OffsetSurfaceSlicer(Slicer):
    def __init__(self, component: 'BuiltElement', FIMconnection: 'FIMgraphConnection'):
        super().__init__(component, FIMconnection)

    def _SurfaceAtLevel(self, level: float) -> 'Surface':
        """
        Get an offset surface at the specified level.
        """
        baseSurface = self.bottomSurface
        if baseSurface is None:
            raise ValueError("Base surface is not defined.")
        
        # Create an offset surface at the specified level
        return baseSurface.Translated(gp.gp_Vec(0, 0, level))