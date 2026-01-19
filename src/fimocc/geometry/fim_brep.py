from abc import ABC, abstractmethod
from typing import Union, List
import numpy as np
from numpy.typing import NDArray
from neo4j.graph import Node
from OCC.Core.BRep import BRep_Builder
from OCC.Core.TopoDS import TopoDS_Solid, TopoDS_Shell, TopoDS_Face, TopoDS_Edge, TopoDS_Vertex
from OCC.Core import Geom, GeomLProp, TopLoc
from OCC.Core import BRepGProp, GProp, BRepCheck, ShapeFix, BRep, BRepBuilderAPI, BRepBndLib, Bnd, BRepLib
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire, BRepBuilderAPI_MakeFace, BRepBuilderAPI_Sewing, BRepBuilderAPI_MakeSolid
from OCC.Core.TopAbs import TopAbs_FORWARD, TopAbs_REVERSED
from OCC.Core.BRepCheck import BRepCheck_NoError
from OCC.Core import gp, BRepPrimAPI

from .fim_surface import Plane, SurfaceOfLinearExtrusion, SurfaceOfRevolution, NurbsSurface
from .fim_base_geometry import Point
from .fim_curve import Curve
from ..utilities import ProxyNode, createGraphDict

class Shape(ABC):
    def __init__(self):
        self._ifcData: Node | ProxyNode = ProxyNode()
        self._scaledBy: float = 1.0
        self._translatedBy: NDArray[np.float64] = np.zeros((3,))

    #region properties
    @property
    def element_id(self) -> str:
        return self._ifcData.element_id
    #endregion

    #region methods
    def registerIFCdata(self, ifcData: Node | ProxyNode) -> None:
        """Register the IFC data node with this geometry."""
        self._ifcData = ifcData
    
    @abstractmethod
    def scaleTo(self, targetScale: float) -> bool:
        """Scale the geometry to a target scale."""
        if self._scaledBy == targetScale:
            return True # No scaling needed
        
        assert targetScale > 0, "Scale factor must be greater than zero."
        self._scaledBy = targetScale
        return False

    @abstractmethod
    def translateTo(self, targetOffset: NDArray[np.float64]) -> bool:
        """Translate the geometry to a target offset."""
        if np.array_equal(self._translatedBy, targetOffset):
            return True # No translation needed
        
        assert targetOffset.shape == (3,), "Translation offset must be a 3-dimensional vector."
        self._translatedBy = targetOffset
        return False

    @classmethod
    def setPrecision(cls, precision: float) -> None:
        BRepBuilderAPI.brepbuilderapi.Precision(precision)
    
    @classmethod
    @abstractmethod
    def byGraphDict(cls, record: dict) -> 'Shape':
        pass
    #endregion

class Vertex(Shape, TopoDS_Vertex):
    def __init__(self, pnt: 'Point', tolerance: float = 1E-5) -> None:
        super().__init__()
        TopoDS_Vertex.__init__(self)
        self._VertexGeometry = pnt
        brb = BRep_Builder()
        brb.MakeVertex(self, self._VertexGeometry, tolerance)

    #region properties
    @property
    def point(self) -> Point:
        return self._VertexGeometry
    #endregion

    def scaleTo(self, targetScale: float) -> bool:
        """Scale the vertex to a target scale."""
        if super().scaleTo(targetScale):
            return True  # No scaling needed

        self._VertexGeometry.scaleTo(targetScale)
        brb = BRep_Builder()
        brb.UpdateVertex(self, self._VertexGeometry, 1E-5)
    
    def translateTo(self, targetOffset: NDArray[np.float64]) -> bool:
        """Translate the vertex to a target offset."""
        if super().translateTo(targetOffset):
            return True  # No translation needed
        
        self._VertexGeometry.translateTo(targetOffset)
        brb = BRep_Builder()
        brb.UpdateVertex(self, self._VertexGeometry, 1E-5)

    @classmethod
    def byGraphDict(cls, record: dict) -> 'Shape':
        cObj = cls(
            createGraphDict(Point, record['VertexGeometry'])
        )
        cObj.registerIFCdata(record['ifcData'])
        return cObj

class EdgeCurve(Shape, TopoDS_Edge):
    def __init__(self, startVtx: 'Vertex', endVtx: 'Vertex', edgeGeometry: 'Curve', sameSense: bool) -> None:
        super().__init__()
        TopoDS_Edge.__init__(self)
        self._EdgeStart: Vertex = startVtx
        self._EdgeEnd: Vertex = endVtx
        self._EdgeGeometry: Curve = edgeGeometry
        self._SameSense: bool = sameSense
        edge = BRepBuilderAPI_MakeEdge(self._EdgeGeometry, self.EdgeStart, self.EdgeEnd).Edge()
        self.TShape(edge.TShape())
        self.Orientation(edge.Orientation())

    #region properties
    @property
    def EdgeStart(self) -> Vertex:
        return self._EdgeStart
    
    @property
    def EdgeEnd(self) -> Vertex:
        return self._EdgeEnd
    
    @property
    def EdgeGeometry(self) -> Curve:
        if self._SameSense:
            return self._EdgeGeometry
        else:
            return self._EdgeGeometry.Reversed()
    #endregion

    def scaleTo(self, targetScale: float) -> bool:
        """Scale the edge curve to a target scale."""
        if super().scaleTo(targetScale):
            return True  # No scaling needed
        
        self._EdgeStart.scaleTo(targetScale)
        self._EdgeEnd.scaleTo(targetScale)
        self._EdgeGeometry.scaleTo(targetScale)
        edge = BRepBuilderAPI_MakeEdge(self._EdgeGeometry, self.EdgeStart, self.EdgeEnd).Edge()
        self.TShape(edge.TShape())
        self.Orientation(edge.Orientation())
        return False

    def translateTo(self, targetOffset: NDArray[np.float64]) -> bool:
        """Translate the edge curve to a target offset."""
        if super().translateTo(targetOffset):
            return True  # No translation needed
        
        self._EdgeStart.translateTo(targetOffset)
        self._EdgeEnd.translateTo(targetOffset)
        self._EdgeGeometry.translateTo(targetOffset)
        edge = BRepBuilderAPI_MakeEdge(self._EdgeGeometry, self.EdgeStart, self.EdgeEnd).Edge()
        self.TShape(edge.TShape())
        self.Orientation(edge.Orientation())

    @classmethod
    def byGraphDict(cls, record: dict) -> 'Shape':
        cObj = cls(
            createGraphDict(Vertex, record['EdgeStart']),
            createGraphDict(Vertex, record['EdgeEnd']),
            Curve.byGraphType(record['EdgeGeometry']),
            record['SameSense']
        )
        cObj.registerIFCdata(record['ifcData'])
        return cObj

class OrientedEdge(Shape, TopoDS_Edge):
    def __init__(self, edgeElement: 'EdgeCurve', orientation: bool) -> None:
        super().__init__()
        TopoDS_Edge.__init__(self)
        self._EdgeElement: EdgeCurve = edgeElement
        self._Orientation: bool = orientation
        self.TShape(self._EdgeElement.TShape())
        if self._Orientation:
            self.Orientation(self._EdgeElement.Orientation())
        else:
            self.Orientation(TopAbs_REVERSED if self._EdgeElement.Orientation() == TopAbs_FORWARD else TopAbs_FORWARD)

    #region properties
    @property
    def EdgeStart(self) -> Vertex:
        if self._Orientation:
            return self._EdgeElement.EdgeStart
        else:
            return self._EdgeElement.EdgeEnd
    
    @property
    def EdgeEnd(self) -> Vertex:
        if self._Orientation:
            return self._EdgeElement.EdgeEnd
        else:
            return self._EdgeElement.EdgeStart
    
    @property
    def EdgeElement(self) -> EdgeCurve:
        """
        Get the edge element of the oriented edge.
        """
        return self._EdgeElement

    @property
    def geometry(self) -> Curve:
        if self._Orientation:
            return self._EdgeElement.EdgeGeometry
        else:
            return self._EdgeElement.EdgeGeometry.Reversed()
    #endregion

    #region methods
    def adjacentFace(self, faceList: List['AdvancedFace']) -> 'AdvancedFace':
        """
        Check if this oriented edge is adjacent to any face in the given list.
        """
        for face in faceList:
            if face.isAdjacentEdge(self):
                return face
        return None
    
    def scaleTo(self, targetScale: float) -> bool:
        """Scale the oriented edge to a target scale."""
        if super().scaleTo(targetScale):
            return True  # No scaling needed
        
        self._EdgeElement.scaleTo(targetScale)
        self.TShape(self._EdgeElement.TShape())
        if self._Orientation:
            self.Orientation(self._EdgeElement.Orientation())
        else:
            self.Orientation(TopAbs_REVERSED if self._EdgeElement.Orientation() == TopAbs_FORWARD else TopAbs_FORWARD)
        return False

    def translateTo(self, targetOffset: NDArray[np.float64]):
        """Translate the oriented edge to a target offset."""
        if super().translateTo(targetOffset):
            return True  # No translation needed
        
        self._EdgeElement.translateTo(targetOffset)
        self.TShape(self._EdgeElement.TShape())
        if self._Orientation:
            self.Orientation(self._EdgeElement.Orientation())
        else:
            self.Orientation(TopAbs_REVERSED if self._EdgeElement.Orientation() == TopAbs_FORWARD else TopAbs_FORWARD)
        return False

    @classmethod
    def byGraphDict(cls, record: dict) -> 'Shape':
        cObj = cls(
            createGraphDict(EdgeCurve, record['EdgeElement']),
            record['Orientation']
        )
        cObj.registerIFCdata(record['ifcData'])
        return cObj
    #endregion

class AdvancedFace(Shape, TopoDS_Face):
    def __init__(self) -> None:
        super().__init__()
        TopoDS_Face.__init__(self)

        self._BasisSurface: Union[Plane, SurfaceOfLinearExtrusion, SurfaceOfRevolution, NurbsSurface] = None
        self._Bounds: List[List[OrientedEdge]] = []
    
    #region properties
    @property
    def BasisSurface(self) -> Union[Plane, SurfaceOfLinearExtrusion, SurfaceOfRevolution, NurbsSurface]:
        return self._BasisSurface
    
    @BasisSurface.setter
    def BasisSurface(self, surface: Union[Plane, SurfaceOfLinearExtrusion, SurfaceOfRevolution, NurbsSurface]) -> None:
        self._BasisSurface = surface

    @property
    def area(self) -> float:
        prop = GProp.GProp_GProps()
        BRepGProp.brepgprop.SurfaceProperties(self, prop)
        return prop.Mass()
    
    @property
    def surface(self) -> Geom.Geom_Surface:
        return BRep.BRep_Tool.Surface(self)
    #endregion

    #region methods
    def addBound(self, bound: List[OrientedEdge]) -> None:
        """
        Adds a boundary to the face.

        Args:
            bound (List[OrientedEdge]): The boundary to be added.
        """
        self._Bounds.append(bound)
    
    def adjacentEdge(self, other: 'AdvancedFace') -> 'OrientedEdge':
        """
        Check if this face is adjacent to another oriented edge.
        """
        for bound in self._Bounds:
            for edge in bound:
                for otherBound in other._Bounds:
                    for otherEdge in otherBound:
                        if edge.EdgeElement == otherEdge.EdgeElement:
                            return edge
        return None

    def isAdjacentEdge(self, edge: OrientedEdge) -> bool:
        """
        Check if the given edge is adjacent to this face.
        """
        for bound in self._Bounds:
            for e in bound:
                if e.EdgeElement == edge.EdgeElement:
                    return True
        return False

    def nextEdge(self, edge: OrientedEdge) -> OrientedEdge:
        """
        Get the next oriented edge in the boundary of this face.
        """
        for bound in self._Bounds:
            for e in bound:
                if edge.EdgeEnd == e.EdgeStart:
                    return e
        raise ValueError("Edge not found in the face boundaries.")

    def normalAtParameter(self, u: float, v: float) -> NDArray[np.float64]:
        lprop = GeomLProp.GeomLProp_SLProps(self.surface, u, v, 1, 0.001)
        normal = lprop.Normal()
        return np.array([normal.X(), normal.Y(), normal.Z()])

    # def defineSurface(self, surface: Union[Plane, SurfaceOfLinearExtrusion, SurfaceOfRevolution, NurbsSurface]) -> None:
    #     """
    #     Defines the surface of the face.

    #     Args:
    #         surface (Union[Plane, SurfaceOfLinearExtrusion, SurfaceOfRevolution, NurbsSurface]): The surface to be defined.
    #     """
    #     self._BasisSurface = surface
    
    def make(self) -> None:
        """
        Creates the face using the defined surface and boundaries.
        """
        # Check if the basis surface and boundaries are defined.
        assert self._BasisSurface is not None, "Basis surface is not defined."
        assert len(self._Bounds) > 0, "No boundaries defined for the face."

        # Create a wire for outer boundary (first bound in self._Bounds).
        wb = BRepBuilderAPI_MakeWire()
        for e in self._Bounds[0]:
            wb.Add(e)
            test = BRepLib.breplib.BuildCurve3d(e)
            if not test:
                raise RuntimeError(f"Failed to build 3D curve for edge {e}.")
        outerBound = wb.Wire()  # Finalize the wire.
        wirefix = ShapeFix.ShapeFix_Wire()
        wirefix.Load(outerBound)
        wirefix.SetSurface(self._BasisSurface)
        wirefix.SetPrecision(1E-4)
        wirefix.Perform()
        self._wire = wirefix.WireAPIMake()

        # Create a wire for inner boundaries (if any).
        innerWires = []
        for bound in self._Bounds[1:]:
            wb = BRepBuilderAPI_MakeWire()
            for e in bound:
                wb.Add(e)
                test = BRepLib.breplib.BuildCurve3d(e)
                #e.Orientation(TopAbs_FORWARD)
                if not test:
                    raise RuntimeError(f"Failed to build 3D curve for edge {e}.")
            wirefix = ShapeFix.ShapeFix_Wire()
            wirefix.Load(wb.Wire())
            wirefix.SetSurface(self._BasisSurface)
            wirefix.SetPrecision(1E-4)
            wirefix.Perform()
            innerWires.append(wirefix.WireAPIMake())
        
        # Create the face using the basis surface and the outer boundary wire.
        faceMaker = BRepBuilderAPI_MakeFace(self._BasisSurface, self._wire, True)
        faceMaker.Build()
        for innerWire in innerWires:
            faceMaker.Add(innerWire)
        if not faceMaker.IsDone():
            raise RuntimeError("Failed to create face from basis surface and outer boundary wire.")
        face = faceMaker.Face()
        fixer = ShapeFix.ShapeFix_Face(face)
        fixer.Perform()
        face = fixer.Face()
        self.TShape(face.TShape())  # Set the shape of the face.
        self.Orientation(face.Orientation())  # Set the orientation of the face.
    
    def scaleTo(self, targetScale: float) -> bool:
        """Scale the face to a target scale."""
        if super().scaleTo(targetScale):
            return True  # No scaling needed
        
        self._BasisSurface.scaleTo(targetScale)
        for bound in self._Bounds:
            for edge in bound:
                edge.scaleTo(targetScale)
        self.make()
        return False

    def translateTo(self, targetOffset: NDArray[np.float64]) -> bool:
        """Translate the face to a target offset."""
        if super().translateTo(targetOffset):
            return True  # No translation needed
        
        self._BasisSurface.translateTo(targetOffset)
        for bound in self._Bounds:
            for edge in bound:
                edge.translateTo(targetOffset)
        self.make()
        return False

    @classmethod
    def byGraphDict(cls, record: dict) -> 'Shape':
        cObj = cls()
        cObj.registerIFCdata(record['ifcData'])
        return cObj
    #endregion

class ClosedShell(Shape, TopoDS_Shell):
    def __init__(self) -> None:
        super().__init__()
        TopoDS_Shell.__init__(self)
        self._CfsFaces: List[AdvancedFace] = []
    
    #region properties
    @property
    def isClosed(self) -> bool:
        return BRepCheck.BRepCheck_Shell(self).Closed() == BRepCheck_NoError
    #endregion

    #region methods
    def addFace(self, face: AdvancedFace) -> None:
        self._CfsFaces.append(face)

    def fix(self, precision = 1E-4) -> None:
        fixer = ShapeFix.ShapeFix_Shell(self)
        fixer.SetPrecision(precision)
        fixer.Perform()
        shell = fixer.Shell()
        self.TShape(shell.TShape())
        self.Orientation(shell.Orientation())
        print(f"shell is now closed? {self.isClosed}")

    def scaleTo(self, targetScale: float) -> bool:
        """Scale the shell to a target scale."""
        if super().scaleTo(targetScale):
            return True
          # No scaling needed
        for f in self._CfsFaces:
            f.scaleTo(targetScale)
        self.sew()
        return False

    def sew(self) -> None:
        sewer = BRepBuilderAPI_Sewing(1E-5)
        for n,f in enumerate(self._CfsFaces):
            sewer.Add(f)
        sewer.Perform()
        sewer.Dump()
        shell = sewer.SewedShape()
        self.TShape(shell.TShape())
        self.Orientation(shell.Orientation())
        if not self.isClosed:
            self.fix()
        
    def translateTo(self, targetOffset: NDArray[np.float64]) -> bool:
        """Translate the shell to a target offset."""
        if super().translateTo(targetOffset):
            return True  # No translation needed
        
        for f in self._CfsFaces:
            f.translateTo(targetOffset)
        self.sew()
        return False
    
    @classmethod
    def byGraphDict(cls, record: dict) -> 'Shape':
        cObj = cls()
        cObj.registerIFCdata(record['ifcData'])
        return cObj
    #endregion

class AdvancedBrep(Shape, TopoDS_Solid):
    def __init__(self, shell: 'ClosedShell') -> None:
        super().__init__()
        TopoDS_Solid.__init__(self)
        self._Outer: ClosedShell = shell
        self._BB = Bnd.Bnd_Box()
        #self.obb = Bnd.Bnd_OBB()
    
    #region properties
    @property
    def Outer(self) -> ClosedShell:
        return self._Outer
    
    @property
    def Volume(self) -> float:
        """
        Get the volume of the solid.
        """
        prop = GProp.GProp_GProps()
        BRepGProp.brepgprop.VolumeProperties(self, prop, 0.001)
        return prop.Mass()

    @property
    def zDimension(self) -> float: # TODO: fix confused zDirection!
        """
        Get the z-dimension of the solid.
        """
        return self._BB.CornerMax().Z() - self._BB.CornerMin().Z()

    #region methods
    def addFace(self, face: AdvancedFace) -> None:
        self._Outer.addFace(face)
    
    def getAABBcorners(self) -> List['Point']:
        """
        Returns the corner coordinates of the axis-aligned bounding box of the solid as a list of two Points: [min_corner, max_corner].
        """
        aBndBox = Bnd.Bnd_Box()
        BRepBndLib.brepbndlib.Add(self, aBndBox)
        return [Point([aBndBox.CornerMin().X(), aBndBox.CornerMin().Y(), aBndBox.CornerMin().Z()]),
                Point([aBndBox.CornerMax().X(), aBndBox.CornerMax().Y(), aBndBox.CornerMax().Z()])]
    
    def getOrientedBoundingBox(self) -> NDArray[np.float64]:
        """
        Returns the bounding box of the solid as an array of 6 floats: [xmin, xmax, ymin, ymax, zmin, zmax].
        """
        aBaryCenter = gp.gp_Pnt(self.obb.Center())
        aXDir = gp.gp_Vec(self.obb.XDirection())
        aYDir = gp.gp_Vec(self.obb.YDirection())
        aZDir = gp.gp_Vec(self.obb.ZDirection())
        aHalfX = self.obb.XHSize()
        aHalfY = self.obb.YHSize()
        aHalfZ = self.obb.ZHSize()

        aBaryCenter.Translate(aXDir.Scaled(-aHalfX))
        aBaryCenter.Translate(aYDir.Scaled(-aHalfY))
        aBaryCenter.Translate(aZDir.Scaled(-aHalfZ))

        anAxes = gp.gp_Ax2(aBaryCenter, gp.gp_Dir(aZDir), gp.gp_Dir(aXDir))
        return BRepPrimAPI.BRepPrimAPI_MakeBox(anAxes, 2.0 * aHalfX, 2.0 * aHalfY, 2.0 * aHalfZ).Shape()
    
    def make(self) -> None:
        solidBuilder = BRepBuilderAPI_MakeSolid(self._Outer)
        if not solidBuilder.IsDone():
            raise RuntimeError("Failed to create solid from outer shell.")
        fixer = ShapeFix.ShapeFix_Solid(solidBuilder.Solid())
        fixer.SetPrecision(1E-5)
        fixer.Perform()
        solid = fixer.Solid()
        self.TShape(solid.TShape())
        self.Orientation(solid.Orientation())

        BRepBndLib.brepbndlib.Add(self, self._BB)
        #BRepBndLib.brepbndlib.AddOBB(self, self.obb)
    
    def scaleTo(self, targetScale: float) -> bool:
        """Scale the solid to a target scale."""
        if super().scaleTo(targetScale):
            return True  # No scaling needed
        
        self._Outer.scaleTo(targetScale)
        self.make()
        return False

    def sewShell(self) -> None:
        self._Outer.sew()
    
    def translateTo(self, targetOffset: NDArray[np.float64]) -> bool:
        """Translate the solid to a target offset."""
        if super().translateTo(targetOffset):
            return True  # No translation needed
        
        self._Outer.translateTo(targetOffset)
        self.make()
        return False
    
    @classmethod
    def byGraphDict(cls, record: dict) -> 'Shape':
        cObj = cls(
            createGraphDict(ClosedShell, record['Outer'])
        )
        cObj.registerIFCdata(record['ifcData'])
        return cObj
    #endregion