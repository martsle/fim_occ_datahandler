from abc import ABC, ABCMeta, abstractmethod
import numpy as np
from numpy.typing import NDArray
from typing import Tuple, Union, Optional, List
from neo4j.graph import Node
from OCC.Core import gp, Geom

from ..utilities import createGraphDict, ProxyNode

class Geometry(ABC):
    def __init__(self) -> None:
        self._ifcData: Node | ProxyNode = ProxyNode()
        self._scaledBy = 1.0
        self._translatedBy: NDArray[np.float64] = np.zeros((3,))

    #region properties
    @property
    def element_id(self) -> str:
        return self._ifcData.element_id
    #endregion

    #region methods ##TODO: are these needed?
    def registerIFCdata(self, ifcData: Node | ProxyNode) -> None:
        """Register the IFC data node with this geometry."""
        self._ifcData = ifcData

    @classmethod
    @abstractmethod
    def byGraphDict(cls, record: dict) -> 'Geometry':
        pass

    # def scale(self, factor) -> None:
    #     """Scale the geometry by a given factor."""
    #     if factor <= 0:
    #         raise ValueError("Scale factor must be greater than zero.")
        
    #     self.Scale(gp.gp.Origin(), factor)
    #     self._scaledBy *= factor
    
    def scaleTo(self, targetScale: float) -> bool:
        """Scale the geometry to a target scale."""
        if self._scaledBy == targetScale:
            return True  # No scaling needed
        
        assert targetScale > 0, "Scale factor must be greater than zero."

        scaleF = targetScale / self._scaledBy
        self.Scale(gp.gp.Origin(), scaleF)
        return False
    
    def translate(self, offset: NDArray[np.float64]) -> None:
        self.Translate(gp.gp_Vec(*offset))
        self._translatedBy += offset
    
    def translateTo(self, targetOffset: NDArray[np.float64]) -> bool:
        offset = targetOffset - self._translatedBy
        if np.allclose(self._translatedBy, targetOffset):
            return True  # No translation needed

        self.Translate(gp.gp_Vec(*offset))
        return False
    #endregion

class Point(Geometry, gp.gp_Pnt):
    def __init__(self, coords: Optional[Union[NDArray[np.float64], List[float]]] = None) -> None:
        super().__init__()
        # Create a fresh local list to avoid mutable default argument issues
        coords = np.zeros((3,)) if coords is None else np.array(coords)
        
        # Validate and normalize the coordinates
        if len(coords) < 3:
            # Pad with 0.0 until we have exactly 3 coordinates
            coords = np.pad(coords, (0, 3 - len(coords)), 'constant', constant_values=0.0)
        elif len(coords) > 3:
            # Raise an error if more than 3 coordinates are provided
            raise ValueError(f"Expected at most 3 coordinates, got {len(coords)}")
        
        # Ensure all values are cast to float
        self._Coordinates: NDArray[np.float64] = coords
        gp.gp_Pnt.__init__(self, *self._Coordinates)
    
    @property
    def coordinates(self) -> NDArray[np.float64]:
        """Get the coordinates of the point."""
        return np.array(self._Coordinates)

    def p2pVector(self, other: 'Point') -> 'Vector':
        """Create a vector from this point to another point."""
        vec = gp.gp_Vec(self, other)
        direction = Direction([vec.X(), vec.Y(), vec.Z()])
        magnitude = vec.Magnitude()
        return Vector(direction, magnitude)
    
    def scaleTo(self, targetScale: float) -> bool:
        if super().scaleTo(targetScale):
            return True  # No scaling needed
        self._Coordinates = self._Coordinates * (targetScale / self._scaledBy)
        self._scaledBy = targetScale
        return False
    
    def SetCoord(self, **args) -> None:
        if args.get('pnt', None) is not None:
            self._Coordinates = np.array([args['pnt'].X(), args['pnt'].Y(), args['pnt'].Z()])
        elif args.get('coords', None) is not None:
            coords = args['coords']
            if len(coords) < 3:
                coords = np.pad(coords, (0, 3 - len(coords)), 'constant', constant_values=0.0)
            self._Coordinates = np.array(coords)
        else:
            self._Coordinates = np.array([args.get('x', self.X()), args.get('y', self.Y()), args.get('z', self.Z())])
        gp.gp_Pnt.SetCoord(self, *self._Coordinates)

    def toArray(self) -> NDArray[np.float64]:
        return np.array(self._Coordinates)
    
    def translateTo(self, targetOffset: NDArray[np.float64]) -> bool:
        if super().translateTo(targetOffset):
            return True  # No translation needed
         
        self._Coordinates = self._Coordinates + targetOffset - self._translatedBy
        self._translatedBy = targetOffset
        return False

    @classmethod
    def byGraphDict(cls, record: dict) -> 'Point':
        cObj = cls(record['Coordinates'])
        cObj.registerIFCdata(record['ifcData'])
        return cObj
    
    def __add__(self, other: Union['Vector','Point']) -> 'Point':
        """Add a vector or a point to the point and return a new point."""
        new_coords = [self.X() + other.X(), self.Y() + other.Y(), self.Z() + other.Z()]
        return Point(new_coords)
    
class Direction(Geometry, gp.gp_Dir):
    def __init__(self, directionRatios: list[float] = [0.0, 0.0, 1.0]) -> None:
        super().__init__()
        if len(directionRatios) != 3:
            directionRatios.append(0.0)
        self._DirectionRatios = directionRatios
        gp.gp_Dir.__init__(self, *directionRatios)

    @property
    def DirectionRatios(self) -> NDArray[np.float64]:
        """Get the direction ratios of the vector."""
        return np.array(self._DirectionRatios)
    
    def scaleTo(self, targetScale: float) -> bool:
        return False

    def translate(self, offset: NDArray[np.float64]) -> None:
        return
    
    def translateTo(self, targetOffset: NDArray[np.float64]) -> bool:
        return False
    
    def toArray(self) -> NDArray[np.float64]:
        return np.array([self.X(), self.Y(), self.Z()])
    
    @classmethod
    def byGraphDict(cls, record: dict) -> 'Direction':
        cObj = cls(
            record['DirectionRatios']
        )
        cObj.registerIFCdata(record['ifcData'])
        return cObj
    
    def __mul__(self, other: float) -> list[float]:
        """Multiply the direction unit vector by a scalar value."""
        return [c * other for c in self.toArray()]

class Vector(Geometry, gp.gp_Vec):
    def __init__(self, orientation: Optional['Direction'] = None, magnitude: float = 1.0) -> None:
        super().__init__()
        orientation = orientation or Direction([0.0, 0.0, 1.0])
        self._Orientation: Direction = orientation
        self._Magnitude: float = magnitude
        ratios = self._Orientation*self._Magnitude
        gp.gp_Vec.__init__(self, *ratios)

    @property
    def orientation(self) -> 'Direction':
        """Get the direction of the vector."""
        return self._Orientation

    def scaleTo(self, targetScale: float) -> bool:
        if self._scaledBy == targetScale:
            return  # No scaling needed
        
        assert targetScale > 0, "Scale factor must be greater than zero."

        scaleF = targetScale / self._scaledBy
        self._Magnitude = self._Magnitude * scaleF
        self.Scale(scaleF)
        self._scaledBy = targetScale
        return False

    def translate(self, offset: NDArray[np.float64]) -> None:
        return
    
    def translateTo(self, targetOffset: NDArray[np.float64]) -> bool:
        return False
    
    def toArray(self) -> NDArray[np.float64]:
        return np.array([self.X(), self.Y(), self.Z()])
    
    @classmethod
    def byGraphDict(cls, record: dict) -> 'Vector':
        d = createGraphDict(Direction, record['Orientation'])
        cObj = cls(d, record['Magnitude'])
        cObj.registerIFCdata(record['ifcData'])
        return cObj

class Axis(Geometry):
    def __init__(self, location: 'Point', axis: 'Direction') -> None:
        super().__init__()
        self._Location = location
        self._Axis: Direction = axis
    
    @property
    def origin(self) -> Point:
        """Get the origin of the axis."""
        return self._Location
    
    @property
    def normal(self) -> Direction:
        """Get the z direction of the axis."""
        return self._Axis
    
    @staticmethod
    def locAxFromDict(record: dict) -> Tuple['Point', 'Direction']:
        loc = createGraphDict(Point, record['Location'])
        axis = createGraphDict(Direction, record.get('Axis', {'ifcData':ProxyNode('ZDirection'), 'DirectionRatios':[0.0, 0.0, 1.0]}))
        return loc, axis
    
    def scaleTo(self, targetScale: float) -> bool:
        if super().scaleTo(targetScale):
            return True # No scaling needed
        
        self._Location.scaleTo(targetScale)
        self._scaledBy = targetScale
        return False
    
    def translateTo(self, targetOffset: NDArray[np.float64]) -> bool:
        if super().translateTo(targetOffset):
            return True  # No translation needed
        
        self._Location.translateTo(targetOffset)
        self._translatedBy = targetOffset
        return False

class Axis3D(Axis, gp.gp_Ax3):
    def __init__(self, location: 'Point', axis: 'Direction', refDir: 'Direction') -> None:
        super().__init__(location, axis)
        self._RefDirection = refDir
        gp.gp_Ax3.__init__(self, self._Location, self._Axis, self._RefDirection)
        #self.test = gp.gp_Ax3(self._Location, self._Axis, self._RefDirection)
    
    @property
    def refDirection(self) -> Direction:
        """Get the x direction of the axis."""
        return self._RefDirection
    
    @property
    def refDirection2(self) -> gp.gp_Dir:
        """Get the y direction of the axis."""
        return self._Axis.Crossed(self._RefDirection)
    
    @classmethod
    def byGraphDict(cls, record: dict) -> 'Axis3D':
        loc, axis = Axis.locAxFromDict(record)
        refDir = createGraphDict(Direction, record['RefDirection'])
        cObj = cls(loc, axis, refDir)
        cObj.registerIFCdata(record['ifcData'])
        return cObj
    
    @classmethod
    def byAx3(cls, ax3: gp.gp_Ax3) -> 'Axis3D':
        location = Point([ax3.Location().X(), ax3.Location().Y(), ax3.Location().Z()])
        axis = Direction([ax3.Direction().X(), ax3.Direction().Y(), ax3.Direction().Z()])
        refDir = Direction([ax3.XDirection().X(), ax3.XDirection().Y(), ax3.XDirection().Z()])
        return cls(location, axis, refDir)
    
class Axis2D(Axis, gp.gp_Ax2):
    def __init__(self, location: 'Point', axis: 'Direction', refDir: 'Direction') -> None:
        super().__init__(location, axis)
        self._RefDirection = refDir
        gp.gp_Ax2d.__init__(self, self._Location, self._Axis, self._RefDirection)
    
    @property
    def refDirection(self) -> Direction:
        """Get the x direction of the axis."""
        return self._RefDirection
    
    @property
    def refDirection2(self) -> gp.gp_Dir:
        """Get the y direction of the axis."""
        return self._Axis.Crossed(self._RefDirection)
    
    @classmethod
    def byGraphDict(cls, record: dict) -> 'Axis3D':
        loc, axis = Axis.locAxFromDict(record)
        refDir = createGraphDict(Direction, record['RefDirection'])
        cObj = cls(loc, axis, refDir)
        cObj.registerIFCdata(record['ifcData'])
        return cObj

class Axis1D(Axis, gp.gp_Ax1):
    def __init__(self, location: 'Point', axis: 'Direction') -> None:
        super().__init__(location, axis)
        gp.gp_Ax1.__init__(self, self._Location, self._Axis)
    
    @classmethod
    def byGraphDict(cls, record: dict) -> 'Axis1D':
        loc, axis = Axis.locAxFromDict(record)
        cObj = cls(loc, axis)
        cObj.registerIFCdata(record['ifcData'])
        return cObj
    
class Placement(Geometry):
    """
    Class for the placement of elements in the FIM project. Represents local (relative to other placement) or global (no relative placement) coordinate system.
    """
    def __init__(self, relativePlacement: 'Axis3D') -> None:
        super().__init__()
        self._RelativePlacement: 'Axis3D' = relativePlacement
        self._PlacementRelTo: 'Placement' = None
    
    def setPlacementRelTo(self, placementRelTo: 'Placement') -> None:
        """
        Set the relative placement of the element.
        """
        self._PlacementRelTo = placementRelTo

    @property
    def absolutePlacement(self) -> 'Axis3D':
        """
        Calculate the absolute placement of the element.
        """
        if self._PlacementRelTo is None:
            return self._RelativePlacement
        else:
            # Assuming that the relative placement is a transformation from the relative placement
            trsf = gp.gp_Trsf()
            trsf.SetTransformation(self._RelativePlacement, self._PlacementRelTo.absolutePlacement)
            return Axis3D.byAx3(self._RelativePlacement.Transformed(trsf))
    
    def getTransformationToSelf(self, otherPlacement: 'Placement') -> gp.gp_Trsf:
        """
        Get the transformation from this placement to another placement.
        """
        trsf = gp.gp_Trsf()
        trsf.SetTransformation(otherPlacement.absolutePlacement, self.absolutePlacement)
        return trsf
    
    def setPlacementLocation(self, newLocation: 'Point') -> None:
        """
        Set the location of the placement.
        """
        self._RelativePlacement.Location = newLocation
    
    @classmethod
    def byGraphDict(cls, record: dict) -> 'Placement':
        """
        Create a Placement object from a graph dictionary.
        """
        cObj = cls(
            createGraphDict(Axis3D, record['RelativePlacement'])
        )
        cObj.registerIFCdata(record['ifcData'])
        return cObj

    def scaleTo(self, targetFactor: float) -> bool:
        if self._scaledBy == targetFactor:
            return True
        assert targetFactor > 0, "Scale factor must be greater than zero."

        if self._PlacementRelTo: # avoids scaling global placement
            self._RelativePlacement.scaleTo(targetFactor) 
        self._scaledBy = targetFactor
        return False
    
    def translateTo(self, targetOffset):
        if np.allclose(self._translatedBy, targetOffset):
            return True
        assert targetOffset.shape == (3,), "Target offset must be a 3-dimensional vector."

        if self._PlacementRelTo: # avoids translating global placement
            self._RelativePlacement.translateTo(targetOffset)
        self._translatedBy = targetOffset
        return False