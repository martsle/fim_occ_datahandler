from abc import ABCMeta, abstractmethod
from typing import TYPE_CHECKING
import numpy as np
from numpy.typing import NDArray
from OCC.Core import Geom, gp, GeomLProp

from .fim_base_geometry import Geometry, Point, Direction, Axis3D, Axis1D
from .fim_curve import Curve
from ..utilities import createGraphDict

if TYPE_CHECKING:
    from ..fimdata import PrintingLayer


class Surface(Geometry, Geom.Geom_Surface, metaclass=ABCMeta):
    def __init__(self) -> None:
        super().__init__()
        self.isPlanar = False

    @property
    def isHorizontal(self) -> bool:
        return False
    
    def getNormalAtUV(self, u:float, v:float) -> 'Direction':
        return self.normal
    
    def getNormalAtCP(self, _):
        return self.normal
        
class Plane(Surface, Geom.Geom_Plane):
    def __init__(self, position: Axis3D) -> None:
        super().__init__()
        self._Position: Axis3D = position
        Geom.Geom_Plane.__init__(self, self._Position)
        self.isPlanar = True
    
    #region properties
    @property
    def origin(self) -> Point:
        return self._Position.origin

    @property
    def normal(self) -> Direction:
        return self._Position.normal
    
    @property
    def Position(self) -> Axis3D:
        """
        Get the position of the surface.
        """
        assert self._Position is not None, "Position is not set for this surface."
        return self._Position
    
    @property
    def xDir(self) -> Direction:
        return self._Position.refDirection

    @property
    def yDir(self) -> Direction:
        return self._Position.refDirection2
    
    @property
    def isHorizontal(self) -> bool:
        gNormal = gp.gp.DZ()
        return self.normal.IsEqual(gNormal, 0.015)
    #endregion

    def scaleTo(self, targetScale: float) -> bool:
        if super().scaleTo(targetScale):
            return True
        
        self._Position.scaleTo(targetScale)
        self._scaledBy = targetScale
        return False
    
    def translateTo(self, targetOffset: NDArray[np.float64]) -> bool:
        if super().translateTo(targetOffset):
            return True
        
        self._Position.translateTo(targetOffset)
        self._translatedBy = targetOffset
        return False

    @classmethod
    def byGraphDict(cls, record: dict) -> 'Plane':
        cObj = cls(createGraphDict(Axis3D, record['Position']))
        cObj.registerIFCdata(record['ifcData'])
        return cObj

class SweptSurface(Surface):
    def __init__(self, curve: 'Curve', position: 'Axis3D') -> None:
        super().__init__()
        self._Position: Axis3D = position
        self._Curve: Geom.Geom_Curve = curve
        trsf = gp.gp_Trsf()
        trsf.SetTransformation(self._Position, gp.gp_Ax3())
        self._Curve.Transform(trsf)
    
    @property
    def Position(self) -> Axis3D:
        """
        Get the position of the surface.
        """
        if self._Position is None:
            raise ValueError("Position is not set for this surface.")
        return self._Position
    
    def getNormalAtUV(self, u: float, v: float) -> gp.gp_Dir:
        max_deriv = 1
        props = GeomLProp.GeomLProp_SLProps(self, u, v, max_deriv, 1E-5)
        if props.IsNormalDefined():
            return props.Normal()
        else:
            raise ValueError(f"Normal is not defined at (u={u}, v={v}) on the surface {self}.")
        
    def scaleTo(self, targetScale: float) -> bool:
        if super().scaleTo(targetScale):
            return True
        
        self._Position.scaleTo(targetScale)
        self._Curve.scaleTo(targetScale)
        return False

    def translateTo(self, targetOffset: NDArray[np.float64]) -> bool:
        if super().translateTo(targetOffset):
            return True
        
        self._Position.translateTo(targetOffset)
        self._Curve.translateTo(targetOffset)
        self._translatedBy = targetOffset
        return False

class SurfaceOfLinearExtrusion(SweptSurface, Geom.Geom_RectangularTrimmedSurface):
    def __init__(self, curve: 'Curve', position: 'Axis3D', extrudedDirection: 'Direction', depth: float) -> None:
        super().__init__(curve, position)
        self._ExtrudedDirection = extrudedDirection
        self._Depth = depth
        baseSurf = Geom.Geom_SurfaceOfLinearExtrusion(self._Curve, self._ExtrudedDirection)
        Geom.Geom_RectangularTrimmedSurface.__init__(self, baseSurf, 0, self._Depth, False)
    
    def scaleTo(self, targetScale: float) -> bool:
        if super().scaleTo(targetScale):
            return True
        self._Depth *= targetScale / self._scaledBy
        self._scaledBy = targetScale
        return False    

    @classmethod
    def byGraphDict(cls, record: dict) -> 'SurfaceOfLinearExtrusion':
        cObj = cls(
            Curve.byGraphType(record['SweptCurve']),
            createGraphDict(Axis3D, record['Position']),
            createGraphDict(Direction, record['ExtrudedDirection']),
            record['Depth']
        )
        cObj.registerIFCdata(record['ifcData'])
        return cObj

class SurfaceOfRevolution(SweptSurface, Geom.Geom_RectangularTrimmedSurface):
    def __init__(self, curve: 'Curve', position: 'Axis3D', axisPosition: 'Axis1D') -> None:
        super().__init__(curve, position)
        self._AxisPosition: Axis1D = axisPosition # TODO: not implemented yet!!
        baseSurf = Geom.Geom_SurfaceOfRevolution(self._Curve, self._AxisPosition)
        Geom.Geom_RectangularTrimmedSurface.__init__(self, baseSurf, 0, 2 * np.pi, False)
        #TODO: check if correct!

    @classmethod
    def byGraphDict(cls, record: dict) -> 'SurfaceOfRevolution':
        cObj = cls(
            Curve.byGraphType(record['SweptCurve']),
            createGraphDict(Axis3D, record['Position']),
            createGraphDict(Axis1D, record['AxisPosition'])
        )
        cObj.registerIFCdata(record['ifcData'])
        return cObj
    
    def scaleTo(self, targetScale: float) -> bool:
        if super().scaleTo(targetScale):
            return True
        
        self._AxisPosition.scaleTo(targetScale)
        self._scaledBy = targetScale
        return False

    def translateTo(self, targetOffset: NDArray[np.float64]) -> bool:
        if super().translateTo(targetOffset):
            return True
        
        self._AxisPosition.translateTo(targetOffset)
        self._translatedBy = targetOffset
        return False

class NurbsSurface(Surface):
    def __init__(self, position: Axis3D) -> None:
        super().__init__(position)
        #TODO: implement this class
    
    @classmethod
    def byGraphDict(cls, record: dict) -> 'NurbsSurface':
        cObj = cls()
        # TODO: Add appropriate parameter initialization here
        cObj.registerIFCdata(record['ifcData'])
        return cObj

class CurveBoundedSurface(Surface):
    def __init__(self, record: dict) -> None:
        super().__init__(record)
        self._Boundaries = []
        self._ImplicitOuter = True
        self._BasisSurface = None
    

        