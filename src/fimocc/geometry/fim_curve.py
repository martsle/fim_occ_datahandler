from abc import ABCMeta, abstractmethod
from typing import Tuple, Union, List
import numpy as np
from numpy.typing import NDArray
from OCC.Core import Geom, GeomAdaptor, GeomLProp, gp, GC
from OCC.Core.TColgp import TColgp_Array1OfPnt
from OCC.Core.TColStd import TColStd_Array1OfInteger, TColStd_Array1OfReal
from OCC.Core.GCPnts import GCPnts_AbscissaPoint
from OCC.Core.GeomAPI import GeomAPI_ProjectPointOnCurve
from OCC.Core import TopTools, BRepBuilderAPI
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire
import logging

from fimkin import Waypoint
from .fim_base_geometry import Geometry, Point, Vector, Axis3D, Direction
from ..utilities import createGraphDict

class Curve(Geometry, Geom.Geom_Curve, metaclass=ABCMeta):
    def __init__(self) -> None:
        super().__init__()    
        #region private
        self._velocity: NDArray[np.float64] = np.zeros((2,0))
        self._criticalVelocity: float = 0.0
        #endregion

    #region properties
    @property
    def criticalVelocity(self) -> float:
        return self._criticalVelocity
    
    @criticalVelocity.setter
    def criticalVelocity(self, value: float) -> None:
        if value >= 0:
            self._criticalVelocity = value
        else:
            raise ValueError("Negative critical velocity is not allowed!")

    @property
    def curvature(self) -> float:
        lprop = GeomLProp.GeomLProp_CLProps(self, 2, 10E-5)
        lprop.SetParameter(0.5)
        return lprop.Curvature()
    
    @property
    def curveTime(self) -> float:
        return self._curveTime
    
    @curveTime.setter
    def curveTime(self, value: float) -> None:
        if value > 0:
            self._curveTime = value
        else:
            raise ValueError("Time travel is not allowed!")
    
    @property
    def endSpeed(self) -> float:
        if len(self._velocity) > 0:
            return self._velocity[1][-1]
        else:
            return 0

    @property
    def length(self) -> float:
        adaptor = GeomAdaptor.GeomAdaptor_Curve(self)
        return GCPnts_AbscissaPoint.Length(adaptor)
    
    @property
    def maxVelocity(self) -> float:
        return min(self.criticalVelocity, self._parentLayer.targetMeanVelocity)
    
    @property
    def maxXYZ(self) -> NDArray[np.float64]:
        return np.max(self.evaluateRange(self._evalPars), axis=1)
    
    @property
    def minXYZ(self) -> NDArray[np.float64]:
        return np.min(self.evaluateRange(self._evalPars), axis=1)
    
    @property
    def parameterRange(self) -> Tuple[float, float]:
        return self.FirstParameter(), self.LastParameter()
    
    @property
    def startSpeed(self) -> float:
        if len(self._velocity) > 0:
            return self._velocity[1][0]
        else:
            return 0
    #endregion properties

    #region class methods
    @classmethod
    def byGraphType(cls, ifcData) -> 'Curve':
        if ifcData['type'] == "Line":
            cObj = createGraphDict(Line, ifcData)
        elif ifcData['type'] == "Circle":
            cObj = createGraphDict(Circle, ifcData)
        elif ifcData['type'] == "Ellipse":
            cObj = createGraphDict(Ellipse, ifcData)
        elif ifcData['type'] == "NurbsCurve":
            cObj = createGraphDict(NurbsCurve, ifcData)
        elif ifcData['type'] == "TrimmedCurve":
            cObj = createGraphDict(TrimmedCurve, ifcData)
        else:
            logging.error(f"Curve type {ifcData['type']} not available")
        return cObj
    
    @classmethod
    def setPrecision(cls, precision: float) -> None:
        BRepBuilderAPI.brepbuilderapi.Precision(precision)
    #endregion class methods

    #region methods        
    def calculateCriticalVelocity(self, V = 0.0, A = 0.0, A_lim = 0.0) -> float:
        self.criticalVelocity = V
        return V

    def cp2pDistance(self, point: 'Point') -> float:
        cp = self.evaluateAt(0.5)
        return cp.Distance(point)

    def denormalizeT(self, t: Union[NDArray[np.float64], float]) -> float:
        return (self.LastParameter() - self.FirstParameter()) * t + self.FirstParameter()

    def discretize(self, wpList: List[Waypoint], dt: float = 1, initialT: float = 0, axis=None) -> float:
        s0 = 0
        for i in range(1, self._velocity.shape[1]):
            deltaT = self._velocity[0, i] - self._velocity[0, i-1]
            deltaV = self._velocity[1, i] - self._velocity[1, i-1]
            
            a = deltaV / deltaT # constant acceleration
            v0 = self._velocity[1, i-1]
            n, rest = np.divmod(deltaT - initialT, dt)
            t = np.arange(initialT/dt, n+1, 1) * dt
            
            # traveled distance in uniformly accelerated motion with initial velocity
            # s = s0 + v0 * t + 0.5 * a * t**2
            s = s0
            if v0:
                s += v0 * t
            if a:
                s += 0.5 * a * t**2

            # normalized distance
            s /= self.length
            pts = self.evaluateCoordsOverRange(s)
            velocities = v0 + a * t

            if v0:
                s0 += v0 * deltaT
            if a:
                s0 += 0.5 * a * deltaT**2
            
            if axis is not None:
                xyz = self.evaluateCoordsAt(s0/self.length)
                axis.plot(xyz[0], xyz[1], xyz[2],  marker='x', color='k')

            initialT = dt - rest
            wpList.extend(Waypoint.newListByCoordArray(pts, None, velocities))
        return initialT

    def distanceToPoint(self, point: 'Point') -> float:
        projector = GeomAPI_ProjectPointOnCurve(point, self)
        if projector.NbPoints() > 0:
            return projector.LowerDistance()
        else:
            return float('inf')

    def draw(self, N: int) -> List[gp.gp_Pnt]:
        return self.evaluateCoordsOverRange(np.linspace(0, 1, N))
    
    def evaluateRange(self, t: Union[NDArray[np.float64], List[float]]) -> List[gp.gp_Pnt]:
        return [self.Value(self.denormalizeT(ti)) for ti in t]

    def evaluateAt(self, t: float) -> gp.gp_Pnt:
        return self.Value(self.denormalizeT(t))

    def evaluateCoordsOverRange(self, t: Union[NDArray[np.float64], List[float]]) -> NDArray[np.float64]:
        pts = self.evaluateRange(t)
        coords = np.zeros((3, len(pts)))
        for i, p in enumerate(pts):
            coords[0,i] = p.X()
            coords[1,i] = p.Y()
            coords[2,i] = p.Z()
        return coords
    
    def evaluateCoordsAt(self, t: float) -> NDArray[np.float64]:
        p = self.evaluateAt(t)
        return np.array([p.X(), p.Y(), p.Z()])

    def getClosestIndexOfPoint(self, point: 'Point') -> float:
        projector = GeomAPI_ProjectPointOnCurve(point, self)
        if projector.NbPoints() > 0:
            param = projector.LowerDistanceParameter()
            return self.normalizeT(param)
        else:
            return 0.5

    def instertVelocity(self, t: float, v: float) -> None:
        # self._velocity: 
        # - row 0: time [s]
        # - row 1: velocity [m/s]
        if not isinstance(t, list):
            t = [t]
        
        if not isinstance(v, list):
            v = [v]

        idx = self._velocity.shape[1]
        self._velocity = np.insert(self._velocity, [idx], [t, v], axis=1)

    def normalizeT(self, t: Union[NDArray[np.float64], float]) -> float:
        return (t - self.FirstParameter()) / (self.LastParameter() - self.FirstParameter())
    
    def resetVelocityProfile(self) -> None:
        startV = self._velocity[1,0] if self._velocity.shape[1] > 0 else 0
        self._velocity = np.zeros((2,0))
        # self.setVelocityProfile(startV, newEnd)
    
    def setVelocityProfile(self, V: float = 0.0, A: float = 0.0, start: float = 0, end: float = 0, **kwargs) -> Tuple[float, float]:
        dv1 = round(self.criticalVelocity - start, 8)
        dv2 = round(self.criticalVelocity - end, 8)

        t1 = dv1 / A
        t2 = dv2 / A

        dx1 = (start + dv1 / 2) * t1
        dx2 = (end   + dv2 / 2) * t2

        l = self.length
        newStart = -1

        delta = dx1 + dx2 - l

        if dx2 >= l + dx1:
            # call recursive function to edit previous curve segments
            newStart = np.sqrt(end**2 + A * l * 2)
            dv2 = newStart - end
            t2 = dv2 / A
            self.instertVelocity([0, t2], [newStart, end])
        elif dx1 >= l + dx2:
            end = np.sqrt(start**2 + A * l * 2)
            dv1 = end - start
            t1 = dv1 / A
            self.instertVelocity([0, t1], [start, end])
        elif delta < 0:
            maxV = V
            t = -delta / self.criticalVelocity
            self.instertVelocity([0], [start])
            if dx1:
                self.instertVelocity([t1], [self.criticalVelocity])
            t1 += t
            if t > 10E-3 and dx2:
                self.instertVelocity([t1], [self.criticalVelocity])
            self.instertVelocity([t1+t2], [end])
        else:
            dx1 -= delta / 2
            dx2 -= delta / 2

            maxV = np.sqrt(start**2 + A * dx1 * 2)
            dv1 = maxV - start
            dv2 = maxV - end

            t1 = dv1 / A
            t2 = dv2 / A
            self.instertVelocity([0, t1, t1 + t2], [start, maxV, end])

        return end, newStart

    def splitStartCurve(self, start: float = 0.45, end: float = 0.55) -> Tuple['TrimmedCurve', 'TrimmedCurve']:
        if start > 0:
            pt1 = self.evaluateAt(0.0)
            pt1 = Point([pt1.X(), pt1.Y(), pt1.Z()])
            pt2 = self.evaluateAt(start)
            pt2 = Point([pt2.X(), pt2.Y(), pt2.Z()])
            
            c1 = TrimmedCurve(
                self.BasisCurve,
                pt1,
                pt2,
                self._SenseAgreement)
        else:
            c1 = None
        
        if end < 1.0:
            pt3 = self.evaluateAt(end)
            pt3 = Point([pt3.X(), pt3.Y(), pt3.Z()])
            pt4 = self.evaluateAt(1.0)
            pt4 = Point([pt4.X(), pt4.Y(), pt4.Z()])

            c2 = TrimmedCurve(
                self.BasisCurve,
                pt3,
                pt4,
                self._SenseAgreement)
        else:
            c2 = None

        return c2, c1

    def Trimmed(self, startPt: 'Point', endPt: 'Point', sense: bool = True) -> 'Geom.Geom_TrimmedCurve':
        pass
    #endregion methods

class CompositeCurve(Geometry):
    def __init__(self, segments: List['TrimmedCurve'], selfIntersect: bool = False) -> None:
        super().__init__()
        self._Segments: List[TrimmedCurve] = segments
        self._SelfIntersect: bool = selfIntersect
        
        # self.setPrecision(1E-3) # export to neo4j is bad
        self._wire = None
        self.make()
    
    #region properties
    @property
    def curvature(self) -> List[float]:
        k = []
        for seg in self._Segments:
            k.append(seg.curvature)
        return k
    
    @property
    def length(self) -> float:
        l = 0
        for seg in self._Segments:
            l += seg.length
        return l
    
    @property
    def nCurves(self) -> int:
        return len(self._Segments)
    
    @property
    def Segments(self) -> List['TrimmedCurve']:
        return self._Segments
    #endregion properties
    
    #region methods
    def draw(self, N: int = 20) -> NDArray[np.float64]:
        pts = np.zeros((3,0))
        for seg in self._Segments:
            pts_seg = seg.draw(N)
            pts = np.concatenate((pts,pts_seg), axis=1)
        return pts

    def make(self):
        brb_edg = BRepBuilderAPI_MakeEdge()
        brb_wire = BRepBuilderAPI_MakeWire()
        for seg in self._Segments:
            t1 = seg.Trim1
            t2 = seg.Trim2
            brb_edg.Init(seg, t1, t2)
            edg = brb_edg.Edge()
            brb_wire.Add(edg)
        self._wire = brb_wire.Wire()
    
    def scaleTo(self, targetScale: float) -> bool:
        if self._scaledBy == targetScale:
            return True  # No scaling needed
        
        assert targetScale > 0, "Scale factor must be greater than zero."

        for seg in self._Segments:
            seg.scaleTo(targetScale)
        
        self.make()
        self._scaledBy = targetScale
        return False
    
    def translateTo(self, targetOffset: NDArray[np.float64]) -> bool:
        if self._translatedBy is targetOffset:
            return True  # No translation needed
        
        for seg in self._Segments:
            seg.translateTo(targetOffset)
        
        self.make()
        self._translatedBy = targetOffset
        return False

    #endregion

    @classmethod
    def byGraphDict(cls, record: dict) -> 'CompositeCurve':
        segments = [Curve.byGraphType(seg) for seg in record['Segments']]
        selfIntersect = record.get('SelfIntersect', False)
        cObj = cls(segments, selfIntersect)
        cObj.registerIFCdata(record['ifcData'])
        return cObj

class Line(Curve, Geom.Geom_Line):
    def __init__(self, pnt: Point, lDir: Vector) -> None:
        super().__init__()
        self._Pnt: Point = pnt
        self._Dir: Vector = lDir
        Geom.Geom_Line.__init__(self, self._Pnt, self._Dir.orientation)
    
    #region properties
    @property
    def maxXYZ(self) -> NDArray[np.float64]:
        return np.max(np.concatenate((self._startPt, self._endPt), axis=1), axis=1)

    @property
    def minXYZ(self) -> NDArray[np.float64]:
        return np.min(np.concatenate((self._startPt, self._endPt), axis=1), axis=1)
    #endregion

    #region methods
    def draw(self, N: int = 2) -> NDArray[np.float64]:
        return super().draw(N)
    
    def Trimmed(self, startPt: 'Point', endPt: 'Point', sense: bool = True) -> 'Geom.Geom_TrimmedCurve':
        return GC.GC_MakeSegment(self.Lin(), startPt, endPt).Value()
    
    def scaleTo(self, targetScale) -> bool:
        if super().scaleTo(targetScale):
            return True
        
        self._Pnt.scaleTo(targetScale)
        self._Dir.scaleTo(targetScale)
        self._scaledBy = targetScale
        return False
    
    def translateTo(self, targetOffset: NDArray[np.float64]) -> bool:
        if super().translateTo(targetOffset):
            return True
        
        self._Pnt.translateTo(targetOffset)
        self._translatedBy = targetOffset
        return False
    
    @classmethod
    def byGraphDict(cls, record: dict) -> 'Line':
        pnt = createGraphDict(Point, record['Pnt'])
        lDir = createGraphDict(Vector, record['Dir'])
        cObj = cls(pnt, lDir)
        cObj.registerIFCdata(record['ifcData'])
        return cObj
    #endregion

class Circle(Curve, Geom.Geom_Circle):
    def __init__(self, radius: float, position: Axis3D) -> None:
        super().__init__()
        self._Radius: float = radius
        self._Position: Axis3D = position
        Geom.Geom_Circle.__init__(self, self._Position.Ax2(), self._Radius)

    #region properties
    @property
    def centerPoint(self) -> Point:
        return self._Position.origin
    
    @property
    def normal(self) -> Axis3D:
        return self._Position.normal

    @property
    def refDirection(self) -> Direction:
        return self._Position.refDirection
    #endregion

    #region methods    
    def calculateCriticalVelocity(self, V: float = 0.0, A: float = 0.0, A_lim: float = 0.0) -> None:
        self._criticalVelocity = min(np.sqrt(A_lim * self._Radius), V)
        return self._criticalVelocity

    def draw(self, N: int = 20) -> NDArray[np.float64]:
        return super().draw(N)
    
    def scaleTo(self, targetScale: float) -> bool:
        if super().scaleTo(targetScale):
            return True  # No scaling needed
        
        self._Position.scaleTo(targetScale)
        self._Radius *= (targetScale / self._scaledBy)
        self._scaledBy = targetScale
        return False
    
    def translateTo(self, targetOffset: NDArray[np.float64]) -> bool:
        if super().translateTo(targetOffset):
            return True  # No translation needed
        
        self._Position.translateTo(targetOffset)
        self._translatedBy = targetOffset
        return False
    
    def Trimmed(self, startPt: 'Point', endPt: 'Point', Sense: bool) -> 'Geom.Geom_TrimmedCurve':
        return GC.GC_MakeArcOfCircle(self.Circ(), startPt, endPt, True).Value()

    # def _getAngle(self, point: NDArray[np.float64]) -> float:
    #     """
    #     calculates parametric (angular) position of point on circle.
    #     """
    #     vec = point - self._centerPt
    #     phi = np.arccos(np.vdot(vec, self._refDir) / np.linalg.norm(vec))
    #     localAxis = np.cross(self._refDir, vec, 0, 0)

    #     if np.dot(localAxis, self._normal) < 0:
    #         phi = 2*np.pi - phi
                
    #     return phi

    @classmethod
    def byGraphDict(cls, record: dict) -> 'Circle': 
        pos = createGraphDict(Axis3D, record['Position'])
        cObj = cls(record['Radius'], pos)
        cObj.registerIFCdata(record['ifcData'])
        return cObj
    #endregion

# TODO: finish Ellipse implementation!
class Ellipse(Curve, Geom.Geom_Ellipse):
    # def __init__(self, ifcData, surface, layer) -> None:
    #     super().__init__(ifcData, surface, layer)
    #     self._centerPt: NDArray[np.float64] = np.array(ifcData.BasisCurve.Position.Location.Coordinates, ndmin=2).transpose()
    #     self._normal: NDArray[np.float64] = np.array(ifcData.BasisCurve.Position.Axis.DirectionRatios, ndmin=2).transpose()
    #     self._refDir: NDArray[np.float64] = np.array(ifcData.BasisCurve.Position.RefDirection.DirectionRatios, ndmin=2).transpose()
    #     self._radiusA: float = ifcData.BasisCurve.MajorRadius
    #     self._radiusB: float = ifcData.BasisCurve.MinorRadius
    #     self._startPt: NDArray[np.float64] = np.array(ifcData.Trim1[0].Coordinates, ndmin=2).transpose()
    #     self._endPt: NDArray[np.float64] = np.array(ifcData.Trim2[0].Coordinates, ndmin=2).transpose()
    #     self._trim1: float = self._getAngle(self._startPt)
    #     self._trim2: float = self._getAngle(self._endPt)

    # #region properties
    # @property
    # def refDir2(self) -> NDArray[np.float64]:
    #     return np.cross(self._normal, self._refDir, 0, 0).transpose()
    
    # @property
    # def length(self) -> float:
    #     super().length
    #     m = 1 - (self._radiusB / self._radiusA)**2
    #     t1 = ellipeinc(self._trim2 - 0.5*np.pi, m)
    #     t2 = ellipeinc(self._trim1 - 0.5*np.pi, m)
    #     return self._radiusA * (t1 - t2)
    # #endregion

    # #region methods
    # def _getAngle(self, point: NDArray[np.float64]) -> float:
    #     # TODO: implement
    #     return 0

    # def offset(self, offset: NDArray[np.float64]) -> None:
    #     super().offset(offset)
    #     self._centerPt += offset
    # #endregion
    pass
    
class TrimmedCurve(Curve, Geom.Geom_TrimmedCurve):
    def __init__(self, baseCurve: 'Curve', trim1: 'Point', trim2: 'Point', senseAgreement: bool) -> None:
        super().__init__()
        self._BasisCurve: Curve = baseCurve
        self._Trim1 : Point = trim1
        self._Trim2 : Point = trim2
        self._SenseAgreement: bool = senseAgreement
        trim1 = GeomAPI_ProjectPointOnCurve(self._Trim1, self.BasisCurve).Parameter(1)
        trim2 = GeomAPI_ProjectPointOnCurve(self._Trim2, self.BasisCurve).Parameter(1)
        self._trimParameters = (trim1, trim2)

        Geom.Geom_TrimmedCurve.__init__(self, self.BasisCurve, trim1, trim2)

    #region properties
    @property
    def Trim1(self) -> float:
        if self._SenseAgreement:
            return self._Trim1
        else:
            return self._Trim2
    
    @property
    def Trim2(self) -> float:
        if self._SenseAgreement:
            return self._Trim2
        else:
            return self._Trim1
    
    @property
    def BasisCurve(self) -> Curve:
        if not self._SenseAgreement:
            return self._BasisCurve.Reversed()
        else:
            return self._BasisCurve
    
    def calculateCriticalVelocity(self, V=0, A=0, A_lim=0):
        self.criticalVelocity = self.BasisCurve.calculateCriticalVelocity(V, A, A_lim)
        return self.criticalVelocity

    def scaleTo(self, targetScale: float) -> bool:
        if super().scaleTo(targetScale):
            return True
        
        self._BasisCurve.scaleTo(targetScale)
        self._Trim1.scaleTo(targetScale)
        self._Trim2.scaleTo(targetScale)
        self._scaledBy = targetScale
        return False
    
    def splitStartCurve(self, start: float = 0.45, end: float = 0.55) -> Tuple['TrimmedCurve', 'TrimmedCurve']:
        if start > 0:
            pt1 = self.evaluateAt(0.0)
            pt1 = Point([pt1.X(), pt1.Y(), pt1.Z()])
            pt2 = self.evaluateAt(start)
            pt2 = Point([pt2.X(), pt2.Y(), pt2.Z()])
            
            c1 = TrimmedCurve(
                self.BasisCurve,
                pt1,
                pt2,
                self._SenseAgreement)
        else:
            c1 = None
        
        if end < 1.0:
            pt3 = self.evaluateAt(end)
            pt3 = Point([pt3.X(), pt3.Y(), pt3.Z()])
            pt4 = self.evaluateAt(1.0)
            pt4 = Point([pt4.X(), pt4.Y(), pt4.Z()])

            c2 = TrimmedCurve(
                self.BasisCurve,
                pt3,
                pt4,
                self._SenseAgreement)
        else:
            c2 = None

        return c2, c1
    
    def translateTo(self, targetOffset: NDArray[np.float64]) -> bool:
        if super().translateTo(targetOffset):
            return True
        
        self._BasisCurve.translateTo(targetOffset)
        self._Trim1.translateTo(targetOffset)
        self._Trim2.translateTo(targetOffset)
        self._translatedBy = targetOffset
        return False

    @classmethod
    def byGraphDict(cls, record: dict) -> 'TrimmedCurve':
        cObj = cls(
            Curve.byGraphType(record['BasisCurve']),
            createGraphDict(Point, record['Trim1']),
            createGraphDict(Point, record['Trim2']),
            record['SenseAgreement'])
        cObj.registerIFCdata(record['ifcData'])
        return cObj
    
    @classmethod
    def lineByPoseCoordinates(cls, startCoord: NDArray[np.float64], endCoord: NDArray[np.float64]) -> 'TrimmedCurve':
        startPt = Point(startCoord)
        endPt = Point(endCoord)
        line = Line(startPt, Vector(Direction((endCoord - startCoord))))
        return cls(line, startPt, endPt, True)
    
class NurbsCurve(Curve, Geom.Geom_BSplineCurve):
    def __init__(self, degree: int, knots: List[float], knotMultiplicities: List[int], controlPointList: List[Point]) -> None:
        super().__init__()
        #region protected
        self._Degree: int = degree
        self._Knots: List[float] = knots
        self._KnotMultiplicities: List[int] = knotMultiplicities
        self._ControlPointList: List[Point] = controlPointList
        #endregion

        count = len(self._ControlPointList)
        ctPts = TColgp_Array1OfPnt(1,count)
        wgts  = TColStd_Array1OfReal(1,count)

        for n, pt in enumerate(self._ControlPointList):
            ctPts.SetValue(n+1, pt)
            wgts.SetValue(n+1, 1)
        
        knts  = TColStd_Array1OfReal(1,len(self._Knots))
        mlt  = TColStd_Array1OfInteger(1,len(self._Knots))
        for n, (k, m) in enumerate(zip(self._Knots, self._KnotMultiplicities)):
            knts.SetValue(n+1, k)
            mlt.SetValue(n+1, m)
        
        Geom.Geom_BSplineCurve.__init__(self, ctPts, wgts, knts, mlt, self._Degree, False, True)

    #region properties
    @property
    def criticalVelocity(self):
        # TODO: remove?
        t = np.linspace(0,1,50)
        k = max(self.curvatureAtParameter(t))
        if k > 10E-6:
            return min(np.round(np.sqrt(self._maxAccel / k), self.significantDigits), self._maxRobotVelocity)
        else:
            return self._maxRobotVelocity
    
    # @property
    # def maxVelocity(self):
    #     # TODO: needs update
    #     return self.criticalVelocity
    #endregion

    #region methods
    def curvatureAtParameter(self, t: Union[NDArray[np.float64], float]) -> Union[NDArray[np.float64], float]:
        # TODO: update
        t = self.denormalizeT(t)
        lprop = GeomLProp.GeomLProp_CLProps(self, 2, 10E-5)
        if isinstance(t, float):
            lprop.SetParameter(t)
            return lprop.Curvature()
        else:
            curvatures = np.zeros(len(t))
            for idx, ti in enumerate(t):
                lprop.SetParameter(ti)
                curvatures[idx] = lprop.Curvature()
            return curvatures

    def draw(self, N: int = 30) -> NDArray[np.float64]:
        return super().draw(N)
    
    def maxVelocityAtParameter(self, t) -> float: #, maxVal = None):
        # TODO: update
        # if not maxVal:
        #     maxVal = self.averageVelocity
        return np.round(np.sqrt(self._maxAccel / self.curvatureAtParameter(t)), self.significantDigits)
    
    def scaleTo(self, targetScale: float) -> bool:
        if super().scaleTo(targetScale):
            return True
        
        for pt in self._ControlPointList:
            pt.scaleTo(targetScale)
        self._scaledBy = targetScale
        return False
    
    def translateTo(self, targetOffset: NDArray[np.float64]) -> bool:
        if super().translateTo(targetOffset):
            return True
        
        for pt in self._ControlPointList:
            pt.translateTo(targetOffset)
        self._translatedBy = targetOffset
        return False

    @classmethod
    def byGraphDict(cls, record: dict) -> 'NurbsCurve': 
        controlPts = [createGraphDict(Point, pt) for pt in record['ControlPointList']]
        cObj = cls(record['Degree'], record['Knots'], record['KnotMultiplicities'], controlPts)
        cObj.registerIFCdata(record['ifcData'])
        return cObj
    #endregion
