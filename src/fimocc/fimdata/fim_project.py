from abc import ABC, abstractmethod
from time import time
from typing import Union, List, Dict
from typing import TYPE_CHECKING
from neo4j.graph import Node
import numpy as np
from numpy.typing import NDArray
import matplotlib.pyplot as plt
from matplotlib.widgets import Slider
from OCC.Core import gp, Bnd, BRepBndLib

from fimkin.fim_toolpath import Waypoint
from ..utilities import createGraphDict, getImport, ProxyNode
from ..geometry import Geometry, Axis3D, Point, Direction, CompositeCurve, Placement, TrimmedCurve
from ..fimdata.fim_process import TaskCache, Move, Extrude, EndProcess
from fimkin import Path

if TYPE_CHECKING:
    from ..geometry import Geometry, Surface, Curve, Shape, Point, AdvancedBrep, Plane
    from ..fimdata import Path, PrintingLayer, PrintingSection, PrintingTransition, Task
    from fimkin import Screwkincalc


class TransitionBuilder():
    """
    Class to build transitions between printing layers.
    """
    def __init__(self) -> None:
        self._workMethod: str = 'RANDOM'  # Options: 'RANDOM', 'SEAM', 'CONTINUOUS'

class ContinuousTransitionBuilder(TransitionBuilder):
    """
    Class to build continuous transitions between printing layers.
    """
    def __init__(self) -> None:
        super().__init__()
        self._workMethod = 'CONTINUOUS'


class IFCroot(ABC):
    """
    Base class for all IFC elements in the FIM project.
    """
    def __init__(self) -> None:
        self._ifcData: Node | ProxyNode = ProxyNode()
    
    @property
    def element_id(self) -> str:
        """
        Get the element ID from the IFC data.
        """
        return self._ifcData.element_id
    
    def registerIFCdata(self, ifcData: Node | ProxyNode) -> None:
        """Register the IFC data node with this geometry."""
        self._ifcData = ifcData

class FIMproject():
    """
    Container for FIM data. Provides methods for interpreting the FIM model.
    """
    def __init__(self, debug: bool = False) -> None:
        #region protected
        # caches:
        self._activeComponentId: int = 0
        self._components: List['BuiltElement'] = []
        self._layers: List['PrintingLayer'] = [] #TODO
        self._placements: List['Placement'] = []
        self._site: 'Site' = None
        self._spaces: List['Space'] = []
        self._taskCache = TaskCache()
        
        self._numberOfLayers: int = 0
        self._currentLayer: int = 0
        self._currentSpeed: float = 0.0
        self._currentWaypoint: 'Waypoint' = None

        # inter layer transition
        self._layerTransitionIdx: int = 0
        self._layerTransitionDef: dict = {
            'start': 0.0,
            'end': 0.0
        }

        # default printing parameters
        self._globalSettings: Dict = {
            'A_curvature': 6.0,   # [m/s^2]
            'A_fab'      : 6.0,   # [m/s^2]
            'A_travel'   : 6.0,   # [m/s^2]
            'F_rtde'     : 50,    # [Hz]
            'N_layers'   : 0,     # [-]
            'T_layerMAX' : 120.0, # [s]
            'T_layerMIN' : 5.0,   # [s]
            'V_angular'  : 0.3,   # [rad/s]
            'V_fab'      : 0.05,  # [m/s]
            'V_travel'   : 0.2,   # [m/s]
            'W_filament' : 0.006, # [m]
        }

        # only for small scale setup
        self._scaleFactor: float = 1.0
        self._offset: NDArray[np.float64] = np.array([0.0, 0.0, 0.0])
        
        self._initialT: float = 0.0

        self._debug = debug
        if debug:
            self.f = plt.figure()
            self.a = self.f.add_axes([0.1,0.1,0.8,0.8], projection='3d')
        #endregion

    #region properties    
    @property
    def activeComponent(self) -> 'BuiltElement':
        """
        Get the currently active component.
        """
        if self._activeComponentId < len(self._components):
            return self._components[self._activeComponentId]
        else:
            return None
    
    @property
    def angularVelocity(self) -> float:
        return self._globalSettings['V_angular']
    
    @property
    def Components(self) -> List['BuiltElement']:
        """
        Get the list of components in the project.
        """
        return self._components
    
    @property
    def curvatureAcceleration(self) -> float:
        return self._globalSettings['A_curvature']
    
    @property
    def currentWaypoint(self) -> 'Waypoint':
        return self._currentWaypoint
    
    @currentWaypoint.setter
    def currentWaypoint(self, waypoint: 'Waypoint') -> None:
        self._currentWaypoint = waypoint

    @property
    def dt(self):
        return 1/self.frequency
    
    @property
    def fabricationVelocity(self) -> float:
        return self._globalSettings['V_fab']
    
    @property
    def fabricationAcceleration(self) -> float:
        return self._globalSettings['A_fab']

    @property
    def filamentWidth(self) -> float:
        return self._globalSettings['W_filament']
    
    @property
    def frequency(self) -> int:
        return self._globalSettings['F_rtde']
    
    @property
    def layerLimit(self) -> int:
        return self._globalSettings['N_layers']
    
    @property
    def layerTransitionDef(self) -> dict:
        return self._layerTransitionDef
    
    @property
    def layerTransitionIdx(self) -> int:
        return self._layerTransitionIdx
    
    @layerTransitionIdx.setter
    def layerTransitionIdx(self, index: int) -> None:
        self._layerTransitionIdx = index

    @property
    def offset(self) -> NDArray[np.float64]:
        return self._offset

    @property
    def pathStartIndex(self) -> int:
        return self._layerTransitionIdx
    
    @pathStartIndex.setter
    def pathStartIndex(self, index: int) -> None:
        self._layerTransitionIdx = index

    @property
    def placements(self) -> List['Placement']:
        return self._placements

    @property
    def scaleFactor(self) -> float:
        return self._scaleFactor
    
    @property
    def Site(self) -> 'Site':
        """
        Get the site of the project.
        """
        return self._site
    
    @Site.setter
    def Site(self, site: 'Site') -> None:
        """
        Set the site of the project.
        """
        self._site = site
    
    @property
    def Spaces(self) -> List['Space']:
        """
        Get the list of spaces in the project.
        """
        return self._spaces
    
    @property
    def taskCache(self) -> 'TaskCache':
        return self._taskCache

    @property
    def travelAcceleration(self) -> float:
        return self._globalSettings['A_travel']

    @property
    def travelVelocity(self) -> float:
        return self._globalSettings['V_travel']
    #endregion
    
    #region methods
    def addRobotWorkspace(self, workspace: 'Space') -> None:
        """
        Add a robot workspace to the project.
        """
        self._spaces.append(workspace)

    def appendComponent(self, component: 'BuiltElement') -> None:
        """
        Add a component to the project.
        """
        self._components.append(component)
    
    def calculateOffset(self, buildPlate: List[NDArray[np.float64]]) -> None:
        """Calculate the offset value based on the building plate dimensions."""
        a = Point(buildPlate[0])
        b = Point(buildPlate[1])
        bbcorners = self.activeComponent.getAABBcorners()
        componentCenter = bbcorners[0] + bbcorners[1]
        plateCenter = a + b
        componentCenter.scaleTo(.5)
        plateCenter.scaleTo(.5)
        offset = componentCenter.p2pVector(plateCenter).toArray()
        self._offset = offset

    def vaa(self, mode: str = 'travel') -> dict:
        """Get the velocity, acceleration, and curvature acceleration settings."""
        if mode == 'travel':
            return {
                'V': self.travelVelocity,
                'A': self.travelAcceleration,
                'A_lim': self.curvatureAcceleration
            }
        elif mode == 'fabrication':
            return {
                'V': self.fabricationVelocity,
                'A': self.fabricationAcceleration,
                'A_lim': self.curvatureAcceleration
            }
        else:
            raise ValueError(f"Unknown mode '{mode}' for VAA settings.")

    def setConditions(self, **kwargs) -> None:
        self._scaleFactor          = kwargs.pop('scaleFactor', 1.0)
        assert self._scaleFactor > 0, "Scale factor must be greater than zero."
        self._globalSettings.update(kwargs)

    def setLayers(self) -> None:
        self._layers = PrintingLayer.Layers

    def transformPlacements(self) -> None:
        for p in self._placements:
            p.scaleTo(self.scaleFactor)
            p.translateTo(self._offset)
    
    def translateComponentToOffset(self) -> None:
        """Translate the active component to the target offset."""
        self.activeComponent.translateTo(self._offset)

    def unpackTaskActions(self, kin: 'Screwkincalc') -> None:
        if self._taskCache.last.Name == "MoveTo":
            self.unpackMoveToAction(kin)
        elif self._taskCache.last.Name == "Extrude":
            self.unpackExtrudeAction(kin)
        elif self._taskCache.last.Name == "TakeScan":
            raise NotImplementedError("TakeScan action not implemented yet.")
        elif self._taskCache.last.Name == "End":
            # self._taskCache.last._actions.append(EndProcess())
            pass
        else:
            pass
    
    def unpackExtrudeAction(self, kin: 'Screwkincalc') -> None:
        task = self._taskCache.last
        vaa = self.vaa('fabrication')
        if len(task.AssignedObjects) == 0:
            return
        assert len(task.AssignedObjects) == 1
        assert isinstance(task.AssignedObjects[0], PrintingEpoch)

        epoch: 'PrintingEpoch' = task.AssignedObjects[0]
        
        path = Path()
        toolpath = epoch.segmentedPath
        toolpath = toolpath[self.pathStartIndex:] + toolpath[0:self.pathStartIndex]

        criticalVelocities = [toolpath[-1].calculateCriticalVelocity(**vaa)]
        for segment in toolpath[:-1]:
            criticalVelocities.append(segment.calculateCriticalVelocity(**vaa))

        c1, c2 = toolpath[0].splitStartCurve(**self._layerTransitionDef)
        startCoordinates = c1.evaluateCoordsAt(0.0)
        
        transition = TrimmedCurve.lineByPoseCoordinates(self.currentWaypoint.cartesian, startCoordinates) # can be any curve type
        transition.calculateCriticalVelocity(**vaa)
        nextSpeed, _ = transition.setVelocityProfile(**vaa, start=self._currentSpeed, end=criticalVelocities[-1])
        
        if c1 is not None:
            c1.calculateCriticalVelocity(**vaa)
            nextSpeed, _ = c1.setVelocityProfile(**vaa, start=nextSpeed, end=criticalVelocities[0])
        
        for cVel, seg in zip(criticalVelocities[1:], toolpath[1:]):
            nextSpeed, newEnd = seg.setVelocityProfile(**vaa, start=nextSpeed, end=cVel)

        if task.WorkMethod == "PATH" or epoch.topLayer:
            criticalVelocities[-1] = 0.0
            print("Finalizing velocity profile for last layer.")
        
        if c2 is not None:
            c2.calculateCriticalVelocity(**vaa)
            nextSpeed, newEnd = c2.setVelocityProfile(**vaa, start=nextSpeed, end=criticalVelocities[-1])  
            self._currentSpeed = nextSpeed     

        idx = -1
        while newEnd > 0:
            startSpeed = toolpath[idx].startSpeed
            toolpath[idx].resetVelocityProfile()
            nextSpeed, newEnd = toolpath[idx].setVelocityProfile(**vaa, start=startSpeed, end=newEnd)
            idx -= 1

        # discretization
        pseg = path.newSegment()
        initialT = transition.discretize(pseg.Waypoints, self.dt, self._initialT)

        pseg = path.newSegment()
        initialT = c1.discretize(pseg.Waypoints, self.dt, initialT)
        for seg in toolpath[1:]:
            pseg = path.newSegment()
            initialT = seg.discretize(pseg.Waypoints, self.dt, initialT)
        
        pseg = path.newSegment()
        self._initialT = c2.discretize(pseg.Waypoints, self.dt, initialT)

        if self._debug:
            for wp in path:
                xyz = wp.cartesian
                self.a.plot(xyz[0], xyz[1], xyz[2],  marker='x', color='r')
            self.a.set_aspect('equal')
        
        time0 = time()
        path.inverse(self.currentWaypoint, kin)
        print(f"Inverse kinematics time: {time() - time0:.2f} s for {len(path)} waypoints.")

        self.currentWaypoint = pseg.Waypoints[-1]
        # payload = []
        # for wp in path:
        #     payload.append(wp)
        
        task._actions.append(Move(task, path))
        task._actions.append(Extrude(task, epoch.layerHeight))

        #     seg = PathSegment()
        #     path.appendSegment(seg)
        #     segment.discretize(seg._Waypoints, dt=self.fimData.dt)

                
        # # self.currentWaypoint = rep[0]
        # if task.WorkMethod == "LINEAR":
        #     self._assignLIN(task)
            
        # elif task.WorkMethod == "PATH":
        #     raise NotImplementedError("PATH movement not implemented yet.")
        # elif task.WorkMethod == "CONSECUTIVEPATH":


        #     raise NotImplementedError("CONSECUTIVEPATH movement not implemented yet.")
        # else:
        #     raise NotImplementedError(f"WorkMethod {task.WorkMethod} not implemented yet.")

    def unpackMoveToAction(self, kin: 'Screwkincalc') -> None:
        task = self._taskCache.last
        assert len(task.AssignedObjects) == 1
        assert isinstance(task.AssignedObjects[0], Element) # necessary?
        
        if task.WorkMethod == "LINEAR":
            targetPose = task.AssignedObjects[0].getTargetPose(self.currentWaypoint, task.WorkMethod)
            payload = self._generateLIN(targetPose, kin, mode='travel')
            task._actions.append(Move(task, payload))
        elif task.WorkMethod == "CIRCULAR":
            raise NotImplementedError("CIRCULAR movement not implemented yet.")
        elif task.WorkMethod == "PTP":
            raise NotImplementedError("JOINT movement not implemented yet.")
        elif task.WorkMethod == "PATH":
            raise NotImplementedError("PATH movement not implemented yet.")
        elif task.WorkMethod == "CONSECUTIVEPATH":
            raise NotImplementedError("CONSECUTIVEPATH movement not implemented yet.")
        else:
            raise NotImplementedError(f"WorkMethod {task.WorkMethod} not implemented yet.")
            
    def _generateLIN(self, targetPose: 'Waypoint', kin: 'Screwkincalc', mode: str = 'fabrication', startV: float = 0, endV: float = 0) -> None:
        vaa = self.vaa(mode)
        line = TrimmedCurve.lineByPoseCoordinates(self.currentWaypoint.cartesian, targetPose.cartesian)
        line.calculateCriticalVelocity(**vaa)
        line.setVelocityProfile(**vaa, start=startV, end=endV)
        discretizedPath: List['Waypoint'] = []
        line.discretize(discretizedPath, dt=self.dt)
        discretizedPath.append(targetPose)

        A = np.round(self.currentWaypoint.rot[0:3,2]/np.linalg.norm(self.currentWaypoint.rot[0:3,2]), decimals=8)
        B = np.round(targetPose.rot[0:3,2]/np.linalg.norm(targetPose.rot[0:3,2]), decimals=8)
        theta = np.arccos(np.dot(A,B))
        duration = theta / self.angularVelocity
        discreteSteps = int(duration / self.dt)
        pathLength = len(discretizedPath)
        print(pathLength > discreteSteps)
        normals = []
        for n in range(discreteSteps):
            t = n / discreteSteps
            normal = A * (1 - t) + B * t
            normal = np.round(normal / np.linalg.norm(normal), decimals=8)
            normals.append(normal)
        
        if pathLength > discreteSteps:
            normals.extend([B] * (pathLength - discreteSteps))
        elif pathLength < discreteSteps:
            coords = discretizedPath[-1].cartesian
            for n in range(discreteSteps - pathLength):
                additionalWP = Waypoint(coord=coords)
                discretizedPath.append(additionalWP)
        
        refRot = self.currentWaypoint.rot
        previous = self.currentWaypoint.jointangles
        for n, wp in zip(normals, discretizedPath):
            refRot = wp.rotByNormalAndReference(refRot, targetNormal=n)
            previous = wp.inverse(previous, kin)
        
        payload = Path()
        payload.extend(discretizedPath)

        # if self._debug:
        #     for wp in payload:
        #         xyz = wp.cartesian
        #         self.a.plot(xyz[0], xyz[1], xyz[2],  marker='x', color='g')
        #     self.a.set_aspect('equal')

        self.currentWaypoint = targetPose
        return payload

    #region old code
    # def drawVelocity(self, layerID: int = 0) -> None:
    #     fig, (ax1, ax2) = plt.subplots(nrows=2)
    #     layer = self._layers[layerID]

    #     layer.draw2D(ax1)
    #     layer.drawVelocityProfile(ax2)

    # def drawPath(self):
    #     fig = plt.figure()
    #     ax = fig.add_subplot(projection='3d')
    #     FIMdata.wpPlot(self._discretizedTransition, ax)
    #     for layer in self._layers:
    #         FIMdata.wpPlot(layer._pathDiscretized, ax)
    #     plt.show(block=True)
    
    # @staticmethod
    # def wpPlot(wpList, ax: plt.Axes):
        # x, y, z = [], [], []
        # for wp in wpList:
        #     x.append(wp._cartesian[0])
        #     y.append(wp._cartesian[1])
        #     z.append(wp._cartesian[2])
        # ax.plot(x, y, z, marker='o')
    #endregion
    #endregion old code


    
class SpatialStructureElement(IFCroot):
    def __init__(self, placement: 'Placement') -> None:
        """
        ifcData: dictionary containing the IFC data
        """
        super().__init__()
        self._ObjectPlacement: 'Placement' = placement
        self._Representation: dict = {}
    
    #region properties
    @property
    def GlobalId(self) -> str:
        return self._ifcData.get('GlobalId')
    
    @property
    def Name(self) -> str:
        return self._ifcData.get('Name')
    
    @property
    def Description(self) -> str:
        return self._ifcData.get('Description')
    
    @property
    def ObjectType(self) -> str:
        """
        Get the object type of the site.
        """
        return self._ifcData.get('ObjectType')
    
    @property
    def LongName(self) -> str:
        """
        Get the long name of the site.
        """
        return self._ifcData.get('LongName')
    
    @property
    def CompositionType(self) -> str:
        """
        Get the composition type of the site.
        """
        return self._ifcData.get('CompositionType')
    #endregion 

    @classmethod
    def byGraphDict(cls, record: dict) -> 'SpatialStructureElement':
        """
        Create a SpatialStructureElement from a graph dictionary.
        """
        cObj = cls(
            getImport(record['ObjectPlacement'])
        )
        cObj.registerIFCdata(record['ifcData'])
        return cObj

class Site(SpatialStructureElement):
    def __init__(self, placement: 'Placement') -> None:
        super().__init__(placement)

    #region properties
    @property
    def SiteAddress(self) -> str:
        """
        Get the site address.
        """
        return self._ifcData.get('SiteAddress')
    
    @property
    def LandTitleNumber(self) -> str:
        """
        Get the land title number.
        """
        return self._ifcData.get('LandTitleNumber')
    
    @property
    def RefElevation(self) -> float:
        """
        Get the reference elevation of the site.
        """
        return self._ifcData.get('RefElevation')
    
    @property
    def RefLatitude(self) -> float:
        """
        Get the reference latitude of the site.
        """
        return self._ifcData.get('RefLatitude')
    
    @property
    def RefLongitude(self) -> float:
        """
        Get the reference longitude of the site.
        """
        return self._ifcData.get('RefLongitude')
    #endregion

class Space(SpatialStructureElement):
    def __init__(self, placement: 'Placement') -> None:
        super().__init__(placement)

class Element(IFCroot):
    """
    Class for the elements in the FIM project. Provides methods for reading and interpreting FIM-IFC files.
    """
    def __init__(self) -> None:
        super().__init__()
        self._ObjectPlacement: Placement = None # OPTIONAL if no Representation is present
        self._Decomposes: Element = None
        self._AggregatedNodes: List[Node] = []  # List of nodes that are aggregated by this element
        self._IsDecomposedBy: List[Element] = []
        self._Representation: dict = {}
        self._HasAssignments: List = []  # List of assignments (e.g., processes) assigned to this element
    
    #region properties
    @property
    def AggregatedNodes(self) -> List[Node]:
        """
        Get the aggregated nodes.
        """
        return self._AggregatedNodes

    @property
    def Description(self) -> str:
        return self._ifcData.get('Description')
   
    @property
    def element_id(self) -> str:
        return self._ifcData.element_id
    
    @property
    def GlobalId(self) -> str:
        return self._ifcData.get('GlobalId')
     
    @property
    def isDecomposed(self) -> bool:
        """
        Check if the element is decomposed.
        """
        return len(self._AggregatedNodes) > 0 or len(self._IsDecomposedBy) > 0
    
    @property
    def IsDecomposedBy(self) -> List[Node]:
        """
        Get the decomposed elements.
        """
        return self._IsDecomposedBy
    
    @property
    def Name(self) -> str:
        return self._ifcData.get('Name')
    
    @property
    def ObjectPlacement(self) -> 'Placement':
        """
        Get the object placement of the element.
        """
        return self._ObjectPlacement

    @property
    def Tag(self) -> str:
        return self._ifcData.get('Tag')
    #endregion

    #region methods
    def addRepresentation(self, RepresentationIdentifier: str, geometry: 'Geometry') -> None:
        """
        Add a representation to the element.
        """
        self._Representation[RepresentationIdentifier] = geometry
    
    def addDecomposes(self, element: 'Element') -> None:
        """
        Add a decomposed element to the element.
        """
        if not isinstance(element, Element):
            raise TypeError("Element must be an instance of Element.")
        self._Decomposes = element
    
    def addIsDecomposedBy(self, element: 'Element') -> None:
        """
        Add an element that decomposes this element.
        """
        if not isinstance(element, Element):
            raise TypeError("Element must be an instance of Element.")
        self._IsDecomposedBy.append(element)
    
    def addAggregatedNodes(self, nodes: List[Node]) -> None:
        """
        Add nodes that are aggregated by this element.
        """
        if not isinstance(nodes, list):
            raise TypeError("Node must be a list of Nodes.")
        self._AggregatedNodes.extend(nodes)
    
    def addAssignments(self, assignment) -> None:
        """
        Add an assignment to the element.
        """
        self._HasAssignments.append(assignment)
    
    def getAABBcorners(self) -> List['Point']:
        """
        Get the axis-aligned bounding box corners of the element.
        """
        rep: 'AdvancedBrep' = self._Representation.get('Body')
        if rep is None:
            raise ValueError("Representation with ID 'Body' not found.")
        
        aBndBox = Bnd.Bnd_Box()
        for shape in rep:
            BRepBndLib.brepbndlib.Add(shape, aBndBox)
        return [Point([aBndBox.CornerMin().X(), aBndBox.CornerMin().Y(), aBndBox.CornerMin().Z()]),
                Point([aBndBox.CornerMax().X(), aBndBox.CornerMax().Y(), aBndBox.CornerMax().Z()])]

    def getElementLocation(self) -> Union[None, 'Placement']:
        """
        Get the location of the element.
        """
        return self._ObjectPlacement
        
    def getRepresentation(self, RepId:str) -> Union['Geometry', 'Shape']:
        """
        Get the representation of the element.
        """
        rep = self._Representation.get(RepId)
        if rep is None:
            return []
            # raise ValueError(f"Representation with ID {RepId} not found.")
        return rep
    
    @abstractmethod
    def getTargetPose(self, startWP, workmethod) -> 'Waypoint':
        pass

    def setObjectPlacement(self, placement: 'Placement') -> None:
        """
        Set the object placement of the element.
        """
        if not isinstance(placement, Placement):
            raise TypeError("Placement must be an instance of Placement.")
        self._ObjectPlacement = placement

    def translateTo(self, targetOffset: NDArray[np.float64]) -> bool:
        """
        Translate the element by a vector.
        """
        for rep in self._Representation.values():
            for geom in rep:
                geom.translateTo(targetOffset)

    @classmethod
    def byGraphType(cls, ifcData: Dict[str, Node]) -> 'Element':
        """
        Create a BuiltElement from a dictionary.
        """
        if ifcData is None:
            raise ValueError("No IFC data provided.")
        
        if "IfcWall" in ifcData['ifcData'].labels:
            obj = createGraphDict(Wall, ifcData)
        elif "IfcBeam" in ifcData['ifcData'].labels:
            obj = createGraphDict(Beam, ifcData)
        elif "IfcColumn" in ifcData['ifcData'].labels:
            obj = createGraphDict(Column, ifcData)
        elif "IfcVirtualElement" in ifcData['ifcData'].labels:
            obj = createGraphDict(VirtualElement, ifcData)
        elif "IfcFabricationLayer" in ifcData['ifcData'].labels:
            obj = createGraphDict(PrintingLayer, ifcData)
        elif "IfcPrintingSection" in ifcData['ifcData'].labels:
            obj = createGraphDict(PrintingSection, ifcData)
        elif "IfcPrintingTransition" in ifcData['ifcData'].labels:
            obj = createGraphDict(PrintingTransition, ifcData)
        else:
            raise ValueError(f"Unknown element type: {ifcData['ifcData'].labels}")

        return obj
    
    @classmethod
    def byGraphDict(cls, record: dict) -> 'Element':
        """
        Create an Element from a graph dictionary.
        """
        cObj = cls()
        cObj.registerIFCdata(record['ifcData'])
        return cObj
    #endregion

class BuiltElement(Element):
    """
    Base class for all elements in the FIM project. Provides methods for reading and interpreting FIM-IFC files.
    """
    def __init__(self) -> None:
        super().__init__()
    
class Wall(BuiltElement):
    """
    Wall element in the FIM project. Provides methods for reading and interpreting FIM-IFC files.
    """
    def __init__(self) -> None:
        super().__init__()
    
    def getTargetPose(self, startWP, workmethod) -> 'Waypoint':
        return None

class Beam(BuiltElement):
    """
    Beam element in the FIM project. Provides methods for reading and interpreting FIM-IFC files.
    """
    def __init__(self) -> None:
        super().__init__()
    
class Column(BuiltElement):
    """
    Column element in the FIM project. Provides methods for reading and interpreting FIM-IFC files.
    """
    def __init__(self) -> None:
        super().__init__()
    
    def getTargetPose(self, startWP, workmethod) -> 'Waypoint':
        return None

class VirtualElement(Element):
    def __init__(self) -> None:
        super().__init__()
    
    def getTargetPose(self, startWP: 'Waypoint', workMethod: str) -> 'Waypoint':
        if workMethod == "LINEAR" or workMethod == "PTP":
            frame = self._ObjectPlacement._RelativePlacement
            n = -frame.normal.toArray().reshape((3,))
            wp = Waypoint(frame.origin.toArray().reshape((3,)), normal=n)
            wp.rotByNormalAndReference(startWP.rot)
        elif workMethod == "CIRCULAR":
            pass
        elif workMethod == "PATH":
            pass
        elif workMethod == "CONSECUTIVEPATH":
            pass
        return wp

class PrintingEpoch(BuiltElement, ABC):
    def __init__(self) -> None:
        super().__init__()
        # self._Path: Path = None
    
    #region properties 
    @property
    def assignedTask(self) -> 'Task':
        # assumption: printing epoch only has one assigned task
        if len(self._HasAssignments) == 0 or not isinstance(self._HasAssignments[0], Task):
            return None
        else:
            return self._HasAssignments[0]
    
    @property
    def hasPath(self) -> bool:
        return self.getRepresentation('Toolpath') is not []

    @property
    def path(self) -> List['Curve']:
        if self.hasPath:
            return self.getRepresentation('Toolpath')
        else:
            path = []
            for elem in self._IsDecomposedBy:
                path.extend(elem.getRepresentation('Toolpath'))
            return path
    
    @property
    def segmentedPath(self) -> List['Curve']:
        segPath = []
        for c in self.path:
            if isinstance(c, CompositeCurve):
                segPath.extend(c.Segments)
            else:
                segPath.extend(c)
        return segPath

    @property
    def slice(self) -> 'Surface':
        surf = self._Representation.get('Slice', None)
        if surf is not None and len(surf) == 1:
            return surf[0]
        else:
            return None

    @property
    def nCurves(self) -> int:
        nc = 0
        for cc in self.path:
            nc += cc.nCurves
        return nc
    #endregion properties

    #region methods
    def draw2D(self, ax: plt.Axes) -> None:
        for c in self.path:
            c.draw2D(ax)
    #endregion methods

class PrintingLayer(PrintingEpoch):
    Layers: List['PrintingLayer'] = [] # registered layers

    def __init__(self) -> None:
        super().__init__()
        #region protected
        self._layerTimeActual: float = 0 # time to print layer in seconds
        self._topLayer: bool = False
        self._previousLayer: 'PrintingLayer' = None
        self._layerIdx = len(PrintingLayer.Layers)
        PrintingLayer.Layers.append(self)
        #endregion
    
    #region Properties
    @property
    def layerLength(self) -> float:
        l = 0
        for c in self.path:
            l += c.length
        return l
    
    # @property
    # def accelerationLimit(self) -> float:
    #     return PrintingLayer._maxAccel
    
    # @property
    # def targetMeanVelocity(self) -> float:
    #     return self.length / self._layerTimeTarget
    
    @property
    def isPlanar(self) -> bool:
        surf = self._Representation.get('Slice', None)
        if surf is not None and len(surf) == 1:
            return surf[0].isPlanar
        else:
            return False
    
    @property
    def isHorizontal(self) -> bool:
        surf = self._Representation.get('Slice', None)
        if surf is not None and len(surf) == 1:
            return surf[0].isHorizontal
        else:
            return False
    
    @property
    def layerHeight(self) -> Union[None, float]:
        if self.isHorizontal and self.isPlanar:
            layerSlice: Plane = self.slice
            if self._layerIdx == 0:
                return layerSlice.origin.coordinates[2] - layerSlice._translatedBy[2]
            else:
                Q = layerSlice.origin.coordinates
                otherSurf = self.Layers[self._layerIdx - 1].slice
                P = otherSurf.origin.coordinates
                PQ = Q - P
                d = np.dot(PQ, otherSurf.normal.DirectionRatios)
                return d
        return None
    
    @property
    def layerTimeActual(self) -> float:
        return sum([c.curveTime for c in self._path])
    
    @property
    def firstWP(self) -> 'Waypoint':
        return self._pathDiscretized[0]
    
    @property
    def topLayer(self) -> bool:
        return self._topLayer
    
    @topLayer.setter
    def topLayer(self, value: bool) -> None:
        self._topLayer = value
    #endregion

    #region methods
    
    def getWaypoints(self):
        return self._pathDiscretized

    @classmethod
    def setLayerTime(cls, value: float) -> None:
        cls._layerTimeTarget = value
    
    @staticmethod
    def setAccelerationLimit(value: float) -> None:
        Curve._maxAccel = value


    def _registerSelf(self) -> None:
        PrintingLayer._registeredLayers.append(self)

    def setData(self, path, surfaces) -> None:
        # TODO: maybe not necessary
        
        # self._readPath()
        self._path = path
        self._slice = surfaces

    # def _readPath(self) -> None:
    #     # get Axis Representation and respective ParentCurves
    #     axisRep = [r for r in self._ifcData.Representation.Representations if r.RepresentationIdentifier == 'Axis'][0]
    #     pc = [seg.ParentCurve for seg in axisRep.Items[0].Segments]
        
    #     # TODO: data model needs to be updated to support IfcSurfaceCurve
    #     surf = self._readSurface()[0] # assuming there is only one surface, TODO: fix that

    #     curveList = []
    #     for curve in pc:
    #         if curve.is_a("IfcPolyline"):
    #             cObj = Line(curve, surf, self)
    #         elif curve.is_a("IfcTrimmedCurve"):
    #             if curve.BasisCurve.is_a("IfcCircle"):
    #                 cObj = Arc(curve, surf, self)
    #             elif curve.BasisCurve.is_a("IfcLine"):
    #                 cObj = Line(curve, surf, self)
    #             else:
    #                 cObj = ElipseArc(curve, surf, self)
    #         # elif curve.is_a("IfcBSplineCurveWithKnots"):
    #         #     cObj = NurbsCurve(curve, surf, self)
    #         else:
    #             logging.error(f"Curve type {curve} not available")
    #         curveList.append(cObj)
        
    #     self._path = curveList
    #     self._surface = [surf]
    
    # def _readSurface(self) -> None:
    #     surfList = []
    #     rep = [r for r in self._ifcData.Representation.Representations if r.RepresentationIdentifier == 'Surface'][0]
    #     for surf in rep.Items:
    #         if surf.is_a("IfcCurveBoundedPlane"):
    #             surfList.append(CurveBoundedPlane(surf, self))
    #         elif surf.is_a("IfcBSplineSurfaceWithKnots"):
    #             logging.warning(f"Surface type {surf} not implemented yet.")
    #         else:
    #             logging.warning(f"Surface type {surf} not available")
    #     return surfList
    
    def scale(self) -> None:
        """
        scales path segments and layer surface
        """
        for item in self._path:
            item.scale()
        
        for item in self._slice:
            item.scale()
    
    def offset(self, offset: NDArray[np.float64]) -> None:
        # TODO: implement
        for curve in self._path:
            curve.translate(offset)
        for surf in self._slice:
            surf.translate(offset)

    def draw2D(self, ax: plt.Axes) -> None:
        """
        Draws the layer path as a 2D plot. Returns
        """
        for curve in self.path:
            pts = curve.draw()
            ax.plot(pts[0], pts[1], color = 'black', label = None)
        ax.set_xlabel("x [m]")
        ax.set_ylabel("y [m]")
        ax.set_aspect('equal', adjustable='box')
    
    def drawVelocityProfile(self, ax: plt.Axes) -> None:
        transitionCurve = self._path[0]
        idx = np.argwhere(transitionCurve._velocity[0] == 0.0)[1,0]
        vStart = transitionCurve._velocity[:, 0:idx]
        vEnd   = transitionCurve._velocity[:, idx:]

        ax.plot(vStart[0], vStart[1], color = 'black')
        t = vStart[0, -1]
        for curve in self._path[1:]:
            v = curve._velocity
            v[0] += t
            t = v[0, -1]

            ax.plot(v[0], v[1], color = 'black')

        tValues = vEnd[0] + t
        ax.plot(tValues, vEnd[1], color = 'black')

        ax.set_xlabel("time t [s]")
        ax.set_ylabel("Velocity v [m/s]")
    
    def getTargetPose(self, startWP, workmethod):
        return None

    def setInitialCurveVelocities(self, start: float) -> float:
        for idx, curve in enumerate(self._path):
            newT, start = curve.setInitialVelocity(idx, start)
            curve.curveTime = newT

        newT, start = self._path[0].setInitialVelocity(len(self._path), start)
        self._path[0].curveTime += newT
        
        return start
            
    def discretize(self, dt:float, initialT:float) -> float:
        for idx, curve in enumerate(self._path):
            initialT = curve.discretize(self._pathDiscretized, idx, dt, initialT)

        initialT = self._path[0].discretize(self._pathDiscretized, idx+1, dt, initialT)
        return initialT

    def __str__(self) -> str:
        if isinstance(self._ifcData, Node):
            return self._ifcData['Name']
        else:
            return self._ifcData.Name
    #endregion

class PrintingSection(PrintingEpoch):
    def __init__(self):
        super().__init__()
        self._Decomposes: PrintingLayer
    
    def getTargetPose(self, startWP, workmethod):
        return None
    
    def layerLength(self) -> float:
        return self._Decomposes.layerLength

class PrintingTransition(VirtualElement):
    def __init__(self) -> None:
        super().__init__()
        self._targetMeanVelocity = 0.01
        # self._registeredLayers.remove(self)
    
    @property
    def targetMeanVelocity(self) -> float:
        return self._targetMeanVelocity
    
    def getTargetPose(self, startWP, workmethod):
        return None

    def setData(self) -> None:
        pass

    def _registerSelf(self) -> None:
        pass
