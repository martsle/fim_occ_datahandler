from abc import ABC, abstractmethod
from typing import TYPE_CHECKING, List, Tuple
from neo4j.graph import Node
import numpy as np
from numpy.typing import NDArray
import matplotlib.pyplot as plt
from matplotlib.widgets import Slider
from time import time
from collections import OrderedDict

from fimkin import Waypoint, Path

from ..fimdata import FIMproject, Element, Move, Extrude, PrintingEpoch, Task, TaskCache
from ..geometry import Point, Line, TrimmedCurve, Curve, Geometry, Shape, Axis3D, CompositeCurve
from ..utilities import importedGeometry

if TYPE_CHECKING:
    from ..fimdata import Process, VirtualElement, PrintingLayer, Placement, BuiltElement, Site, Space
    from multiprocessing import Queue
    from OCC.Core import gp
    from matplotlib.axes import Axes


class FIMconnection(ABC):
    def __init__(self, debug: bool = False) -> None:
        self._fimData = FIMproject(debug=debug)
        self._fimData.setLayers()
        self._kinematicSolver = None
        
        # caches:
        self._numberOfLayers: int = 0
        self._currentLayer: int = 0
        self._currentSpeed: float = 0.0
        self._currentWaypoint: 'Waypoint' = None
        
        # import settings
        self._layerTransitionDef: dict = {
            'start': 0.0,
            'end': 0.0,
            'index': 0
        }

        self._debug = debug
        if debug:
            self.f = plt.figure()
            self.a = self.f.add_axes([0.1,0.1,0.8,0.8], projection='3d')

    #region properties
    @property
    def activeComponent(self) -> 'Element':
        return self._fimData.activeComponent

    @property
    def currentWaypoint(self) -> 'Waypoint':
        return self._currentWaypoint
    
    @currentWaypoint.setter
    def currentWaypoint(self, waypoint: 'Waypoint') -> None:
        self._currentWaypoint = waypoint
    
    @property
    def fimData(self) -> FIMproject:
        return self._fimData
    
    @property
    def initialT(self) -> float:
        return self._fimData._initialT
    
    @initialT.setter
    def initialT(self, t: float) -> None:
        self._fimData._initialT = t
    
    @property
    def kinematicSolver(self):
        return self._kinematicSolver
    
    @kinematicSolver.setter
    def kinematicSolver(self, solver) -> None:
        self._kinematicSolver = solver
    
    @property
    def pathStartIndex(self) -> int:
        return self._layerTransitionDef['index']
    
    @pathStartIndex.setter
    def pathStartIndex(self, index: int) -> None:
        self._layerTransitionDef['index'] = index

    @property
    def scaleFactor(self) -> float:
        return self._fimData._scaleFactor
    #endregion

    #region session management
    @abstractmethod
    def startSession(self):
        pass

    @abstractmethod
    def closeSession(self):
        pass
    #endregion

    def countLayers(self) -> int:
        return 0

    def extractTasks(self, actions: 'Queue') -> None:
        self.startSession()
        
        self._numberOfLayers = self.countLayers()
        self._currentLayer = 0
        skipping = True

        task = self.readRootProcess()
        while task is not None:
            task = self.readNextTask(task)
            self.unpackAssignedEntities()
            self.fimData.unpackTaskActions(self._kinematicSolver)
            if len(self.fimData.taskCache.last._actions) > 0:
                actions.put(self.fimData.taskCache.last._actions)
            if skipping and self._currentLayer == self.fimData.layerLimit:
                print("Reached layer limit, skipping remaining print tasks.")
                task = self.skipToEND()
                skipping = False
        
        print("Done!")
        self.closeSession()

    def fit2buildPlate(self, builtPlate: List[NDArray[np.float64]]) -> None:
        self._fimData.calculateOffset(builtPlate)
        self._fimData.translateComponentToOffset()
        self._fimData.transformPlacements()

    @abstractmethod
    def getStartingElement(self) -> 'VirtualElement':
        pass

    def initiateImport(self) -> None:
        self.importPlacements()
        self.readSiteDefinition()
        self.readRobotWorkspaces()
        self.readComponents()

    @abstractmethod
    def importPlacements(self) -> None:
        pass

    @abstractmethod
    def moveStartingElement(self, targetCoordinate: 'gp.gp_Pnt') -> None:
        pass

    @abstractmethod
    def _readBRep(self):
        pass
    
    @abstractmethod
    def readFirstLayer(self) -> 'PrintingLayer':
        pass

    @abstractmethod
    def readSiteDefinition(self) -> None:
        pass

    @abstractmethod
    def readRobotWorkspaces(self) -> None:
        pass

    @abstractmethod
    def readRootProcess(self, taskCache: OrderedDict) -> None:
        pass

    @abstractmethod
    def readComponents(self) -> None:
        pass
    
    @abstractmethod
    def readNextTask(self, task: Node) -> 'Process':
        pass
    
    def selectLayerTransitionPosition(self, segmentLim: float = 0.005) -> None:
        ve = self.getStartingElement()
        startPoint = ve.ObjectPlacement._RelativePlacement.origin
        layer0 = self.readFirstLayer()
        self.unpackAggregates(layer0)

        selectable: List['TrimmedCurve'] = []
        cc: 'CompositeCurve'
        for cc in layer0.path:
            for curve in cc.Segments:
                if curve.length > segmentLim:
                    selectable.append(curve)

        d = 10000.0
        for c in layer0.segmentedPath:
            c2p = c.distanceToPoint(startPoint)
            if c2p < d:
                d = c2p
                selectedCurve = c

        cIdx = selectable.index(selectedCurve)
        maxlen = max([c.length for c in selectable])

        sliderinit = selectedCurve.getClosestIndexOfPoint(startPoint)
        
        f = plt.figure()
        a: 'Axes' = f.add_axes([0.1, 0.3, 0.8, 0.65])

        axPos = f.add_axes([0.15, 0.2, 0.7, 0.03])
        posSlider = Slider(
            ax=axPos,
            label="Position [-]", 
            valmin=0.0, 
            valmax=1.0 - segmentLim/maxlen, 
            valinit=sliderinit, 
            valstep=0.01)

        axWidth = f.add_axes([0.15, 0.1, 0.7, 0.03])
        wdtSlider = Slider(
            ax=axWidth,
            label="Width [m]",
            valmin=segmentLim,
            valmax=maxlen * (1.0 - posSlider.val),
            valinit=segmentLim,
            valstep=0.001
            )

        lines = []
        for idx, curve in enumerate(selectable):
            if idx == cIdx:
                color = "r"
            else:
                color = "y"
            points = curve.evaluateCoordsOverRange(np.array([posSlider.val, posSlider.val + wdtSlider.val/curve.length]))
            lines.append(a.plot(points[0], points[1], marker="x", c=color, picker=True, linewidth=2)[0])
            if posSlider.val + wdtSlider.val/curve.length > 1.0:
                lines[-1].set(picker=False, visible=False)
        
        layer0.draw2D(a)

        def onpick(event) -> None:
            nonlocal cIdx
            nonlocal lines

            lines[cIdx].set(color='y')
            cIdx = lines.index(event.artist)
            lines[cIdx].set(color='r')
            a.set_title("Close to confirm selection of red point.")
            f.canvas.draw()

        def updateTransition() -> None:
            for l, s in zip(lines, selectable):
                if s is None:
                    continue
                p1 = posSlider.val + wdtSlider.val/s.length
                if p1 <= 1.0:
                    points = s.evaluateCoordsOverRange([posSlider.val, p1])
                    l.set(xdata=points[0], ydata=points[1], picker=True, visible=True)
                else:
                    l.set(picker=False, visible=False)
        
        def updatePosition(_) -> None:
            updateTransition()
            wdtSlider.valmax = maxlen * (1.0 - posSlider.val)
            wdtSlider.ax.set_xlim(wdtSlider.valmin, wdtSlider.valmax)
        
        def updateWidth(_) -> None:
            updateTransition()
            posSlider.valmax = 1.0 - wdtSlider.val/maxlen
            posSlider.ax.set_xlim(posSlider.valmin, posSlider.valmax)

        posSlider.on_changed(updatePosition)
        wdtSlider.on_changed(updateWidth)

        f.canvas.mpl_connect("pick_event", onpick)
        a.set_title("Select point to set as a start-end point, or close for default.")
        plt.show(block=True)

        if not lines[cIdx]._visible:
            cIdx = -1
            for n, l in enumerate(lines):
                if l._visible:
                    cIdx = n
                    break
        # else:
        #     Curve.transitionPosition = posSlider.val
        #     Curve.transitionWidth = wdtSlider.val

        #TODO: transition shift needs better solution for components with different layer paths
        startPt = selectable[cIdx].evaluateAt(posSlider.val)
        startPt.SetZ(self.fimData.offset[2])
        self.moveStartingElement(ve, startPt)

        self.fimData.layerTransitionIdx = layer0.segmentedPath.index(selectable[cIdx])

        self.fimData.layerTransitionDef['start'] = posSlider.val
        self.fimData.layerTransitionDef['end'] = posSlider.val + wdtSlider.val/selectable[cIdx].length
    
    def setConditions(self, **kwargs) -> None:
        self._fimData.setConditions(**kwargs)

    def setInitialWaypointByJC(self, jc: List[float]) -> None:
        waypoint = Waypoint.byJC(jc, self._kinematicSolver)
        self.fimData.currentWaypoint = waypoint
    
    def skipToEND(self) -> None:
        pass

    @abstractmethod
    def unpackAggregates(self, entity: 'Element') -> None:
        pass

    def unpackAssignedEntities(self) -> None:
        for entity in self.fimData.taskCache.last.AssignedNodes:
            element = self.unpackEntity(entity)
            if "IfcFabricationLayer" in entity._labels:
                self._currentLayer += 1
                if self._currentLayer == self._numberOfLayers or self.fimData.layerLimit == self._currentLayer:
                    element.topLayer = True
            self.fimData.taskCache.last.addAssignedObject(element)
    
    @abstractmethod
    def unpackEntity(self, node: 'Node') -> 'Element':
        pass
    