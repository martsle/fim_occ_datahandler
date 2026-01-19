from abc import ABC, ABCMeta, abstractmethod
from neo4j.graph import Node
from typing import List
from typing import TYPE_CHECKING, Optional
from collections import OrderedDict

if TYPE_CHECKING:
    from ..fimdata import Element

class TaskCache(OrderedDict):
    @property
    def last(self) -> 'Process':
        return next(reversed(self.values()), None)
    
    @property
    def first(self) -> 'Process':
        return next(iter(self.values()), None)

class Process(ABC):
    def __init__(self, ifcEntity: Node, isSuccessorTo: List[Node] = [], isPredecessorTo: List[Node] = [], operatesOn: List[Node] = [], parentProcess: 'Process' = None, **kvargs) -> None:
        self._ifcData = ifcEntity

        self._actions:          'List[Action]'  = []
        self._AssignedNodes:    'List[Node]'    = operatesOn
        self._AssignedObjects:  'List[Element]' = [] # to be filled later
        self._IsPredecessorTo:  'List[Node]'    = isPredecessorTo
        self._IsSuccessorTo:    'List[Node]'    = isSuccessorTo
        self._IsNestedBy:       'List[Process]' = []
        self._Nests = parentProcess
        if parentProcess:
            parentProcess._IsNestedBy.append(self)

    #region properties 
    @property
    def AssignedNodes(self):
        return self._AssignedNodes
    
    @property
    def AssignedObjects(self):
        return self._AssignedObjects

    @property
    def hasSubprocess(self):
        return False

    @property
    def IsNestedBy(self):
        return self._IsNestedBy

    @property
    def GlobalId(self):
        return self._ifcData.get('GlobalId')

    @property
    def Name(self):
        return self._ifcData.get('Name')
    
    @property
    def NestIdx(self):
        if self.Nests is None:
            return -1
        else:
            self.Nests
        parent = self.Nests

    @property
    def Nests(self):
        return self._Nests
    
    @property
    def Description(self):
        return self._ifcData.get('Description')
    
    @property
    def Identification(self):
        return self._ifcData.get('Identification')
    
    @property
    def LongDescription(self):
        return self._ifcData.get('LongDescription')

    @property
    def elementId(self):
        return self._ifcData.element_id
    #endregion

    #region methods
    def addAction(self, action: 'Action'):
        self._actions.append(action)
    
    def addAssignedObject(self, obj: 'Element'):
        obj.addAssignments(self)
        if obj not in self._AssignedObjects:
            self._AssignedObjects.append(obj)

    def getNextProcess(self) -> Optional['Process']:
        if len(self._IsPredecessorTo) > 0: # TODO: handle multiple successors
            return self._IsPredecessorTo[0]
        return None

    def getPreviousProcess(self) -> Optional['Process']:
        return None

    def getProperty(self, prop: str):
        return self._ifcData.get(prop)
    
    @classmethod
    def byDict(cls, record: dict) -> 'Process':
        labels = record['labels']
        if 'IfcTask' in labels:
            return Task(**record)
        elif 'IfcEvent' in labels:
            return Event(**record)
        else:
            raise TypeError(f"Cannot create Process from labels: {labels}")
    #endregion

class Task(Process):
    def __init__(self, **kvargs) -> None:
        super().__init__(**kvargs)
        self._TaskTime = TaskTime(kvargs.get('schedulingTime'))

    #region properties
    @property
    def hasSubprocess(self):
        return len(self._IsNestedBy) > 0

    @property
    def Satus(self):
        return self._ifcData.get('Status')
    
    @property
    def WorkMethod(self):
        return self._ifcData.get('WorkMethod')
    
    @property
    def IsMilestone(self):
        return self._ifcData.get('IsMilestone')
    
    @property
    def Priority(self):
        return self._ifcData.get('Priority')
    
    @property
    def PredefinedType(self):
        return self._ifcData.get('PredefinedType')
    #endregion
    
    #region methods
    def isAssociated(self, type: str) -> bool:
        if not self._ifcData:
            return False
        if type in self._ifcData.labels:
            return True
        return False
    
    def readLayerPosition(self, importer):
        
        
        pass

    def addNester(self, nester: 'Process'):
        self._IsNested = True
        if nester not in self._IsNestedBy:
            self._IsNestedBy.append(nester)
    #endregion
    
class Event(Process):
    def __init__(self, **kvargs) -> None:
        super().__init__(**kvargs)
        self._EventOccurenceTime = EventTime(kvargs.get('schedulingTime'))

    #region properties
    @property
    def PredefinedType(self):
        return self._ifcData.get('PredefinedType')
    
    @property
    def EventTriggerType(self):
        return self._ifcData.get('EventTriggerType')
    
    @property
    def UserDefinedEventTriggerType(self):
        return self._ifcData.get('UserDefinedEventTriggerType')
    #endregion

class SchedulingTime(ABC):
    def __init__(self, ifcEntity: Node) -> None:
        self._ifcData = ifcEntity

    #region properties
    @property
    def Name(self):
        return self._ifcData.get('Name')
    
    @property
    def DataOrigin(self):
        return self._ifcData.get('DataOrigin')
    
    @property
    def UserDefinedDataOrigin(self):
        return self._ifcData.get('UserDefinedDataOrigin')
    #endregion

class EventTime(SchedulingTime):
    def __init__(self, ifcEntity: Node) -> None:
        super().__init__(ifcEntity)
        self._ActualDate = self._ifcData.get('ActualDate')
        self._EarlyDate = self._ifcData.get('EarlyDate')
        self._LateDate = self._ifcData.get('LateDate')
        self._ScheduledDate = self._ifcData.get('ScheduledDate')
    
    #region properties
    @property
    def ActualDate(self):
        return self._ActualDate
    
    @ActualDate.setter
    def ActualDate(self, value):
        self._ActualDate = value
    
    @property
    def EarlyDate(self):
        return self._EarlyDate
    
    @EarlyDate.setter
    def EarlyDate(self, value):
        self._EarlyDate = value
    
    @property
    def LateDate(self):
        return self._LateDate
    
    @LateDate.setter
    def LateDate(self, value):
        self._LateDate = value
    
    @property
    def ScheduledDate(self):
        return self._ScheduledDate
    
    @ScheduledDate.setter
    def ScheduledDate(self, value):
        self._ScheduledDate = value
    #endregion

class TaskTime(SchedulingTime):
    def __init__(self, ifcEntity: Node) -> None:
        super().__init__(ifcEntity)
        self._DurationType = self._ifcData.get('DurationType')
        self._ScheduleDuration = self._ifcData.get('ScheduleDuration')
        self._ScheduleStart = self._ifcData.get('ScheduleStart')
        self._ScheduleFinish = self._ifcData.get('ScheduleFinish')
        self._EarlyStart = self._ifcData.get('EarlyStart')
        self._EarlyFinish = self._ifcData.get('EarlyFinish')
        self._LateStart = self._ifcData.get('LateStart')
        self._LateFinish = self._ifcData.get('LateFinish')
        self._FreeFloat = self._ifcData.get('FreeFloat')
        self._TotalFloat = self._ifcData.get('TotalFloat')
        self._IsCritical = self._ifcData.get('IsCritical')
        self._StatusTime = self._ifcData.get('StatusTime')
        self._ActualDuration = self._ifcData.get('ActualDuration')
        self._ActualStart = self._ifcData.get('ActualStart')
        self._ActualFinish = self._ifcData.get('ActualFinish')
        self._RemainingDuration = self._ifcData.get('RemainingDuration')
        self._Completion = self._ifcData.get('Completion')
    
    #region properties
    @property
    def DurationType(self):
        return self._DurationType

    @DurationType.setter
    def DurationType(self, value):
        self._DurationType = value
    
    @property
    def ScheduleDuration(self):
        return self._ScheduleDuration
    
    @ScheduleDuration.setter
    def ScheduleDuration(self, value):
        self._ScheduleDuration = value
    
    @property
    def ScheduleStart(self):
        return self._ScheduleStart
    
    @ScheduleStart.setter
    def ScheduleStart(self, value):
        self._ScheduleStart = value
    
    @property
    def ScheduleFinish(self):
        return self._ScheduleFinish
    
    @ScheduleFinish.setter
    def ScheduleFinish(self, value):
        self._ScheduleFinish = value
    
    @property
    def EarlyStart(self):
        return self._EarlyStart
    
    @EarlyStart.setter
    def EarlyStart(self, value):
        self._EarlyStart = value
    
    @property
    def EarlyFinish(self):
        return self._EarlyFinish
    
    @EarlyFinish.setter
    def EarlyFinish(self, value):
        self._EarlyFinish = value
    
    @property
    def LateStart(self):
        return self._LateStart
    
    @LateStart.setter
    def LateStart(self, value):
        self._LateStart = value
    
    @property
    def LateFinish(self):
        return self._LateFinish
    
    @LateFinish.setter
    def LateFinish(self, value):
        self._LateFinish = value
    
    @property
    def FreeFloat(self):
        return self._FreeFloat
    
    @FreeFloat.setter
    def FreeFloat(self, value):
        self._FreeFloat = value
    
    @property
    def TotalFloat(self):
        return self._TotalFloat
    
    @TotalFloat.setter
    def TotalFloat(self, value):
        self._TotalFloat = value
    
    @property
    def IsCritical(self):
        return self._IsCritical
    
    @IsCritical.setter
    def IsCritical(self, value):
        self._IsCritical = value
    
    @property
    def StatusTime(self):
        return self._StatusTime
    
    @StatusTime.setter
    def StatusTime(self, value):
        self._StatusTime = value
    
    @property
    def ActualDuration(self):
        return self._ActualDuration
    
    @ActualDuration.setter
    def ActualDuration(self, value):
        self._ActualDuration = value

    @property
    def ActualStart(self):
        return self._ActualStart
    
    @ActualStart.setter
    def ActualStart(self, value):
        self._ActualStart = value

    @property
    def ActualFinish(self):
        return self._ActualFinish
    
    @ActualFinish.setter
    def ActualFinish(self, value):
        self._ActualFinish = value
    
    @property
    def RemainingDuration(self):
        return self._RemainingDuration
    
    @RemainingDuration.setter
    def RemainingDuration(self, value):
        self._RemainingDuration = value
    
    @property
    def Completion(self):
        return self._Completion
    
    @Completion.setter
    def Completion(self, value):
        self._Completion = value
    #endregion

class Action():
    def __init__(self, parent: 'Process', job) -> None:
        self.target = []
        self.parentProcess = parent
        self.job = job

class Move(Action):
    def __init__(self, parent: 'Process', job) -> None:
        super().__init__(parent, job)

class Extrude(Action):
    pass

class KeepAlive(Action):
    pass

class UseSensor(Action):
    pass

class EndProcess(Action):
    def __init__(self) -> None:
        super().__init__(None, None)
