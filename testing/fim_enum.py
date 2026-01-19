from enum import IntEnum, Enum, auto

class RobotType(IntEnum):
    UR10e = 1
    UR5e  = 2
    UR16e = 3
    KR120 = 4
    KR300 = 5

class RobotClass(set, Enum):
    UR   = {RobotType.UR5e, RobotType.UR10e, RobotType.UR16e}
    KUKA = {RobotType.KR120, RobotType.KR300}

class ExtruderType(Enum):
    Stoneflower = auto()

class Importer(Enum):
    File = 0
    Graph = 1