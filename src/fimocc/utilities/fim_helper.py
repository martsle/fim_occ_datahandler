from typing import Dict, TYPE_CHECKING
from neo4j import Record 
from neo4j.graph import Node
import string, uuid
from collections import OrderedDict

importedGeometry = {}
chars = string.digits + string.ascii_uppercase + string.ascii_lowercase + "_$"

if TYPE_CHECKING:
    from src.fimocc.fimdata import Process

class ProxyNode():
    def __init__(self, nodeId: str = '') -> None:
        self.element_id: str = nodeId

def newGUID():
        g = uuid.uuid4().hex
        bs = [int(g[i : i + 2], 16) for i in range(0, len(g), 2)]

        def b64(v, l=4):
            return "".join([chars[(v // (64**i)) % 64] for i in range(l)][::-1])

        return "".join([b64(bs[0], 2)] + [b64((bs[i] << 16) + (bs[i + 1] << 8) + bs[i + 2]) for i in range(1, 16, 3)])

def createGraphDict(cls, ifcData: Dict[str, Node]):
    eID = ifcData['ifcData'].element_id
    g = importedGeometry.get(eID, None)
    if not g:
        g = cls.byGraphDict(ifcData)
        importedGeometry[eID] = g
    return g

# def createGraphNode(cls, ifcData: Node) -> 'object':
#     """Create an import of a geometry from an IFC Node."""
#     if not isinstance(ifcData, Node):
#         raise TypeError(f"Expected ifcData to be Node, got {type(ifcData)}")
#     eID = ifcData.element_id
#     g = importedGeometry.get(eID, None)
#     if not g:
#         g = cls({'ifcData': ifcData})
#         importedGeometry[eID] = g
#     return g

def getImport(ifcData: Node) -> 'object':
    """Retrieve an imported geometry by its IFC data."""
    return importedGeometry.get(ifcData.element_id)

def rec2dict(record: Record) -> dict:
    """Convert a record to a dictionary."""
    return {k: v for k, v in record.items() if v is not None and v != []}