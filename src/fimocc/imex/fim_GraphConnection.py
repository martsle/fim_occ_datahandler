import numpy as np
from typing import List, Tuple
from neo4j import GraphDatabase, Driver, Session, Record, Result
from neo4j.graph import Node
import logging
from typing import TYPE_CHECKING
from OCC.Core import gp
from collections import OrderedDict

from ..fimdata import Element, Site, Space, Task, Event, Move, Process, EndProcess, TaskCache
from ..geometry import Shape, Geometry, Plane, SurfaceOfLinearExtrusion, AdvancedFace, OrientedEdge, CompositeCurve, NurbsCurve, TrimmedCurve, Curve, AdvancedBrep, Placement
from ..imex import FIMconnection
from ..utilities import createGraphDict, rec2dict, getImport, ProxyNode, newGUID

if TYPE_CHECKING:
    from ..fimdata import Process, VirtualElement, PrintingLayer
    from neo4j import Transaction


class FIMgraphConnection(FIMconnection):
    def __init__(self, connection, debug=False) -> None:
        super().__init__(debug=debug)
        self._connection = connection
        self._driver: Driver = None
        self._session: Session = None

    #region session management
    def closeSession(self):
        if self._session is not None:
            self._session.close()
            self._driver.close()
            self._driver = None
            self._session = None
    
    def startSession(self):
        if self._driver is None:
            self._driver = GraphDatabase.driver(**self._connection)
            self._session = self._driver.session(database='neo4j')   
    #endregion

    #region import methods
    def countLayers(self) -> int:
        self.startSession()
        tx = self._session.begin_transaction()

        query = """
        MATCH (layer:IfcFabricationLayer)
        RETURN count(layer) AS layerCount;
        """
        result = tx.run(query).single(strict=True)
        tx.commit()
        return result["layerCount"]

    def getStartingElement(self) -> 'VirtualElement':
        assert self.activeComponent is not None, "No active component set."
        assert len(self.activeComponent.AggregatedNodes) > 0, "Active component has no aggregated nodes."

        ve = self.activeComponent.AggregatedNodes[-1]
        return self.unpackEntity(ve)

    def importPlacements(self) -> None:
        self.startSession()
        tx = self._session.begin_transaction()
        
        query = """
        MATCH (p:IfcLocalPlacement)
        MATCH (p)-[:RelativePlacement]->(pos:IfcAxis2Placement3D)
        OPTIONAL MATCH (p)-[:PlacementRelTo]->(prt:IfcLocalPlacement)
        MATCH (zDir)<-[:Axis]-(pos)-[:RefDirection]->(refDir), (pos)-[:Location]->(loc)
        RETURN  p AS ifcData,
                {ifcData:pos, RefDirection:{ifcData:refDir, DirectionRatios:refDir.DirectionRatios}, Axis:{ifcData:zDir, DirectionRatios:zDir.DirectionRatios}, Location:{ifcData:loc, Coordinates:loc.Coordinates}} AS RelativePlacement,
                {ifcData:prt} AS PlacementRelTo;
        """
        result = tx.run(query)
        placements: List[Tuple[Placement, str]] = [(createGraphDict(Placement, rec), rec['PlacementRelTo']) for rec in result]
        for p in placements:
            if p[1]['ifcData'] is not None:
                p[0].setPlacementRelTo(createGraphDict(Placement, p[1]))
        
        self._fimData.placements.extend([p[0] for p in placements])
        tx.commit()

    def moveStartingElement(self, ve: 'VirtualElement', targetCoordinate: 'gp.gp_Pnt') -> None:
        ve.ObjectPlacement._RelativePlacement.SetLocation(targetCoordinate)
        ve.ObjectPlacement._RelativePlacement._Location.SetCoord(pnt = targetCoordinate)

        targetCoordinate.Translate(gp.gp_Vec(*(-self.fimData.offset)))
        targetCoordinate.Scale(gp.gp.Origin(), 1/self.fimData.scaleFactor)
        targetCoordinate.SetZ(0.0)  # set Z to zero to avoid precision issues

        self.startSession()
        tx = self._session.begin_transaction()
        query = """
            MATCH (ve:IfcVirtualElement {Tag: 'Init'})-[:ObjectPlacement]->(:IfcLocalPlacement)-[:RelativePlacement]->(axis:IfcAxis2Placement3D)-[:Location]->(o:IfcCartesianPoint)
            SET o.Coordinates = $newOrigin
            RETURN ve;
        """
        tx.run(query, newOrigin=[targetCoordinate.X(), targetCoordinate.Y(), targetCoordinate.Z()])
        tx.commit()

    def readComponents(self) -> None:
        self.startSession()
        tx = self._session.begin_transaction()
        
        query = """
        MATCH (c:IfcBuiltElement) WHERE NOT (c:IfcFabricationLayer)
        RETURN c as ifcData;
        """
        result = [rec['ifcData'] for rec in tx.run(query)]
        tx.commit()

        for c in result:
            self.fimData.appendComponent(self.unpackEntity(c))

    def readFirstLayer(self) -> 'PrintingLayer':
        assert self.activeComponent is not None, "No active component set."
        assert len(self.activeComponent._AggregatedNodes) > 0, "Active component has no aggregated nodes."
        return self.unpackEntity(self.activeComponent._AggregatedNodes[0])

    def readNextTask(self, task: Node) -> None:
        tx = self._session.begin_transaction()

        query = """
        MATCH (process:IfcProcess)--(schedulingTime:IfcSchedulingTime) WHERE elementId(process)=$rtID
        OPTIONAL MATCH (process)<-[:RelatingProcess ]-(:IfcRelSequence        )-[:RelatedProcess  ]->(nextProcess:IfcProcess              )
        OPTIONAL MATCH (process)<-[:RelatedProcess  ]-(:IfcRelSequence        )-[:RelatingProcess ]->(previousProcess:IfcProcess          )
        OPTIONAL MATCH (process)<-[:RelatingProcess ]-(:IfcRelAssignsToProcess)-[:RelatedObjects  ]->(operatesOn                          )
        OPTIONAL MATCH (process)<-[:RelatingProcess ]-(:IfcRelNests           )-[:RelatedProcesses]->(nestStart:IfcProcess {Name: "Start"})
        OPTIONAL MATCH (process)<-[:RelatedProcesses]-(:IfcRelNests           )-[:RelatingProcess ]->(parentProcess:IfcProcess            )
        RETURN labels(process) as labels, process as ifcEntity, collect(nextProcess) as isPredecessorTo, collect(previousProcess) as isSuccessorTo, collect(operatesOn) as operatesOn, nestStart, parentProcess, schedulingTime;
        """
        record = rec2dict(tx.run(query, rtID=task.element_id).single())
        record['parentProcess'] = self.fimData.taskCache.get(record.get('parentProcess', ProxyNode()).element_id, None) # parent should already be in cache!

        tx.commit()
        newTask = Process.byDict(record)
        self._fimData.taskCache[newTask.elementId] = newTask
        if record.get('nestStart', None) is not None:
            return record['nestStart']
        elif newTask.Name == 'End':
            newTask.addAction(EndProcess())
            return newTask.Nests.getNextProcess()
        elif len(record['isPredecessorTo']) > 0:
            return record['isPredecessorTo'][0]
        else:
            return None

    def readRobotWorkspaces(self) -> None:
        self.startSession()
        tx = self._session.begin_transaction()
        
        query = """
        MATCH (rs:IfcSpace)
        MATCH (rs)-[:ObjectPlacement]->(p:IfcLocalPlacement)
        RETURN rs AS ifcData,
               p AS ObjectPlacement;
        """
        result = tx.run(query)

        for rec in result:
            workspace = createGraphDict(Space, rec2dict(rec))
            self._fimData.addRobotWorkspace(workspace)
        
        tx.commit()

    def readRootProcess(self) -> Node:
        self.startSession()
        tx = self._session.begin_transaction()
        
        query = """
        MATCH (t:IfcSchedulingTime)<--(re:IfcTask) WHERE NOT (re)<-[:RelatedProcesses]-()
        OPTIONAL MATCH (re)<-[:RelatingProcess]-(:IfcRelNests)-[:RelatedProcesses]->(nt {Name: "Start"})
        OPTIONAL MATCH (re)<-[:RelatingProcess]-(rt:IfcRelAssignsToProcess)-[:RelatedObjects]->(be)
        RETURN re as ifcEntity, nt as nestStart, collect(DISTINCT be) as operatesOn, t as schedulingTime;
        """
        record = rec2dict(tx.run(query).single())
        if record is not None:
            task = Task(**record)
            self.fimData.taskCache[task.elementId] = task
        tx.commit()
        return record.get('nestStart', None)

    def readSiteDefinition(self) -> None:
        self.startSession()
        tx = self._session.begin_transaction()
        
        query = """
        MATCH (site:IfcSite)
        MATCH (site)-[:ObjectPlacement]->(p:IfcLocalPlacement)
        RETURN site AS ifcData,
               p AS ObjectPlacement;
        """
        result = tx.run(query).single(strict=True)
        site = createGraphDict(Site, result)
        self._fimData.Site = site
        
        tx.commit()

    def setGeometyPrecision(self, precision: float = 1E-5) -> None:
        Shape.setPrecision(precision)

    def skipToEND(self):
        self.startSession()
        tx = self._session.begin_transaction()
        
        query = """
        MATCH (parent)<-[:RelatingProcess]-(:IfcRelNests)-[:RelatedProcesses]->(endProcess:IfcProcess {Name: 'End'})--(t:IfcSchedulingTime)
        WHERE elementId(parent) = $rtID
        RETURN labels(endProcess) as labels, endProcess as ifcEntity, t as schedulingTime;
        """
        record = rec2dict(tx.run(query, rtID=self._fimData.taskCache.last.Nests.elementId).single())
        record['parentProcess'] = self._fimData.taskCache.last.Nests # parent should already be in cache!
        nextProcess = self._fimData.taskCache.last.Nests.getNextProcess()
        if record is not None:
            endTask = Process.byDict(record)
            self.currentProcess = endTask
        
        print("Skipped to END task.")
        tx.commit()
        return nextProcess

    def unpackAggregates(self, entity: 'Element') -> None:
        for agg in entity.AggregatedNodes:
            child = self.unpackEntity(agg)
            child.addDecomposes(entity)
            entity.addIsDecomposedBy(child)

    def unpackEntity(self, node: 'Node') -> 'Element':
        self.startSession()
        tx = self._session.begin_transaction()
        
        element = Element.byGraphType({'ifcData': node})
        query = """
        MATCH (element) WHERE elementId(element) = $componentId
        OPTIONAL MATCH (element)-[:ObjectPlacement]->(lp:IfcLocalPlacement)
        OPTIONAL MATCH (element)<-[:RelatingObject]-(:IfcRelAggregates)-[:RelatedObjects]->(aggregatedNodes)
        OPTIONAL MATCH (element)<-[:RelatedObjects]-(:IfcRelAggregates)-[:RelatingObject]->(decomposes)
        OPTIONAL MATCH (element)-[:Representation]->(:IfcProductDefinitionShape)-[:Representations]->(rep)
        RETURN lp as LocalPlacement,
               collect(DISTINCT rep) as Representations,
               collect(DISTINCT aggregatedNodes) as AggregatedNodes,
               decomposes as Decomposes;
        """
        result = rec2dict(tx.run(query, componentId=node.element_id).single(strict=True))
        tx.commit()

        if result.get('LocalPlacement', None) is not None:
            placement = getImport(result['LocalPlacement'])
            element.setObjectPlacement(placement)
        
        if result.get('Representations', []) != []:
            self._importRepresentations(result['Representations'], element)
        
        if result.get('AggregatedNodes', []) != []:
            element.addAggregatedNodes(result['AggregatedNodes'])
        
        if result.get('Decomposes', None) is not None:
            parent: Element = getImport(result['Decomposes'])
            if parent is None:
               parent = self.unpackEntity(result['Decomposes'])
            element.addDecomposes(parent)
            parent.addIsDecomposedBy(element)
        
        return element

    def _importAdvancedFace(self, tx: 'Transaction', face: Node) -> AdvancedFace:
        item = getImport(face)
        if item is not None:
            return item
        
        query = """
        MATCH (f:IfcAdvancedFace) WHERE elementId(f) = $fID
        MATCH (outerLoop:IfcEdgeLoop)<--(:IfcFaceOuterBound)<--(f)-[:FaceSurface]->(fs)
        OPTIONAL MATCH (innerLoop:IfcEdgeLoop)<--(:IfcFaceBound)<-[bounds:Bounds]-(f) WHERE bounds.ListIdx > 0
        RETURN f AS ifcData,
               fs AS faceSurface,
               elementId(outerLoop) AS OuterBound,
               collect(elementId(innerLoop)) AS InnerBounds;
        """

        result = tx.run(query, fID=face.element_id).single(strict=True)

        ifcData: dict = rec2dict(result)
        item: AdvancedFace = createGraphDict(AdvancedFace, ifcData)

        surf: Node = ifcData['faceSurface']
        fType = surf.labels
        loops = [ifcData['OuterBound']] + ifcData.get('InnerBounds', [])
        outerLoop: str = ifcData['OuterBound']

        for loop in loops:
            query = """
            MATCH (el:IfcEdgeLoop) WHERE elementId(el) = $elID
            MATCH (oe:IfcOrientedEdge)<--(el)
            MATCH (oe)-[:EdgeElement]->(e:IfcEdgeCurve)-[:EdgeGeometry]->(crv)
            MATCH (vstart)<-[:VertexGeometry]-(vs:IfcVertexPoint)<-[:EdgeStart]-(e)-[:EdgeEnd]->(ve:IfcVertexPoint)-[:VertexGeometry]->(vend)
            CALL  apoc.do.case([\"IfcCircle\" in labels(crv), 
                                \"MATCH (crv)-[:Position]->(pos) MATCH (ref)<-[:RefDirection]-(pos)-[:Axis]->(ax), (pos)-[:Location]->(loc) 
                                    RETURN {ifcData:crv, type:'Circle', Radius:crv.Radius, Position:{ifcData:pos, RefDirection:{ifcData:ref, DirectionRatios:ref.DirectionRatios}, Axis:{ifcData:ax, DirectionRatios:ax.DirectionRatios}, Location:{ifcData:loc, Coordinates:loc.Coordinates}}} as cPars\",
                                \"IfcLine\" in labels(crv), 
                                \"MATCH (pt)<-[:Pnt]-(crv)-[:Dir]->(v:IfcVector)-[:Orientation]->(dir)
                                    RETURN {ifcData:crv, type:'Line', Pnt:{ifcData:pt, Coordinates:pt.Coordinates}, Dir:{ifcData:v, Magnitude:v.Magnitude, Orientation:{ifcData:dir, DirectionRatios:dir.DirectionRatios}}} as cPars\", 
                                \"IfcBSplineCurveWithKnots\" in labels(crv), 
                                \"MATCH (crv)-[cpl:ControlPointList]->(pt) 
                                    WITH crv, pt Order BY cpl.ListIdx
                                    WITH crv, collect({ifcData:pt, Coordinates:pt.Coordinates}) as ctpnts
                                    RETURN {ifcData:crv, type:'NurbsCurve', Degree:crv.Degree, KnotMultiplicities:crv.KnotMultiplicities, Knots:crv.Knots, ControlPointList:ctpnts} as cPars\"],
                                \"RETURN {type:'None'} as cPars\",
                                {crv:crv}) YIELD value
            RETURN oe as ifcData,
                {ifcData:e, EdgeStart:{ifcData: vs, VertexGeometry:{ifcData: vstart, Coordinates:vstart.Coordinates}}, EdgeEnd:{ifcData: ve, VertexGeometry:{ifcData: vend, Coordinates:vend.Coordinates}}, EdgeGeometry:value.cPars, SameSense:e.SameSense} as EdgeElement,
                oe.Orientation as Orientation;
            """
            result = tx.run(query, elID=loop)

            outerBound = []
            for r in result:
                e = createGraphDict(OrientedEdge, r)
                outerBound.append(e)
            
            item.addBound(outerBound)

        #TODO: add inner bounds

        if "IfcPlane" in fType:
            surf = self._importPlane(tx, surf)
        elif "IfcSurfaceOfLinearExtrusion" in fType:
            surf = self._importSurfaceOfLinearExtrusion(tx, surf)
        else:
            raise Exception(f"Unsupported face type: {fType}")
        
        item.BasisSurface = surf
        item.make()
        return item

    def _importCompositeCurve(self, tx: 'Transaction', curve: Node) -> CompositeCurve:
        query = """
        MATCH (cc:IfcCompositeCurve) WHERE elementId(cc) = $crvID
        MATCH (cc)-[s:Segments]->(seg:IfcCompositeCurveSegment)-[:ParentCurve]->(crv)
        WITH cc, seg, crv ORDER BY s.ListIdx
        CALL apoc.do.case(["IfcTrimmedCurve" in labels(crv), 
                           "MATCH (crv)-[:BasisCurve]->(bc) 
                            MATCH (t1)<-[:Trim1]-(crv)-[:Trim2]->(t2)
                            CALL apoc.do.case(['IfcCircle' in labels(bc),
                                               'MATCH (bc)-[:Position]->(pos)-[:Axis]->(ax)
                                                MATCH (ref)<-[:RefDirection]-(pos)-[:Location]->(loc)
                                                RETURN {ifcData:bc, type:\\"Circle\\", Radius:bc.Radius, Position:{ifcData:pos, Axis:{ifcData:ax, DirectionRatios:ax.DirectionRatios}, RefDirection:{ifcData:ref, DirectionRatios:ref.DirectionRatios}, Location:{ifcData:loc, Coordinates:loc.Coordinates}}} as cPars',
                                               'IfcLine' in labels(bc),
                                               'MATCH (pt)<-[:Pnt]-(bc)-[:Dir]->(v:IfcVector)-[:Orientation]->(dir)
                                                RETURN {ifcData:bc, type:\\"Line\\", Pnt:{ifcData:pt, Coordinates:pt.Coordinates}, Dir:{ifcData:v, Magnitude:v.Magnitude, Orientation:{ifcData:dir, DirectionRatios:dir.DirectionRatios}}} as cPars'],
                                               'RETURN {type:\\"None\\"} as cPars', {bc:bc}) YIELD value
                            RETURN {ifcData:crv, type:'TrimmedCurve', BasisCurve:value.cPars, Trim1:{ifcData:t1, Coordinates:t1.Coordinates}, Trim2:{ifcData:t2, Coordinates:t2.Coordinates}, MasterRepresentation:crv.MasterRepresentation, SenseAgreement:crv.SenseAgreement} as cPars",
                           "IfcBSplineCurveWithKnots" in labels(crv), 
                           "MATCH (crv)-[cpl:ControlPointList]->(pt) 
                            WITH crv, pt Order BY cpl.ListIdx
                            WITH crv, collect({ifcData:pt, Coordinates:pt.Coordinates}) as ctpnts
                            RETURN {ifcData:crv, type:'NurbsCurve', Degree:crv.Degree, KnotMultiplicities:crv.KnotMultiplicities, Knots:crv.Knots, ControlPointList:ctpnts} as cPars"],
                           "RETURN {type:'None'} as cPars", {crv:crv}) YIELD value
        RETURN cc AS ifcData,
               collect(value.cPars) AS Segments,
               cc.SelfIntersect AS SelfIntersect;
        """
        result = tx.run(query, crvID=curve.element_id).single(strict=True)
        return createGraphDict(CompositeCurve, result)

    def _importNurbsCurve(self, tx: 'Transaction', curve: Node) -> NurbsCurve:
        query = """
        MATCH (crv:IfcBSplineCurveWithKnots) WHERE elementId(crv) = $crvID
        MATCH (crv)-[cptlst:ControlPointList]->(pt)
        WITH crv, pt Order BY cptlst.ListIdx
        WITH crv, collect({ifcData:pt, Coordinates:pt.Coordinates}) as ctpnts
        RETURN crv AS ifcData,
                'NurbsCurve' as type,
                crv.Degree AS Degree, 
                crv.KnotMultiplicities AS KnotMultiplicities, 
                crv.Knots AS Knots, 
                ctpnts AS ControlPointList;
        """
        result = tx.run(query, crvID=curve.element_id).single(strict=True)
        return createGraphDict(NurbsCurve, result)

    def _importPlane(self, tx: 'Transaction', surface: Node) -> Plane:
        query = """
        MATCH  (p:IfcPlane) WHERE elementId(p) = $surfID
        MATCH  (p)-->(pl:IfcAxis2Placement3D)
        MATCH  (zDir)<-[:Axis]-(pl)-[:RefDirection]->(refDir), 
                (pl)-[:Location]->(o)
        RETURN p AS ifcData, 
                {ifcData:pl, Axis:{ifcData:zDir, DirectionRatios:zDir.DirectionRatios}, RefDirection:{ifcData:refDir, DirectionRatios:refDir.DirectionRatios}, Location:{ifcData:o, Coordinates:o.Coordinates}} AS Position;
        """
        result = tx.run(query, surfID=surface.element_id).single(strict=True)
        return createGraphDict(Plane, result)

    def _importSurfaceOfLinearExtrusion(self, tx: 'Transaction', surface: Node) -> SurfaceOfLinearExtrusion:
        query = """
        MATCH  (sole:IfcSurfaceOfLinearExtrusion) WHERE elementId(sole) = $surfID
        MATCH  (sole)-[:SweptCurve]->(ap:IfcArbitraryOpenProfileDef)-[:Curve]->(crv) 
        MATCH  (dir:IfcDirection)<-[:ExtrudedDirection]-(sole)-[:Position]->(pos:IfcAxis2Placement3D)
        MATCH  (ax)<-[:Axis]-(pos)-[:RefDirection]->(ref), (pos)-[:Location]->(loc)
        RETURN  sole AS ifcData, 
                crv AS SweptCurve, 
                {ifcData:pos, RefDirection:{ifcData:ref, DirectionRatios:ref.DirectionRatios}, Axis:{ifcData:ax, DirectionRatios:ax.DirectionRatios}, Location:{ifcData:loc, Coordinates:loc.Coordinates}} AS Position, 
                {ifcData:dir, DirectionRatios:dir.DirectionRatios} AS ExtrudedDirection, 
                sole.Depth AS Depth;
        """
        result = tx.run(query, surfID=surface.element_id).single(strict=True)
        curve: Node = result['SweptCurve']

        result = {
            'ifcData': result['ifcData'],
            'Position': result['Position'],
            'ExtrudedDirection': result['ExtrudedDirection'],
            'Depth': result['Depth']
        }
        
        if 'IfcTrimmedCurve' in curve.labels:
            c = self._importTrimmedCurve(tx, curve)
            curveData = {'type': 'TrimmedCurve', 'ifcData': ProxyNode(c.element_id)}
        elif 'IfcBSplineCurveWithKnots' in curve.labels:
            c: Curve = self._importNurbsCurve(tx, curve)
            curveData = {'type': 'NurbsCurve', 'ifcData': ProxyNode(c.element_id)}
        else:
            raise Exception(f"Unsupported curve type: {curve.labels}")
        result['SweptCurve'] = curveData
        
        return createGraphDict(SurfaceOfLinearExtrusion, result)

    def _importTrimmedCurve(self, tx: 'Transaction', curve: Node) -> TrimmedCurve:
        query = """
        MATCH (crv:IfcTrimmedCurve) WHERE elementId(crv) = $crvID
        MATCH (crv)-[:BasisCurve]->(bc)
        WITH crv, bc
        CALL apoc.do.case([\"IfcCircle\" in labels(bc), 
                            \"MATCH (bc)-[:Position]->(pos) 
                            MATCH (ref)<-[:RefDirection]-(pos)-[:Location]->(loc) 
                            RETURN {ifcData:bc, type:'Circle', Radius:bc.Radius, Position:{ifcData:pos, RefDirection:{ifcData:ref, DirectionRatios:ref.DirectionRatios}, Location:{ifcData:loc, Coordinates:loc.Coordinates}}} as cPars\",
                            \"IfcLine\" in labels(bc), 
                            \"MATCH (pt)<-[:Pnt]-(bc)-[:Dir]->(v:IfcVector)-[:Orientation]->(dir)
                            RETURN {ifcData:bc, type:'Line', Pnt:{ifcData:pt, Coordinates:pt.Coordinates}, Dir:{ifcData:v, Magnitude:v.Magnitude, Orientation:{ifcData:dir, DirectionRatios:dir.DirectionRatios}}} as cPars\"], 
                            \"RETURN {type:'None'} as cPars\",
                            {bc:bc}) YIELD value
        MATCH (t1)<-[:Trim1]-(crv)-[:Trim2]->(t2)
        RETURN crv AS ifcData, 
                'TrimmedCurve' as type,
                {ifcData:t1, Coordinates:t1.Coordinates} AS Trim1,
                {ifcData:t2, Coordinates:t2.Coordinates} AS Trim2,
                value.cPars AS BasisCurve,
                crv.SenseAgreement AS SenseAgreement, 
                crv.MasterRepresentation AS MasterRepresentation;
        """
        result = tx.run(query, crvID=curve.element_id).single(strict=True)
        return createGraphDict(TrimmedCurve, result)

    def _importRepresentations(self, reps: List[Node], element: Element) -> None:
        self.startSession()

        for rep in reps:
            tx = self._session.begin_transaction()
        
            query = """
            MATCH (rep:IfcShapeRepresentation|IfcTopologyRepresentation) WHERE elementId(rep) = $repId
            MATCH (rep)-[:Items]->(item)
            RETURN item AS ifcData;
            """
            items = tx.run(query, repId=rep.element_id)

            rType = rep.get('RepresentationType', '')
            identifier = rep.get('RepresentationIdentifier', '')
            repItems = []
            if rType == 'AdvancedBrep': # other types are not supported for volume representations
                item = items.single(strict=True)  # ensure that there is only one item
                repItems = [self._readBRep(tx, item["ifcData"])]
            elif rType == 'Surface3D':
                for item in items:
                    g = self._readSurface(tx, item["ifcData"])
                    if g is not None:
                        repItems.append(g)
            elif rType == 'Curve3D':
                for item in items:
                    g = self._readCurve(tx, item["ifcData"])
                    if g is not None:
                        repItems.append(g)
            elif rType == 'Face':
                for item in items:
                    g = self._readFace(tx, item["ifcData"])
                    if g is not None:
                        repItems.append(g)
            else:
                logging.warning(f"Representation of type {rType} not supported for {element.element_id}")
            
            element.addRepresentation(identifier, repItems)

            tx.commit()
        
        if self.scaleFactor != 1.0:
            for rep in element._Representation.values():
                for geom in rep:
                    geom.scaleTo(self.scaleFactor)
        
        if not np.array_equal(self.fimData.offset, np.zeros(3, dtype=float)):
            for rep in element._Representation.values():
                for geom in rep:
                    geom.translateTo(self.fimData.offset)

    def _readBRep(self, tx: 'Transaction', repItem: Node) -> AdvancedBrep:
        query = """
        MATCH (brep:IfcAdvancedBrep) WHERE elementId(brep) = $itemId
        MATCH (brep)-->(cs:IfcClosedShell)-->(af:IfcAdvancedFace)-[:FaceSurface]->(fs)
        MATCH (af)<-[:Items]-(tr:IfcTopologyRepresentation)
        RETURN brep AS ifcData, {ifcData:cs} as Outer, collect(af) as CfsFaces
        """
        result = tx.run(query, itemId=repItem.element_id).single(strict=True)
        brep: AdvancedBrep = createGraphDict(AdvancedBrep, result)

        for fData in result['CfsFaces']:
            face = self._importAdvancedFace(tx, fData)
            brep.addFace(face)
        
        brep.sewShell()
        brep.make()

        return brep

    def _readFace(self, tx: 'Transaction', repItem: Node) -> AdvancedFace:
        labels = repItem.labels
        if 'IfcAdvancedFace' in labels:
            return self._importAdvancedFace(tx, repItem)
        return None

    def _readSurface(self, tx: 'Transaction', repItem: Node) -> None:
        labels = repItem.labels
        if 'IfcSurfaceOfLinearExtrusion' in labels:
            return self._importSurfaceOfLinearExtrusion(tx, repItem)
        elif 'IfcPlane' in labels:
            return self._importPlane(tx, repItem)
        elif 'IfcBSplineSurfaceWithKnots' in labels:
            pass
            #return self._importNurbsSurface(tx, repItem)
        elif 'IfcSurfaceOfRevolution' in labels:
            pass
            #return self._importSurfaceOfRevolution(tx, repItem)

    def _readCurve(self, tx: 'Transaction', repItem: Node):
        labels = repItem.labels
        if 'IfcCompositeCurve' in labels:
            return self._importCompositeCurve(tx, repItem)
    #endregion

    #region export methods
    def createPrintingSlice(self, level: float, layerNumber: int, sectionCount: int) -> None:
        """Create a printing slice."""
        layerInfo = {'GlobalId': newGUID(), 'OwnerHistory': '$', 'Name': f"Layer_{layerNumber:03n}", 'Description': f"Layer at height {level} m", 'ObjectType': '$', 'Tag': '$', 'PredefinedType': 'ELEMENT'}
        sections = []
        for i in range(sectionCount):
            sectionInfo = {'GlobalId': newGUID(), 'OwnerHistory': '$', 'Name': f"Section_{layerNumber:03n}_{i:03n}", 'Description': f"Section of Layer_{layerNumber:03n}", 'ObjectType': '$', 'Tag': '$', 'PredefinedType': 'ELEMENT'}
            sections.append(sectionInfo)

        query = """
        """

        pass

    def createSlicingPlane(self, data: dict) -> Node:
        """Create a slicing surface."""
        query = """
        MERGE (o:IfcGeometricRepresentationItem:IfcPoint:IfcCartesianPoint {Coordinates: $data.Location})
        MERGE (zDir:IfcGeometricRepresentationItem:IfcDirection {DirectionRatios: $data.Axis})
        MERGE (xDir:IfcGeometricRepresentationItem:IfcDirection {DirectionRatios: $data.RefDirection})
        WITH o, zDir, xDir
        OPTIONAL MATCH (zDir)<-[:Axis]-(pl:IfcAxis2Placement3D)-[:Location]->(o), (pl)-[:RefDirection]->(xDir)
        OPTIONAL MATCH (p:IfcPlane)-[:Position]->(pl)
        CALL apoc.do.when(pl is NULL, 
                          'CREATE (o)<-[:Location]-(n:IfcAxis2Placement3D)-[:Axis]->(zDir), (n)-[:RefDirection]->(xDir)
                           RETURN n', 
                          'RETURN $pl AS n', 
                          {pl:pl, o:o, xDir:xDir, zDir:zDir}) 
        YIELD value
        WITH value.n AS pl, o, zDir, xDir, p
        CALL apoc.do.when(p is NULL, 
                          'CREATE (n:IfcSurface:IfcPlane)-[:Position]->(pl)
                           RETURN n', 
                          'RETURN $p AS n', 
                          {p:p, pl:pl, o:o, xDir:xDir, zDir:zDir})
        YIELD value
        WITH value.n AS p, pl, o, zDir, xDir
        RETURN p AS ifcData, 
                {ifcData:pl, Axis:{ifcData:zDir, DirectionRatios:zDir.DirectionRatios}, RefDirection:{ifcData:xDir, DirectionRatios:xDir.DirectionRatios}, Location:{ifcData:o, Coordinates:o.Coordinates}} AS Position;
        """
        self.startSession()
        tx = self._session.begin_transaction()
        result = tx.run(query, data=data).single(strict=True)
        result = rec2dict(result)
        tx.commit()
        return createGraphDict(Plane, result)

    #endregion