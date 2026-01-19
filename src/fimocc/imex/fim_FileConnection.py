# import ifcopenshell as ifc
import numpy as np
import logging

from ..imex import FIMconnection
from ..fimdata import PrintingLayer


class FileImporter(FIMconnection):
    def __init__(self, ifcData, fimData) -> None:
        super().__init__(fimData)
        self._ifcFilename = ifcData["uri"]
        # self._ifcFile = ifc.open(ifcData["uri"])
    
    def readIFC(self) -> None:
        # [DEPRECATED] FIM-Model contains only one component "aggregated" in IfcProject
        # TODO: not have Component in all examples an IfcWall but can be something different.
        project = self._ifcFile.by_type("IfcProject")[0] # There is only one IfcProject!
        
        if len(project.IsDecomposedBy) > 1:
            print("Warning: too many aggregations in IfcProject, defaulting to first Aggregation")

        component = [o for o in project.IsDecomposedBy[0].RelatedObjects if o.is_a("IfcBuildingElement")] # Carefull: IfcOpenShell issue -> should be IfcBuiltElement!
        if len(component) == 0:
            sites = [o for o in project.IsDecomposedBy[0].RelatedObjects if o.is_a("IfcSite")]
            if sites:
                if sites[0].ContainsElements:
                    self._ifcComponent = sites[0].ContainsElements[0].RelatedElements[0]
                else:
                    self._ifcComponent = sites[0].IsDecomposedBy[0].RelatedObjects[0].ContainsElements[0].RelatedElements[0]
        elif len(component) == 1:
            self._ifcComponent = self._ifcFile.by_type("IfcProject")[0].IsDecomposedBy[0].RelatedObjects[0]
        else:
            raise Exception("Data structure not supported")
    
    def readLayers(self, lim:int = np.iinfo(np.int32).max) -> None:
        # Component always aggregates layers
        PrintingLayer._registeredLayers = self._fimData._layers
        for n,l in enumerate(self._ifcComponent.IsDecomposedBy[0].RelatedObjects):
            layer = PrintingLayer(n, l)
            self._readSurface(layer)
            self._readPath(layer)
            if lim and n >= lim-1:
                break
        layer._topLayer = True
        logging.info(f"{n+1} layers read from ifc file {self._ifcFilename}:")

    def _readPath(self, layer: PrintingLayer) -> None:
        # get Axis Representation and respective ParentCurves
        axisRep = [r for r in layer._ifcData.Representation.Representations if r.RepresentationIdentifier == 'Axis'][0]
        pc = [seg.ParentCurve for seg in axisRep.Items[0].Segments]
        # TODO: data model needs to be updated to support IfcSurfaceCurve
        #curveList = [Curve.byFile(curve, layer) for curve in pc]
        #layer._path = curveList

    def _readSurface(self, layer: 'PrintingLayer') -> None:
        rep = [r for r in layer._ifcData.Representation.Representations if r.RepresentationIdentifier == 'Surface'][0]
        #surfList = [Surface.byFile(surf, layer) for surf in rep.Items]
        #layer._slice = surfList