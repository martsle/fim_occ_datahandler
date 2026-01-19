from OCC.Core.BRep import BRep_Builder
# from OCC.Core.TopoDS import TopoDS_Solid, TopoDS_Shell, TopoDS_Face, TopoDS_Shape, TopoDS_Iterator
from OCC.Core import BRepGProp, Geom, GeomAdaptor, GeomLProp, gp, TopoDS
from OCC.Core import GProp#, BRepLib, BRepPrimAPI, GeomLProp, BRepCheck, ShapeFix
# from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeShell, BRepBuilderAPI_Sewing, BRepBuilderAPI_MakeSolid
# from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Section
from OCC.Display.SimpleGui import init_display
# from OCC.Core.BRepCheck import BRepCheck_Analyzer
# from OCC.Core.BRepPrimAPI import BRepPrimAPI_MakeBox
# from OCC.Core.TopAbs import TopAbs_FACE, TopAbs_VERTEX, TopAbs_EDGE, TopAbs_SHAPE, TopAbs_WIRE, TopAbs_COMPOUND, TopAbs_SOLID, TopAbs_SHELL
# from OCC.Core.TopExp import TopExp_Explorer
# from OCC.Core.TopoDS import TopoDS_Iterator
# from OCC.Core.STEPControl import STEPControl_Writer, STEPControl_AsIs

from typing import TYPE_CHECKING, List
from dotenv import dotenv_values
import numpy as np
from queue import Queue

from src.fimocc.fimdata import FIMproject, PrintingLayer
from src.fimocc.imex import FIMgraphConnection
from src.fimocc.geometry import CompositeCurve, AdvancedFace, AdvancedBrep
from fimkin import Screwkincalc

if TYPE_CHECKING:
    from src.fimocc.fimdata import Process

if __name__ == "__main__":
    params = {
        'A_curvature'      : 3.0,    # [m/s^2] Enable acceleration limiting in curves
        'A_fab'            : 0.02,    # [m/s^2] regular robot acceleration
        'A_travel'         : 0.2,    # [m/s^2] faster acceleration for transitions
        'F_rtde'           : 50,     # [Hz] Frequency of RTDE communication
        'N_layers'         : 2,      # [-] amount of layers to print
        'T_layerMAX'       : 300.0,  # [s] maximum Layer time in seconds
        'T_layerMIN'       : 5.0,    # [s] minimum Layer time in seconds
        'V_angular'        : 0.2,    # [rad/s] angular velocity for orientation changes
        'V_fab'            : 0.05,   # [m/s] regular fabrication speed
        'V_travel'         : 0.15,    # [m/s] travel speed
        'W_filament'       : 0.008,  # [m] targed width of extruded filament in meters
        'scaleFactor'      : 0.2,    # [-] Scale factor for the entire model
        'calibrationFactor': 3.0,    # Calibration factor for extrusion
    }

    pnt1 = gp.gp_Pnt(0, 0, 0)
    # pnt2 = gp.gp_Pnt(1, 0, 0)
    # pnt3 = gp.gp_Pnt(1, 1, 0)
    # pnt4 = gp.gp_Pnt(0, 1, 0)

    # pnt5 = gp.gp_Pnt(0.75, 0, 0)
    # pnt6 = gp.gp_Pnt(0.25, 0, 0)
    # pnt7 = gp.gp_Pnt(0.25, 0.9, 0)
    # pnt8 = gp.gp_Pnt(0.75, 0.9, 0)

    # edge1 = BRepBuilderAPI_MakeEdge(pnt1, pnt2).Edge()
    # edge2 = BRepBuilderAPI_MakeEdge(pnt2, pnt3).Edge()
    # edge3 = BRepBuilderAPI_MakeEdge(pnt3, pnt4).Edge()
    # edge4 = BRepBuilderAPI_MakeEdge(pnt4, pnt1).Edge()

    # edge5 = BRepBuilderAPI_MakeEdge(pnt5, pnt6).Edge()
    # edge6 = BRepBuilderAPI_MakeEdge(pnt6, pnt7).Edge()
    # edge7 = BRepBuilderAPI_MakeEdge(pnt7, pnt8).Edge()
    # edge8 = BRepBuilderAPI_MakeEdge(pnt8, pnt5).Edge()

    # wire1 = BRepBuilderAPI_MakeWire(edge1, edge2, edge3, edge4).Wire()
    # wire2 = BRepBuilderAPI_MakeWire(edge5, edge6, edge7, edge8).Wire()

    # faceBuilder = BRepBuilderAPI_MakeFace(wire1)
    # faceBuilder.Add(wire2)

    # face = faceBuilder.Face()
    # faceFixer = ShapeFix.ShapeFix_Face(face)
    # faceFixer.Perform()
    # face = faceFixer.Face()
    
    config = dotenv_values(".env")
    ifcfile = {"uri": config.get('NEO4J_URI'), "auth": tuple(config.get('NEO4J_AUTH').split(' '))}
    
    #plattform
    platform =  0.46002
    table    =  0.35589
    pLevel   = -0.02350 + platform - table
    builtPlate = [np.array([0.90, 0.49, pLevel]), np.array([0.39, 0.25, pLevel])]

    importer = FIMgraphConnection(ifcfile, True)
    importer.setGeometyPrecision(1E-5)
    importer.kinematicSolver = Screwkincalc(2, 0.05)
    importer.setConditions(**params)
    importer.initiateImport()
    importer.fit2buildPlate(builtPlate)
    # slicer = PlanarSlicer(f._components[0], importer)
    # slices = slicer.sliceALL(0.15)

    joints0 = [-3.141592653, -1.570796327, 1.570796327, -1.570796327, -1.370796327, -1.570796327]
    importer.setInitialWaypointByJC(joints0)
    importer.selectLayerTransitionPosition()

    actions: Queue['Process'] = Queue()
    # if importer.currentProcess:
    #     tasks.put(importer.currentProcess)
    
    importer.extractTasks(actions)
    layers = PrintingLayer.Layers
    importer.closeSession()
    solid: AdvancedBrep = importer.fimData._components[0]._Representation['Body']

    # print("Shell closed? ", solid._Outer.Closed())

    # step_writer = STEPControl_Writer()
    # step_writer.Transfer(solid, STEPControl_AsIs)
    # step_writer.Write("test_solid.step")

    # is_solid = False
    # explorer = TopExp_Explorer(solid, TopAbs_SOLID)
    # while explorer.More():
    #     is_solid = True
    #     break
    # if not is_solid:
    #     print("⚠️ Not a valid solid.")

    # plane = gp.gp_Pln(gp.gp_Pnt(0,0,0.35), gp.gp_Dir(0,0,1))
    # face = BRepBuilderAPI_MakeFace(plane, -5.0, 5.0, -5.0, 5.0).Face()
    # brbcut = BRepAlgoAPI_Section(solid, face)
    # brbcut.ComputePCurveOn1(True)
    # brbcut.Approximation(True)
    # brbcut.Build()
    # sliceSrf = brbcut.Shape()

    # it = TopoDS_Iterator(sliceSrf)
    # while it.More():
    #     print("component type:", it.Value().ShapeType())
    #     it.Next()


    # checker = BRepCheck_Analyzer(solid)
    # test = checker.IsValid()

    # #box = BRepPrimAPI_MakeBox(10.0, 20.0, 30.0).Shape()

    prop = GProp.GProp_GProps()
    test = 0
    for shape in solid:
        BRepGProp.brepgprop.VolumeProperties(shape, prop, 0.001)
        test += prop.Mass()
    #test += BRepGProp.brepgprop.VolumeProperties(solid, prop, 0.001)
    print(f"Volume: {prop.Mass()}")
    #ti = TopoDS_Iterator(sliceSrf)
    #te2 = TopExp_Explorer(sliceSrf, TopAbs_VERTEX)
    # te2 = TopExp_Explorer(f._solid._geometry, TopAbs_VERTEX)
    # brepVtcs = []
    # brepCoords = []
    # while te2.More():
    #     brepVtcs.append(te2.Current())
    #     brepPnt = BRep_Tool.Pnt(te2.Current())
    #     brepCoords.append([brepPnt.X(), brepPnt.Y(), brepPnt.Z()])
    #     te2.Next()

    bb = importer.fimData.Components[0].getAABBcorners()

    display, start_display, add_menu, add_function_to_menu = init_display("pyqt6")
    #display.DisplayShape(bb, transparency=0.8, update=True)
    
    for shape in solid:
        display.DisplayShape(shape, transparency=0.5, update=True)
    
    #display.DisplayShape(sliceSrf, update=True)
    # for f in slicer._componentCircumference:
    #     display.DisplayShape(f, update=True)
    # for slice in slices:
    #     display.DisplayShape(slice, update=True)
    # iface: AdvancedFace = f.Components[0]._Representation['InsideSurfaces'][0]
    # oface: AdvancedFace = f.Components[0]._Representation['OutsideSurfaces'][0]
    # sface = f.Components[0]._Representation['SideSurfaces'][0]
    
    # inorm = iface._BasisSurface.getNormalAtUV(0,0)
    # iPnt = gp.gp_Pnt()
    # iVec = gp.gp_Vec()
    # iface._BasisSurface._Curve.D1(0,iPnt,iVec)

    # onorm = oface._BasisSurface.getNormalAtUV(0,0)
    # oPnt = gp.gp_Pnt()
    # oVec = gp.gp_Vec()
    # oface._BasisSurface._Curve.D1(0,oPnt,oVec)

    # for face in f._Components[0]._Representation.values():
    #     if face:
    #         display.DisplayShape(face, transparency=0.5, update=True)
    # while not tasks.empty():
    #     task = tasks.get()
    for task in importer.fimData._taskCache.values():
        if len(task._AssignedObjects) > 0 and len(task._AssignedObjects[0]._Representation) > 0:
            layerpath: CompositeCurve = task._AssignedObjects[0]._Representation['Toolpath'][0]
            # for seg in layerpath.edgeList:
            #     display.DisplayShape(seg, update=True)
            display.DisplayShape(layerpath._wire, update=True)
            


    # for face in solid._Outer._CfsFaces:
    #     # if isinstance(f, CurveBoundedPlane):
    #     #     for e in f._OuterBoundary:
    #     #         display.DisplayShape(e, update=True)
    #     display.DisplayShape(face, update=True)

    # for face in f._components[0]._Representation.values():
    #     for f in face:
    #         if f and isinstance(f, AdvancedFace):
    #             display.DisplayShape(f, transparency=0.7, update=True)

    # display.DisplayShape(sliceSrf, update=True)
    # display.DisplayShape(face, update=True)
    vtx = TopoDS.TopoDS_Vertex()
    builder = BRep_Builder()
    builder.MakeVertex(vtx, gp.gp_Pnt(0,0,0), 1E-5)
    display.DisplayShape(vtx, update=True)
    # importer.f.show()

    display.FitAll()
    start_display()
    print("finished")