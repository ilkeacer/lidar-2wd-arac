"""Create and validate the revised chassis inside Autodesk Fusion."""

import json
from itertools import combinations
from math import sqrt
from pathlib import Path
import traceback

import adsk.core as core
import adsk.fusion as fusion


WORK = Path(__file__).resolve().parents[2] / "Yeniden_uretilen"
OUT = WORK / "Fusion_Govde_V2"
LOG = WORK / "fusion_lidar_v2_result.json"

BASE = 5.6
AXLE_Y = -51
SCREW_Y = AXLE_Y + 22.55
MOTOR_TOP = -BASE - 4.2
AXLE_Z = MOTOR_TOP - 11.22
CASTER_Y = 91
DECK_Y = -30
POSTS = [(x, DECK_Y + dy) for x in (-39.5, 39.5) for dy in (-53, 53)]
OUTLINE = [
    (-44, -112), (44, -112), (53, -104), (53, -90), (47.5, -85),
    (47.5, -15), (57, -3), (57, 117), (52, 122), (-52, 122),
    (-57, 117), (-57, -3), (-47.5, -15), (-47.5, -85), (-53, -90), (-53, -104),
]
OP = fusion.FeatureOperations
DIM = fusion.DimensionOrientations


def mm(value):
    return core.ValueInput.createByString(value if isinstance(value, str) else f"{value} mm")


def point(x, y, z=0):
    return core.Point3D.create(x / 10, y / 10, z / 10)


def collection(items):
    result = core.ObjectCollection.create()
    for item in items:
        result.add(item)
    return result


def extrude(comp, sketch, name, distance, operation, direction=1):
    profiles = list(sketch.profiles)
    if not profiles:
        raise RuntimeError(f"No closed profile in {sketch.name}")
    tools = comp.features.extrudeFeatures
    request = tools.createInput(collection(profiles), operation)
    extent = fusion.DistanceExtentDefinition.create(mm(distance))
    request.setOneSideExtent(extent, fusion.ExtentDirections.PositiveExtentDirection if direction > 0
                             else fusion.ExtentDirections.NegativeExtentDirection)
    feature = tools.add(request)
    feature.name = name
    sketch.isVisible = False
    return feature


def sketch_at(comp, plane, name):
    sketch = comp.sketches.add(plane)
    sketch.name = name
    return sketch


def offset(comp, plane, name, distance):
    command = comp.constructionPlanes.createInput()
    command.setByOffset(plane, mm(distance))
    result = comp.constructionPlanes.add(command)
    result.name = name
    result.isLightBulbOn = False
    return result


def polygon(sketch, vertices):
    lines = sketch.sketchCurves.sketchLines
    edge = lines.addByTwoPoints(vertices[0], vertices[1])
    beginning = edge.startSketchPoint
    previous = edge.endSketchPoint
    for vertex in vertices[2:]:
        previous = lines.addByTwoPoints(previous, vertex).endSketchPoint
    lines.addByTwoPoints(previous, beginning)


def circle(sketch, x, y, radius):
    return sketch.sketchCurves.sketchCircles.addByCenterRadius(point(x, y), radius / 10)


def caster_pattern(sketch, radius, diameter_expr):
    x, y = -13, CASTER_Y - 16
    seed = circle(sketch, x, y, radius)
    dim = sketch.sketchDimensions
    dim.addDistanceDimension(sketch.originPoint, seed.centerSketchPoint,
                             DIM.HorizontalDimensionOrientation, point(-6.5, y - 7)
                             ).parameter.expression = "Sarhos_En / 2"
    dim.addDistanceDimension(sketch.originPoint, seed.centerSketchPoint,
                             DIM.VerticalDimensionOrientation, point(-20, y / 2)
                             ).parameter.expression = "Sarhos_Merkez - Sarhos_Boy / 2"
    dim.addDiameterDimension(seed, point(-20, y + 6)).parameter.expression = diameter_expr

    gc = sketch.geometricConstraints
    pattern = gc.createRectangularPatternInput([seed], fusion.PatternDistanceType.SpacingPatternDistanceType)
    two = core.ValueInput.createByReal(2)
    lines = sketch.sketchCurves.sketchLines
    x_axis = lines.addByTwoPoints(point(0, 0), point(8, 0))
    y_axis = lines.addByTwoPoints(x_axis.startSketchPoint, point(0, 8))
    x_axis.isConstruction = True
    y_axis.isConstruction = True
    pattern.setDirectionOne(x_axis, two, mm("Sarhos_En"))
    pattern.setDirectionTwo(y_axis, two, mm("Sarhos_Boy"))
    gc.addRectangularPattern(pattern)
    positions = sorted([round(c.centerSketchPoint.geometry.x * 10, 4),
                        round(c.centerSketchPoint.geometry.y * 10, 4)]
                       for c in sketch.sketchCurves.sketchCircles)
    expected = [[x, y] for x in (-13, 13) for y in (CASTER_Y - 16, CASTER_Y + 16)]
    if positions != expected:
        raise RuntimeError(f"Unexpected caster sketch coordinates {positions}")
    return positions


def fin_sketch(comp, plane):
    sketch = sketch_at(comp, plane, "TT kulak kesiti")
    x = plane.geometry.origin.x * 10
    section = [
        (SCREW_Y - 16, -BASE + 0.60), (SCREW_Y + 16, -BASE + 0.60),
        (SCREW_Y + 8.5, MOTOR_TOP - 12), (SCREW_Y + 8.5, MOTOR_TOP - 23),
        (SCREW_Y + 5, MOTOR_TOP - 25.5), (SCREW_Y - 5, MOTOR_TOP - 25.5),
        (SCREW_Y - 8.5, MOTOR_TOP - 23), (SCREW_Y - 8.5, MOTOR_TOP - 12),
    ]
    polygon(sketch, [sketch.modelToSketchSpace(point(x, y, z)) for y, z in section])
    return sketch


def teardrop(sketch, x, y, z, radius):
    arcs = sketch.sketchCurves.sketchArcs
    lines = sketch.sketchCurves.sketchLines
    shift = radius / sqrt(2)
    local = lambda dy, dz: sketch.modelToSketchSpace(point(x, y + dy, z + dz))
    arc = arcs.addByThreePoints(local(-shift, -shift), local(0, radius), local(shift, -shift))
    side = lines.addByTwoPoints(arc.endSketchPoint, local(0, -radius * sqrt(2)))
    lines.addByTwoPoints(side.endSketchPoint, arc.startSketchPoint)


def make_chassis(design, comp):
    up = comp.xYConstructionPlane
    side = comp.yZConstructionPlane
    for name, value, comment in (
        ("Govde_Kalinlik", BASE, "Solid PETG mounting deck"),
        ("Sarhos_En", 26, "Caster lateral hole pitch"),
        ("Sarhos_Boy", 32, "Caster longitudinal hole pitch"),
        ("Sarhos_Merkez", CASTER_Y, "Caster centre from origin"),
        ("Sarhos_Delik", 3.5, "M3 clearance"),
        ("Sarhos_Bas", 8.2, "Flush recess for the existing printed M3-style screw"),
        ("Sarhos_Bas_Derinlik", 3.1, "2.84 mm printed screw head plus clearance"),
    ):
        design.userParameters.add(name, mm(value), "mm", comment)

    sketch = sketch_at(comp, up, "Dis kontur")
    polygon(sketch, [point(x, y) for x, y in OUTLINE])
    extrude(comp, sketch, "Duz elektronik platformu", "Govde_Kalinlik", OP.NewBodyFeatureOperation, -1)

    axis_sign = 1 if side.geometry.normal.x > 0 else -1
    for sign, label in ((-1, "Sol"), (1, "Sag")):
        plane = offset(comp, side, f"TT {label} ic baglanti duzlemi", sign * 26.2 * axis_sign)
        fin = fin_sketch(comp, plane)
        orientation = 1 if fin.xDirection.crossProduct(fin.yDirection).x * sign > 0 else -1
        extrude(comp, fin, f"{label} TT kulagi 4,8 mm", 4.8, OP.JoinFeatureOperation, orientation)

    motor = sketch_at(comp, side, "TT yandan civata profilleri")
    for depth in (2.42, 20.02):
        teardrop(motor, 0, SCREW_Y, MOTOR_TOP - depth, 1.8)
    tools = comp.features.extrudeFeatures
    cut = tools.createInput(collection(list(motor.profiles)), OP.CutFeatureOperation)
    cut.setSymmetricExtent(mm(70), False)
    feature = tools.add(cut)
    feature.name = "Iki TT motor, 17,6 mm vida araligi"
    motor.isVisible = False

    caster = sketch_at(comp, up, "Sarhos teker M3, 26 x 32 mm")
    verified_positions = caster_pattern(caster, 1.75, "Sarhos_Delik")
    extrude(comp, caster, "Sarhos teker montaj delikleri", "Govde_Kalinlik", OP.CutFeatureOperation, -1)

    recesses = sketch_at(comp, up, "Sarhos teker gomulu vida baslari")
    caster_pattern(recesses, 4.1, "Sarhos_Bas")
    extrude(comp, recesses, "Ust yuzeye sifir vida yuvasi", "Sarhos_Bas_Derinlik", OP.CutFeatureOperation, -1)

    posts = sketch_at(comp, up, "Mevcut LiDAR tablasi ve dort yukselti")
    for x, y in POSTS:
        circle(posts, x, y, 1.75)
    extrude(comp, posts, "Dort adet LiDAR yukselti deligi", "Govde_Kalinlik", OP.CutFeatureOperation, -1)

    underneath = offset(comp, up, "LiDAR vida baslari icin alt duzlem", "-Govde_Kalinlik")
    post_recess = sketch_at(comp, underneath, "LiDAR kisa civata oturma yuzeyi")
    for x, y in POSTS:
        circle(post_recess, x, y, 4.1)
    extrude(comp, post_recess, "Mevcut kisa vidalar icin 1,6 mm yuva", 1.6, OP.CutFeatureOperation)

    front = sketch_at(comp, up, "On aksesuar izgarasi 10 mm")
    for x in (-20, -10, 0, 10, 20):
        for y in (-105, -95):
            circle(front, x, y, 1.65)
    extrude(comp, front, "Opsiyonel 5 x 2 aksesuar izgarasi", "Govde_Kalinlik", OP.CutFeatureOperation, -1)

    cable = sketch_at(comp, up, "Motor kablo gecisi")
    circle(cable, 0, -44, 4.5)
    extrude(comp, cable, "Tek motor kablo gecisi", "Govde_Kalinlik", OP.CutFeatureOperation, -1)
    if comp.bRepBodies.count != 1 or not comp.bRepBodies.item(0).isSolid:
        raise RuntimeError("The chassis is not a single solid")
    chassis = comp.bRepBodies.item(0)
    chassis.name = "2WD LiDAR Govde V2"
    return chassis, verified_positions


def box(lo, hi):
    center = point(*((a + b) / 2 for a, b in zip(lo, hi)))
    dx, dy, dz = ((b - a) / 10 for a, b in zip(lo, hi))
    oriented = core.OrientedBoundingBox3D.create(
        center, core.Vector3D.create(1, 0, 0), core.Vector3D.create(0, 1, 0), dx, dy, dz)
    return fusion.TemporaryBRepManager.get().createBox(oriented)


def cylinder(start, end, radius):
    return fusion.TemporaryBRepManager.get().createCylinderOrCone(point(*start), radius / 10,
                                                                 point(*end), radius / 10)


def mirrored_box(sign, x0, x1, y0, y1, z0, z1):
    left, right = sorted((sign * x0, sign * x1))
    return box((left, y0, z0), (right, y1, z1))


def place_refs(root, name, items):
    occurrence = root.occurrences.addNewComponent(core.Matrix3D.create())
    comp = occurrence.component
    comp.name = name
    feature = comp.features.baseFeatures.add()
    feature.name = name
    feature.startEdit()
    for label, shape in items:
        comp.bRepBodies.add(shape, feature).name = label
    feature.finishEdit()
    return occurrence


def make_context(root):
    shaped_motors = []
    wheels = []
    probes = []
    for sign, side in ((-1, "Sol"), (1, "Sag")):
        # Three stepped sections: the lower rear can, plastic transition, and mounting face.
        for label, x0, x1, y0, y1, top, depth in (
            ("Disli kutusu", 31.05, 49.65, -17.1, 25.2, 0, 22.44),
            ("Gecis", 31.8, 49.1, 25.2, 36.9, -0.8, 20.3),
            ("Metal motor", 32.4, 48.5, 36.9, 52.7, -1.7, 19.0),
        ):
            shaped_motors.append((f"{side} {label}", mirrored_box(
                sign, x0, x1, AXLE_Y + y0, AXLE_Y + y1, MOTOR_TOP + top - depth, MOTOR_TOP + top)))
        wheels.append((side, cylinder((sign * 53, AXLE_Y, AXLE_Z),
                                      (sign * 80, AXLE_Y, AXLE_Z), 35)))
        for index, depth in enumerate((2.42, 20.02), 1):
            z = MOTOR_TOP - depth
            probes.extend([
                (f"{side} TT vida {index}", cylinder((sign * 25, SCREW_Y, z), (sign * 31.05, SCREW_Y, z), 1.5)),
                (f"{side} TT vida basi {index}", cylinder((sign * 49.65, SCREW_Y, z), (sign * 52.5, SCREW_Y, z), 3.8)),
                (f"{side} TT somunu {index}", cylinder((sign * 21.06, SCREW_Y, z), (sign * 26.18, SCREW_Y, z), 5.24)),
            ])
    for x in (-13, 13):
        for y in (CASTER_Y - 16, CASTER_Y + 16):
            probes.extend([
                (f"Sarhos vida {x},{y}", cylinder((x, y, -BASE - 1), (x, y, 0.10), 1.5)),
                (f"Sarhos vida basi {x},{y}", cylinder((x, y, -3.06), (x, y, -0.22), 3.8)),
            ])
    for x, y in POSTS:
        probes.append((f"LiDAR vida {x},{y}", cylinder((x, y, -BASE - 1), (x, y, 0.10), 1.5)))

    electronics = [
        ("Breadboard alani 85 x 55", box((-54, 33, 0.15), (1, 118, 11))),
        ("18650 pil kutusu alani 84 x 46", box((6, 33, 0.15), (52, 117, 24))),
        ("MX1508 montaj alani 30 x 26", box((-15, -83, 0.15), (15, -57, 8.2))),
    ]
    lidar = [
        ("Mevcut LiDAR plakasi dis zarfi", box((-48, DECK_Y - 61, 24), (48, DECK_Y + 61, 27.12))),
        ("PCB alt zarfi", box((-23.5, DECK_Y - 24, 21.42), (23.5, DECK_Y + 20, 24))),
        ("LiDAR motor alt zarfi", cylinder((0, DECK_Y + 36, 7.62), (0, DECK_Y + 36, 21.38), 19.5)),
    ]
    spacers = [(f"24 mm yukselti {x},{y}", cylinder((x, y, 0.04), (x, y, 23.96), 5.8)) for x, y in POSTS]
    caster = [
        ("Sarhos teker montaj plakasi", box((-19, CASTER_Y - 22, -20.5), (19, CASTER_Y + 22, -18.5))),
        ("360 derece donus zarfi", cylinder((0, CASTER_Y, -20.55), (0, CASTER_Y, AXLE_Z - 35), 24)),
    ]
    groups = [
        place_refs(root, "TT motorlar • kademeli referans", shaped_motors),
        place_refs(root, "Ana tekerler • 70 mm kontrol zarfi", wheels),
        place_refs(root, "Sarhos teker • donus kontrol zarfi", caster),
        place_refs(root, "Elektronik yerlesimi • montaj alanlari", electronics),
        place_refs(root, "Mevcut LiDAR tabla ve alt zarflari", lidar),
        place_refs(root, "Mevcut dort yukselti", spacers),
        place_refs(root, "Vida ve somun kontrol mastarlari", probes),
    ]
    return groups


def validate(design, chassis, groups):
    bodies = [list(group.bRepBodies) for group in groups]
    pairs = [(chassis, body) for group in bodies for body in group]
    for a in bodies[3]:
        pairs.extend((a, b) for b in bodies[4] + bodies[5])
    pairs.extend(combinations(bodies[3], 2))
    for body_a, body_b in pairs:
        cfg = design.createInterferenceInput(collection([body_a, body_b]))
        cfg.areCoincidentFacesIncluded = False
        result = design.analyzeInterference(cfg)
        if result and result.count:
            raise RuntimeError(f"Fusion interference: {body_a.name} × {body_b.name}")
    return len(pairs), chassis.volume


def export_all(app, design, component, chassis, groups):
    exports = design.exportManager
    for group in groups:
        group.isLightBulbOn = False
    viewport = app.activeViewport
    viewport.fit()
    stl = exports.createSTLExportOptions(chassis, str(OUT / "2WD_LiDAR_Govde_V2.stl"))
    stl.meshRefinement = fusion.MeshRefinementSettings.MeshRefinementHigh
    stl.sendToPrintUtility = False
    if not exports.execute(stl):
        raise RuntimeError("Fusion STL export failed")
    step = exports.createSTEPExportOptions(str(OUT / "2WD_LiDAR_Govde_V2.step"), component)
    if not exports.execute(step):
        raise RuntimeError("Fusion STEP export failed")
    archive = exports.createFusionArchiveExportOptions(str(OUT / "2WD_LiDAR_Govde_V2.f3d"))
    if not exports.execute(archive):
        raise RuntimeError("Fusion F3D export failed")

    for suffix, eye in (("Ust", (85, 25, 365)), ("Alt", (180, -160, -230))):
        camera = viewport.camera
        camera.eye = point(*eye)
        camera.target = point(0, 4, 0)
        camera.upVector = core.Vector3D.create(0, -1, 0)
        camera.isSmoothTransition = False
        camera.isFitView = True
        viewport.camera = camera
        viewport.refresh()
        viewport.saveAsImageFile(str(WORK / f"Fusion_LiDAR_{suffix}.png"), 1120, 840)


def run(context):
    OUT.mkdir(parents=True, exist_ok=True)
    details = {"stage": "starting"}
    try:
        app = core.Application.get()
        app.documents.add(core.DocumentTypes.FusionDesignDocumentType)
        design = fusion.Design.cast(app.activeProduct)
        design.designType = fusion.DesignTypes.ParametricDesignType
        design.designIntent = fusion.DesignIntentTypes.HybridDesignIntentType
        root = design.rootComponent
        body_component = root.occurrences.addNewComponent(core.Matrix3D.create()).component
        body_component.name = "Basilacak govde"
        details["stage"] = "chassis"
        chassis, positions = make_chassis(design, body_component)
        details["stage"] = "references"
        groups = make_context(root)
        details["stage"] = "checks"
        chassis_copy = chassis.createForAssemblyContext(root.occurrences.item(0))
        count, volume = validate(design, chassis_copy, groups)
        details["stage"] = "export"
        export_all(app, design, body_component, chassis, groups)
        details.update(stage="complete", fusion_version=app.version, checks=count,
                       caster_xy_mm=positions, solid_volume_cm3=volume, timeline=design.timeline.count,
                       outline_mm=[114, 234], caster_pitch_mm=[26, 32])
    except Exception:
        details["error"] = traceback.format_exc()
    finally:
        LOG.write_text(json.dumps(details, ensure_ascii=False, indent=2), encoding="utf-8")
