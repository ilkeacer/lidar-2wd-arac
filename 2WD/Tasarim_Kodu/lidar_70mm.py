"""Printable braced lift for the existing Fusion V2 chassis and LiDAR deck."""

from dataclasses import replace
from math import sqrt
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile
import json
import xml.etree.ElementTree as ET

import numpy as np
from manifold3d import CrossSection, Manifold, OpType
import trimesh

from cad_mesh import make_plate, mesh_for, screw, turned
from lidar_baglanti import PLEKSI, LIDAR, female_cut, nut, profile
from lidar_robot import LIDAR_OUT, LIDAR_WORK, PUBLISHED, THICKNESS, deck, slot


OUT = LIDAR_OUT / "LiDAR_70mm"
BUILD = LIDAR_WORK / "lift70"
PROFILE_DIR = Path(__file__).resolve().parent / "Baski_Profilleri"
HEIGHT = 70.0
SHOE = 6.0
WIDTH = 12.4
DECK_Y = -30.0
CHASSIS_T = 5.6
COUNTERBORE = 1.6
FOOT_DEPTH = CHASSIS_T - COUNTERBORE
HEAD_HEIGHT = 3.8
DRIVE_DEPTH = 1.3
DRIVE_WIDTH = 1.45
THREAD_RAMP = 0.42
BOTTOM = replace(PLEKSI, core=1.27, crest=1.63, length=17.5, head=3.75)
TOP = replace(LIDAR, core=1.58, crest=1.96, length=16.6, head=4.4)
SENSOR = replace(TOP, length=13.8)
NUT_HEIGHT = 5.7

PLACEMENTS = [
    ("70 mm yan cerceve", "70mm_Capraz_Yan_Cerceve_2x", 2),
    ("Govde alt civatasi", "Altigen_Govde_Civatasi_17_5mm_4x", 4),
    ("Ust tabla civatasi", "Altigen_Ust_Tabla_Civatasi_16_6mm_4x", 4),
    ("LiDAR civatasi", "Altigen_LiDAR_Civatasi_13_8mm_4x", 4),
    ("Govde somunu", "Govde_Flansli_Somun_4x", 4),
    ("Ust tabla ve LiDAR somunu", "Ust_Tabla_ve_LiDAR_Flansli_Somun_8x", 8),
]

PROCESS_OVERRIDES = {
    "layer_height": "0.16", "initial_layer_print_height": "0.20",
    "wall_loops": "5", "top_shell_layers": "5", "bottom_shell_layers": "5",
    "sparse_infill_density": "26%", "sparse_infill_pattern": "gyroid",
    "outer_wall_speed": ["34", "34"], "inner_wall_speed": ["65", "65"],
    "initial_layer_speed": ["25", "25"], "initial_layer_infill_speed": ["40", "40"],
    "outer_wall_line_width": "0.40", "inner_wall_line_width": "0.42",
    "wall_generator": "arachne", "brim_type": "outer_only", "brim_width": "4",
    "brim_object_gap": "0.08", "enable_support": "0", "enable_prime_tower": "0",
}


def beam(a, b, radius):
    disk = CrossSection.circle(radius, 40)
    return (disk.translate(a) + disk.translate(b)).hull()


def teardrop(radius):
    # A tangent roof rises toward the nozzle when the frame prints on its side.
    peak = radius * sqrt(2)
    triangle = CrossSection([np.asarray([(-radius / sqrt(2), 0), (radius / sqrt(2), 0), (0, peak)])])
    return (CrossSection.circle(radius, 48) + triangle).hull()


def frame():
    low_flange = CrossSection.square((122, SHOE)).translate((-61, 0))
    high_flange = low_flange.translate((0, HEIGHT - SHOE))
    posts = [beam((end * 38, 4.5), (end * 38, HEIGHT - 4.5), 4.4) for end in (-1, 1)]
    braces = [beam((end * 38, 5), (0, HEIGHT - 5), 3.6) for end in (-1, 1)]
    solid = CrossSection.batch_boolean([low_flange, high_flange, *posts, *braces], OpType.Add).extrude(WIDTH)
    holes = [
        teardrop(radius).extrude(SHOE + 2).rotate((90, 0, 0)).translate((end * 53, y, WIDTH / 2))
        for radius, y in ((1.85, SHOE + 1), (2.16, HEIGHT + 1))
        for end in (-1, 1)
    ]
    return Manifold.batch_boolean([solid, *holes], OpType.Subtract)


def hex_bolt(spec, shoulder_radius, shoulder_length):
    """A slotted hex head and an unthreaded load-bearing shoulder for an FDM screw."""
    tip = HEAD_HEIGHT + spec.length
    perimeter = turned([
        (0, 0), (spec.head - 0.48, 0), (spec.head, 0.46),
        (spec.head, HEAD_HEIGHT - 0.32), (spec.head - 0.28, HEAD_HEIGHT), (0, HEAD_HEIGHT),
    ])
    hex_head = perimeter ^ Manifold.cylinder(HEAD_HEIGHT, spec.head, circular_segments=6)
    transition = min(spec.crest + 0.01, shoulder_radius + 0.13)
    stem = turned([
        (0, HEAD_HEIGHT - 0.18), (transition, HEAD_HEIGHT - 0.18), (transition, HEAD_HEIGHT),
        (shoulder_radius, HEAD_HEIGHT + 0.40),
        (shoulder_radius, HEAD_HEIGHT + shoulder_length),
        (spec.core, HEAD_HEIGHT + shoulder_length + THREAD_RAMP),
        (spec.core, tip - 0.55), (spec.core - 0.28, tip), (0, tip),
    ])
    origin = HEAD_HEIGHT + shoulder_length + THREAD_RAMP + 0.24
    tooth = profile(spec.core - 0.12, spec.crest, 0.105)
    end = (tip - tooth[-1][1] - 0.08 - origin) / spec.pitch
    thread = screw(tooth, origin, spec.pitch, 0, end, lead=0.49, runout=0.58,
                   entry_radius=spec.core - 0.04, segments_per_turn=96)
    drive_length = 5.45 if spec.head == BOTTOM.head else 6.20
    drive = slot(drive_length, DRIVE_WIDTH, "x", 0, 0).extrude(DRIVE_DEPTH + 0.4)
    drive = drive.translate((0, 0, -0.4))
    slotted = (hex_head + stem + thread) - drive
    blade_width = 4.5 if spec.head == BOTTOM.head else 5.2
    blade = Manifold.cube((blade_width, 1.1, 1.18)).translate((-blade_width / 2, -0.55, -0.05))
    assert (slotted ^ blade).volume() < 0.001
    assert HEAD_HEIGHT - DRIVE_DEPTH >= 2.5
    return slotted, origin


def test_engagement(female, male, spec, origin, stack):
    first = -HEAD_HEIGHT - spec.length + 0.04
    seated = -HEAD_HEIGHT - stack
    assert spec.length - stack > 2.8 * spec.pitch
    for travel in np.linspace(first, seated, 21):
        phase = 360 * (origin + travel) / spec.pitch
        assembly = male.rotate((0, 0, phase)).translate((0, 0, travel))
        assert (female ^ assembly).volume() < 0.018, (spec, stack, travel)


def load_checked(path):
    mesh = trimesh.load_mesh(path)
    assert isinstance(mesh, trimesh.Trimesh)
    assert mesh.is_watertight and mesh.is_winding_consistent and mesh.body_count == 1, path
    return mesh


def as_assembly(solid, x):
    # Print X follows the vehicle length; print Y becomes the vertical direction.
    return solid.transform(((0, 0, 1, x - WIDTH / 2), (1, 0, 0, DECK_Y), (0, 1, 0, 0)))


def body_from_mesh(mesh):
    from manifold3d import Mesh64
    return Manifold(Mesh64(mesh.vertices.astype(np.float64), mesh.faces.astype(np.uint64)))


def verify_assembly(side_frame):
    path = PUBLISHED / "Fusion_Govde_V2" / "2WD_LiDAR_Govde_V2.stl"
    chassis = load_checked(path)
    chassis.apply_transform(trimesh.transformations.rotation_matrix(np.pi, [0, 1, 0]))
    chassis.apply_translation([0, 0, -chassis.bounds[1, 2]])
    body = body_from_mesh(chassis)
    assert not body.is_empty(), body.status()
    upper = deck().translate((0, DECK_Y, HEIGHT))
    boxes = [
        Manifold.cube((55, 85, 11)).translate((-54, 33, 0)),
        Manifold.cube((46, 84, 24)).translate((6, 33, 0)),
        Manifold.cube((30, 26, 8.2)).translate((-15, -83, 0)),
        Manifold.cylinder(19.5, 19.5, circular_segments=96).translate((0, DECK_Y + 36, HEIGHT + THICKNESS - 19.5)),
    ]
    for x in (-39.5, 39.5):
        upright = as_assembly(side_frame, x)
        for obstacle in [body, upper, *boxes]:
            assert (upright ^ obstacle).volume() < 0.002
        for y in (DECK_Y - 53, DECK_Y + 53):
            for z, length, radius in (
                (-FOOT_DEPTH, FOOT_DEPTH + SHOE, BOTTOM.crest),
                (HEIGHT - SHOE, SHOE + THICKNESS, TOP.crest),
            ):
                pin = Manifold.cylinder(length, radius, circular_segments=64).translate((x, y, z))
                assert (pin ^ upright).volume() < 0.002
                assert (pin ^ body).volume() < 0.002
                assert (pin ^ upper).volume() < 0.002
            # The external nut and driver stay clear of the structural web.
            for z in (SHOE, HEIGHT - SHOE - NUT_HEIGHT):
                clearance = Manifold.cylinder(NUT_HEIGHT, 5.28, circular_segments=64).translate((x, y, z))
                assert (clearance ^ upright).volume() < 0.002
            head = Manifold.cylinder(COUNTERBORE, BOTTOM.head, circular_segments=64).translate((x, y, -CHASSIS_T))
            assert (head ^ body).volume() < 0.002


def write_mesh(name, solid):
    assert len(solid.decompose()) == 1 and not solid.is_empty(), name
    path = OUT / f"{name}.stl"
    mesh_for(solid).export(path)
    recovered = trimesh.load_mesh(path)
    recovered.update_faces(recovered.nondegenerate_faces() & recovered.unique_faces())
    recovered.remove_unreferenced_vertices()
    assert recovered.is_watertight and recovered.is_winding_consistent and recovered.body_count == 1, name
    recovered.export(path)
    return recovered


def build():
    OUT.mkdir(parents=True, exist_ok=True)
    BUILD.mkdir(exist_ok=True)
    side = frame()
    verify_assembly(side)
    small_nut = nut(BOTTOM, NUT_HEIGHT)
    large_nut = nut(TOP, NUT_HEIGHT)
    lower, lower_origin = hex_bolt(BOTTOM, 1.55, FOOT_DEPTH - 0.6)
    upper, upper_origin = hex_bolt(TOP, 1.85, THICKNESS - 0.55)
    sensor, sensor_origin = hex_bolt(SENSOR, 1.85, 2.05)
    test_engagement(small_nut, lower, BOTTOM, lower_origin, FOOT_DEPTH + SHOE)
    test_engagement(large_nut, upper, TOP, upper_origin, THICKNESS + SHOE)
    for ear in (2.5, 4.0, 5.5):
        test_engagement(large_nut, sensor, SENSOR, sensor_origin, THICKNESS + ear)

    tray = []
    fasteners = 0
    for (label, name, count), solid in zip(PLACEMENTS, (side, lower, upper, sensor, small_nut, large_nut)):
        mesh = write_mesh(name, solid)
        for i in range(count):
            if solid is side:
                xy = (76, 83 + 86 * i)
            else:
                row, column = divmod(fasteners, 4)
                xy = (154 + 23 * column, 68 + 23 * row)
                fasteners += 1
            tray.append((f"{label} {i + 1}", mesh, xy))
    make_plate(tray, BUILD / "lift70.3mf")
    cfg = json.loads((PROFILE_DIR / "process.json").read_text(encoding="utf-8"))
    cfg.update(PROCESS_OVERRIDES)
    (BUILD / "process.json").write_text(json.dumps(cfg), encoding="utf-8")
    print(f"{len(tray)} parts, 70 mm height, 79 x 106 mm hole positions; checks passed")


def create_separate_plates():
    for kind in ("cerceve", "baglanti"):
        (BUILD / kind).mkdir(exist_ok=True)
    frames = load_checked(OUT / f"{PLACEMENTS[0][1]}.stl")
    make_plate([("Sol cerceve", frames, (128, 85)), ("Sag cerceve", frames, (128, 171))],
               BUILD / "cerceve" / "input.3mf")
    tray = []
    for label, name, count in PLACEMENTS[1:]:
        mesh = load_checked(OUT / f"{name}.stl")
        for i in range(count):
            row, column = divmod(len(tray), 4)
            tray.append((f"{label} {i + 1}", mesh, (93 + 23 * column, 70 + 23 * row)))
    make_plate(tray, BUILD / "baglanti" / "input.3mf")
    filament_process = json.loads((BUILD / "process.json").read_text(encoding="utf-8"))
    (BUILD / "baglanti" / "process.json").write_text(json.dumps(filament_process), encoding="utf-8")
    frame_process = dict(filament_process, layer_height="0.24", initial_layer_print_height="0.24",
                         outer_wall_speed=["58", "58"], inner_wall_speed=["110", "110"],
                         top_shell_layers="4", bottom_shell_layers="4")
    (BUILD / "cerceve" / "process.json").write_text(json.dumps(frame_process), encoding="utf-8")


def publish(source_path, label, count):
    path = OUT / f"{label}.3mf"
    with ZipFile(source_path) as source, ZipFile(path, "w", ZIP_DEFLATED) as output:
        assert len(ET.fromstring(source.read("Metadata/model_settings.config")).findall("./object")) == count
        info = source.read("Metadata/slice_info.config").decode()
        assert 'key="outside" value="false"' in info and 'key="support_used" value="false"' in info
        for item in source.infolist():
            contents = source.read(item)
            if item.filename == "Metadata/project_settings.config":
                cfg = json.loads(contents)
                assert cfg["printer_model"] == "Bambu Lab P1S" and cfg["filament_type"] == ["PETG"]
                keys = [*PROCESS_OVERRIDES, "elefant_foot_compensation", "skirt_loops"]
                cfg["different_settings_to_system"] = [";".join(keys), "", ""]
                cfg["filament_colour"] = ["#898989"]
                contents = json.dumps(cfg).encode()
            output.writestr(item, contents)
    with ZipFile(path) as model:
        assert model.testzip() is None
    print(path)


if __name__ == "__main__":
    import sys
    if "--publish" in sys.argv:
        publish(BUILD / "sliced.3mf", "LiDAR_70mm_Cerceve_ve_Altigen_Baglanti_P1S", 26)
    elif "--split" in sys.argv:
        create_separate_plates()
    elif "--publish-split" in sys.argv:
        publish(BUILD / "cerceve" / "sliced.3mf", "LiDAR_70mm_Yan_Cerceveler_P1S", 2)
        publish(BUILD / "baglanti" / "sliced.3mf", "LiDAR_70mm_Altigen_Baglanti_P1S", 24)
    else:
        build()
