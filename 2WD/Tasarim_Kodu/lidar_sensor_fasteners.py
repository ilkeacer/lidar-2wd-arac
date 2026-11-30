"""Replacement screws and flanged nuts for the four LiDAR mounting ears."""

from dataclasses import replace
import json
from shutil import copy2
import sys

from manifold3d import Manifold

from cad_mesh import make_plate, screw, turned
from lidar_70mm import (
    BUILD, DECK_Y, HEAD_HEIGHT, HEIGHT, OUT, PROFILE_DIR, SENSOR, as_assembly, frame,
    publish, test_engagement, write_mesh,
)
from lidar_baglanti import female_cut, nut, profile
from lidar_robot import SENSOR_SLOTS, THICKNESS, deck, slot


STAGE = BUILD / "lidar_guclu_baglanti"
LABEL = "LiDAR_Guclendirilmis_8_Civata_4_Somun_P1S"
SPEC = replace(SENSOR, core=1.73, length=14.8)
NUT_HEIGHT = 6.0


def sensor_bolt():
    tip = HEAD_HEIGHT + SPEC.length
    head = turned([
        (0, 0), (SPEC.head - 0.48, 0), (SPEC.head, 0.46),
        (SPEC.head, HEAD_HEIGHT - 0.32), (SPEC.head - 0.28, HEAD_HEIGHT),
        (0, HEAD_HEIGHT),
    ]) ^ Manifold.cylinder(HEAD_HEIGHT, SPEC.head, circular_segments=6)
    stem = turned([
        (0, HEAD_HEIGHT - 0.2), (1.96, HEAD_HEIGHT - 0.2),
        (1.96, HEAD_HEIGHT), (1.91, HEAD_HEIGHT + 0.16),
        (1.89, HEAD_HEIGHT + 0.42), (1.89, HEAD_HEIGHT + 3.45),
        (1.77, HEAD_HEIGHT + 3.77), (SPEC.core, HEAD_HEIGHT + 4.05),
        (SPEC.core, tip - 0.65), (1.45, tip), (0, tip),
    ])
    origin = HEAD_HEIGHT + 4.22
    tooth = profile(SPEC.core - 0.12, SPEC.crest, 0.13)
    end = (tip - tooth[-1][1] - 0.08 - origin) / SPEC.pitch
    thread = screw(tooth, origin, SPEC.pitch, 0, end, lead=0.49, runout=0.58,
                   entry_radius=SPEC.core - 0.04, segments_per_turn=96)
    driver = slot(6.2, 1.45, "x", 0, 0).extrude(1.6).translate((0, 0, -0.4))
    return (head + stem + thread) - driver, origin


def verify_mount(front_nut, rear_nut):
    # The flat on each nut faces the nearest lift frame.
    rail = frame()
    rails = as_assembly(rail, -39.5) + as_assembly(rail, 39.5)
    upper = deck().translate((0, DECK_Y, HEIGHT))
    for x, y in SENSOR_SLOTS:
        female = front_nut if y < 0 else rear_nut
        rotation = 0 if x > 0 else 180
        for offset_y in (-2.0, 0.0, 2.0):
            location = (x, y + DECK_Y + offset_y, HEIGHT)
            fitted = female.rotate((180, 0, rotation)).translate(location)
            assert (fitted ^ rails).volume() < 0.005, location
            flange_contact = fitted.translate((0, 0, 0.10)) ^ upper
            assert flange_contact.volume() / 0.10 > 17.0, location
            pass_through = Manifold.cylinder(THICKNESS, SPEC.crest, circular_segments=96).translate(location)
            assert (pass_through ^ upper).volume() < 0.005, location


def build():
    STAGE.mkdir(parents=True, exist_ok=True)
    OUT.mkdir(parents=True, exist_ok=True)
    bolt, origin = sensor_bolt()
    frame_clearance = Manifold.cube((4, 15, 8)).translate((3.0, -7.5, -1))
    rear_nut = nut(SPEC, NUT_HEIGHT)
    flange_extension = turned([
        (0, 0), (2.65, 0), (2.90, 0.35), (2.90, 1.15), (2.60, 1.5), (0, 1.5),
    ]).translate((-3.6, 0, 0))
    front_nut = ((rear_nut + flange_extension) - frame_clearance) - female_cut(SPEC, NUT_HEIGHT, through=True)
    for ear in (2.5, 4.0, 5.5):
        test_engagement(front_nut, bolt, SPEC, origin, THICKNESS + ear)
    verify_mount(front_nut, rear_nut)

    male_mesh = write_mesh("LiDAR_Guclendirilmis_Civata_14_8mm", bolt)
    front_mesh = write_mesh("LiDAR_Guclendirilmis_On_Somun_2x", front_nut)
    rear_mesh = write_mesh("LiDAR_Guclendirilmis_Arka_Somun_2x", rear_nut)
    tray = [
        (f"LiDAR civatasi {row * 4 + column + 1}", male_mesh, (95 + 22 * column, 104 + 22 * row))
        for row in range(2) for column in range(4)
    ]
    for column, (position, mesh) in enumerate((("on", front_mesh), ("arka", rear_mesh))):
        tray.extend((f"LiDAR {position} somunu {i + 1}", mesh, (95 + 22 * (2 * column + i), 148))
                    for i in range(2))
    make_plate(tray, STAGE / "input.3mf")
    for name in ("machine.json", "filament.json"):
        copy2(PROFILE_DIR / name, STAGE / name)
    process = json.loads((PROFILE_DIR / "process.json").read_text(encoding="utf-8"))
    process.update(layer_height="0.12", sparse_infill_density="85%",
                   outer_wall_speed=["28", "28"], inner_wall_speed=["45", "45"], brim_width="5")
    (STAGE / "process.json").write_text(json.dumps(process), encoding="utf-8")
    print(f"{len(tray)} parts; screw/nut engagement and frame clearance passed.")


if __name__ == "__main__":
    if "--publish" in sys.argv:
        publish(STAGE / "sliced.3mf", LABEL, 12)
    else:
        build()
