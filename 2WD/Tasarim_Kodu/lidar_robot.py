from pathlib import Path

from manifold3d import CrossSection, Manifold, OpType
import trimesh

from cad_mesh import make_plate, mesh_for


PUBLISHED = Path(__file__).resolve().parent.parent
LIDAR_WORK = PUBLISHED / "Yeniden_uretilen"
LIDAR_OUT = LIDAR_WORK / "Modeller"
WIDTH, LENGTH, THICKNESS = 96, 122, 3.12
SPACER_HEIGHT = 24
ROW_PITCH = 79.53
FRONT_PITCH = 60.1
REAR_PITCH = 49.7
SENSOR_SLOTS = (
    (-FRONT_PITCH / 2, -ROW_PITCH / 2), (FRONT_PITCH / 2, -ROW_PITCH / 2),
    (-REAR_PITCH / 2, ROW_PITCH / 2), (REAR_PITCH / 2, ROW_PITCH / 2),
)


def rounded_rect(width, length, radius):
    core = CrossSection.square((width - 2 * radius, length - 2 * radius), center=True)
    return core.offset(radius, circular_segments=36)


def slot(length, width, axis, x, y):
    radius = width / 2
    offset = (length - width) / 2
    disk = CrossSection.circle(radius, 28)
    capsule = (disk.translate((-offset, 0)) + disk.translate((offset, 0))).hull()
    return capsule.rotate(90 if axis == "y" else 0).translate((x, y))


def sensor_openings():
    # The original motor and PCB extend below the fixed LiDAR base.
    pcb_opening = rounded_rect(57, 54, 3).translate((0, -2))
    motor_opening = CrossSection.circle(20.4, 120).translate((0, 36))
    holes = [pcb_opening + motor_opening]
    holes.extend(slot(15.6, 5.6, "y", x, y) for x, y in SENSOR_SLOTS)
    return holes


def deck():
    outline = rounded_rect(WIDTH, LENGTH, 7.5)
    holes = sensor_openings()
    for side in (-1, 1):
        for end in (-1, 1):
            holes.append(slot(36, 4.4, "y", side * 42, end * 21))
            holes.append(slot(22, 4.4, "x", side * 33, end * 53))
    holes.extend([slot(15, 3.5, "x", 0, y) for y in (-35.5, -49)])
    section = CrossSection.batch_boolean([outline, *holes], OpType.Subtract)
    return section.extrude(THICKNESS)


def spacer():
    outer = Manifold.cylinder(SPACER_HEIGHT, 5.4, circular_segments=60)
    bolt_hole = Manifold.cylinder(SPACER_HEIGHT + 2, 1.85, circular_segments=48)
    return outer - bolt_hole.translate((0, 0, -1))


def export():
    LIDAR_WORK.mkdir(exist_ok=True)
    LIDAR_OUT.mkdir(exist_ok=True)
    plate_solid = deck()
    # Verify unobstructed nominal hole positions and below-base envelopes with tolerance.
    for x, y in SENSOR_SLOTS:
        probe = Manifold.cylinder(THICKNESS, 1.5, circular_segments=48).translate((x, y, 0))
        assert (plate_solid ^ probe).volume() < 0.001
    for dx, dy in [(0, 0), (-3, -3), (3, 3), (-3, 3), (3, -3)]:
        motor = Manifold.cylinder(19.5, 16, circular_segments=100).translate((dx, 36 + dy, SPACER_HEIGHT + THICKNESS - 19.5))
        pcb = Manifold.cube((47, 44, 5.7)).translate((-23.5 + dx, -24 + dy, SPACER_HEIGHT + THICKNESS - 5.7))
        installed_plate = plate_solid.translate((0, 0, SPACER_HEIGHT))
        assert (installed_plate ^ (motor + pcb)).volume() < 0.001
    print("Min motor clearance to bare chassis:", SPACER_HEIGHT + THICKNESS - 19.5, "mm")
    deck_mesh = mesh_for(plate_solid)
    spacer_mesh = mesh_for(spacer())
    for name, mesh in [("Lidar_Montaj_Tablasi.stl", deck_mesh),
                       ("24mm_Ara_Parca_4_adet_bas.stl", spacer_mesh)]:
        path = LIDAR_OUT / name
        mesh.export(path)
        verify = trimesh.load_mesh(path)
        assert verify.is_watertight and verify.is_winding_consistent
        assert verify.body_count == 1 and verify.bounds[0][2] == 0
        print(name, verify.extents.round(2), "mm", round(verify.volume / 1000, 2), "cm3")

    plate = [("LiDAR montaj tablasi", deck_mesh, (111, 128))]
    for index, (x, y) in enumerate(((176, 111), (194, 111), (176, 130), (194, 130)), 1):
        plate.append((f"24mm ara parca {index}", spacer_mesh, (x, y)))
    make_plate(plate, LIDAR_WORK / "robot_model.3mf")


if __name__ == "__main__":
    export()
