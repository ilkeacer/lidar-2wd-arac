"""Solid geometry and 3MF helpers for the LiDAR mount."""

from math import ceil, cos, pi, sin
from zipfile import ZIP_DEFLATED, ZipFile
import xml.etree.ElementTree as ET

from manifold3d import CrossSection, Manifold, Mesh64
import numpy as np
import trimesh


SEGMENTS = 432


def turned(profile):
    return CrossSection([np.asarray(profile)]).revolve(SEGMENTS)


def solid(vertices, triangles):
    mesh = Mesh64(np.asarray(vertices, dtype=np.float64),
                  np.asarray(triangles, dtype=np.uint64))
    result = Manifold(mesh)
    assert not result.is_empty(), result.status()
    return result


def screw(profile, z_origin, pitch, start, end, lead=0.0, runout=0.0,
          entry_radius=0.0, segments_per_turn=SEGMENTS):
    # Sweep a trapezoid in axial planes so both flanks print without supports.
    # Lead-in/out reduces the radial tooth height over the last fraction of a turn.
    turns = np.linspace(start, end, ceil((end - start) * segments_per_turn) + 1)
    vertices = []
    triangles = []
    count = len(profile)
    for j, turn in enumerate(turns):
        angle = 2 * pi * turn
        blend = min(1.0, (turn - start) / lead if lead else 1.0,
                    (end - turn) / runout if runout else 1.0)
        for radius, height in profile:
            radius -= max(0.0, radius - entry_radius) * (1.0 - blend)
            vertices.append((radius * cos(angle), radius * sin(angle),
                             z_origin + pitch * turn + height))
        if j:
            previous = (j - 1) * count
            current = j * count
            for k in range(count):
                next_k = (k + 1) % count
                triangles.extend([(previous + k, current + next_k, previous + next_k),
                                  (previous + k, current + k, current + next_k)])
    final_ring = (len(turns) - 1) * count
    for k in range(1, count - 1):
        triangles.extend([(0, k, k + 1),
                          (final_ring, final_ring + k + 1, final_ring + k)])
    return solid(vertices, triangles)


def mesh_for(part):
    raw = part.to_mesh64()
    assert str(part.status()) == "Error.NoError", part.status()
    mesh = trimesh.Trimesh(vertices=raw.vert_properties[:, :3],
                          faces=raw.tri_verts, process=False)
    assert mesh.is_watertight and mesh.is_winding_consistent and mesh.volume > 0
    return mesh


def make_plate(meshes, destination):
    core = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"
    ET.register_namespace("", core)
    model = ET.Element(f"{{{core}}}model", unit="millimeter")
    resources = ET.SubElement(model, "resources")
    build = ET.SubElement(model, "build")

    for oid, (name, mesh, (x, y)) in enumerate(meshes, 1):
        obj = ET.SubElement(resources, "object", id=str(oid), name=name, type="model")
        geometry = ET.SubElement(obj, "mesh")
        vertices = ET.SubElement(geometry, "vertices")
        for vx, vy, vz in mesh.vertices:
            ET.SubElement(vertices, "vertex", x=f"{vx:.7f}", y=f"{vy:.7f}", z=f"{vz:.7f}")
        tris = ET.SubElement(geometry, "triangles")
        for a, b, c in mesh.faces:
            ET.SubElement(tris, "triangle", v1=str(a), v2=str(b), v3=str(c))
        ET.SubElement(build, "item", objectid=str(oid),
                      transform=f"1 0 0 0 1 0 0 0 1 {x} {y} 0", printable="1")

    req_rels = """<?xml version="1.0" encoding="UTF-8"?>
    <Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
      <Relationship Target="/3D/3dmodel.model"
          Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel" Id="rel0"/>
    </Relationships>"""
    ct = """<?xml version="1.0" encoding="UTF-8"?>
    <Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">
      <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>
      <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>
    </Types>"""
    with ZipFile(destination, "w", compression=ZIP_DEFLATED) as zip_file:
        zip_file.writestr("[Content_Types].xml", ct)
        zip_file.writestr("_rels/.rels", req_rels)
        zip_file.writestr("3D/3dmodel.model", ET.tostring(model, encoding="utf-8",
                                                         xml_declaration=True))
