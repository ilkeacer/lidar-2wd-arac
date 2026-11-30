"""Plastic thread and nut geometry."""

from dataclasses import dataclass

from manifold3d import Manifold

from cad_mesh import screw, turned


NUT_HEIGHT = 5.8


@dataclass(frozen=True)
class Thread:
    core: float
    crest: float
    pitch: float
    length: float
    head: float


PLEKSI = Thread(core=1.07, crest=1.50, pitch=1.30, length=9.4, head=3.8)


LIDAR = Thread(core=1.36, crest=1.96, pitch=1.68, length=13.8, head=4.7)


def profile(embedded, tip, flat):
    base = flat + 0.91 * (tip - embedded)
    return [(embedded, -base), (tip, -flat), (tip, flat), (embedded, base)]


def female_cut(spec, depth, through=False):
    bore = spec.core + 0.17
    mouth = spec.crest + 0.26
    female_root = bore - 0.04
    female_crest = spec.crest + 0.21
    profile_end = depth + (0.7 if through else 0)
    cutter_profile = [(0, -0.8), (mouth, -0.8), (mouth, 0.02),
                      (bore, 0.63), (bore, depth - 0.65)]
    if through:
        cutter_profile.extend([(mouth, depth - 0.05), (mouth, profile_end)])
    else:
        cutter_profile.append((bore, depth))
    cutter_profile.append((0, profile_end))
    bore_solid = turned(cutter_profile)
    helix = screw(profile(female_root, female_crest, 0.162),
                  0, spec.pitch, -1.0, profile_end / spec.pitch,
                  segments_per_turn=96)
    return bore_solid + helix


def nut(spec=LIDAR, height=NUT_HEIGHT):
    body = Manifold.cylinder(height - 1.1, 5.1, circular_segments=6).translate((0, 0, 1.1))
    flange = turned([(0, 0), (4.7, 0), (5.24, 0.40), (5.24, 1.1),
                     (5.1, 1.25), (0, 1.25)])
    return (body + flange) - female_cut(spec, height, through=True)
