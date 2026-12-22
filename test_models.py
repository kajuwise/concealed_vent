"""Check printed parts and assembled STEP geometry. Run with python test_models.py."""

import unittest
from itertools import combinations
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh
from numpy.testing import assert_allclose

ROOT = Path(__file__).resolve().parent
# Duct Y, followed by (radius, angle in degrees) for the three joints.
LAYOUTS = {
    "straight": (0, ((70, 90), (70, 210), (70, 330))),
    "shifted": (35, ((72, 18), (72, 162), (61, 270))),
}
SHARED_HEIGHTS = {
    "test_socket.stl": 32.8,
    "test_tongue.stl": 28.4,
    **{f"03_collar_{p}mm_projection.stl": p + 5 for p in (10, 15, 20)},
    **{f"insert_{d}mm.stl": 2 for d in (65, 75, 85)},
}
HEIGHTS = {"01_pan.stl": 40, "02_face.stl": 28.4, **SHARED_HEIGHTS}


def section(mesh, z):
    """Horizontal slice as line segments, without optional polygon libraries."""
    return trimesh.intersections.mesh_plane(mesh, (0, 0, 1), (0, 0, z))[:, :, :2]


def crossings(lines, offset=0):
    """Sorted X coordinates where the slice meets the line Y = offset."""
    a, b = lines.transpose(1, 0, 2)
    hit = (a[:, 1] > offset) != (b[:, 1] > offset)
    start, delta = a[hit], b[hit] - a[hit]
    return np.sort(start[:, 0] + (offset - start[:, 1]) * delta[:, 0] / delta[:, 1])


def joint_section(mesh, z, radius, angle):
    """Isolate one joint in local coordinates, with X pointing radially out."""
    theta = np.deg2rad(angle)
    c, s = np.cos(theta), np.sin(theta)
    lines = section(mesh, z) @ [[c, -s], [s, c]] - [radius, 0]
    return lines[np.all(abs(lines) < 10, axis=(1, 2))]


class VentModels(unittest.TestCase):
    def test_step_assemblies(self):
        for layout, (y, _) in LAYOUTS.items():
            with self.subTest(layout=layout):
                path = ROOT / layout / "assembled_40plus10.step"
                solids = cq.importers.importStep(str(path)).solids().vals()
                self.assertEqual(len(solids), 3)
                for solid in solids:
                    self.assertTrue(solid.isValid())
                for a, b in combinations(solids, 2):
                    self.assertLess(a.intersect(b).Volume(), 1e-6)

                # In each assembly the pan is largest and the collar smallest.
                pan, face, collar = sorted(solids, key=lambda solid: -solid.Volume())
                for part, radius, centre in (
                    (pan, 105, (0, 0, 0)),
                    (pan, 49.3, (0, y, -40)),
                    (face, 86, (0, 0, -0.4)),
                    (collar, 47, (0, y, -50)),
                ):
                    self.assertTrue(any(
                        edge.geomType() == "CIRCLE"
                        and abs(edge.radius() - radius) < 1e-5
                        and np.allclose(edge.arcCenter().toTuple(), centre, atol=1e-5, rtol=0)
                        for edge in part.Edges()
                    ), f"Missing circle of radius {radius} at {centre}")

    def test_solid_and_print_orientation(self):
        for layout in LAYOUTS:
            for name, height in HEIGHTS.items():
                with self.subTest(layout=layout, part=name):
                    mesh = trimesh.load_mesh(ROOT / layout / name)
                    self.assertEqual(mesh.body_count, 1)
                    self.assertTrue(mesh.is_watertight)
                    self.assertTrue(mesh.is_winding_consistent)
                    self.assertGreater(mesh.volume, 0)
                    assert_allclose(mesh.bounds[:, 2], [0, height], atol=0.01)
                    # The broad flat side should be on the print bed.
                    z = mesh.triangles[:, :, 2]
                    bottom = mesh.area_faces[z.max(axis=1) < 0.001].sum()
                    top = mesh.area_faces[z.min(axis=1) > height - 0.001].sum()
                    self.assertGreater(bottom, 0)
                    self.assertGreaterEqual(bottom + 0.01, top)

    def test_shared_parts(self):
        for name in SHARED_HEIGHTS:
            with self.subTest(part=name):
                straight = (ROOT / "straight" / name).read_bytes()
                shifted = (ROOT / "shifted" / name).read_bytes()
                self.assertTrue(straight == shifted, f"{name} differs between layouts")

    def test_rim_and_duct(self):
        for layout, (y, _) in LAYOUTS.items():
            with self.subTest(layout=layout):
                pan = trimesh.load_mesh(ROOT / layout / "01_pan.stl")
                assert_allclose(pan.bounds[:, :2], [[-105, -105], [105, 105]], atol=0.01)
                # Measure the opening across both axes halfway through the floor.
                floor = section(pan, 1.5) - [0, y]
                for lines in (floor, floor[:, :, ::-1]):
                    x = crossings(lines)
                    assert_allclose(x[abs(x) < 50], [-49.3, 49.3], atol=0.01)

    def test_snap_sections(self):
        for layout, (_, snaps) in LAYOUTS.items():
            for part, positions, check in (
                ("test_tongue", [(0, 0)], self.check_tongue),
                ("test_socket", [(0, 0)], self.check_socket),
                ("02_face", snaps, self.check_tongue),
                ("01_pan", snaps, self.check_socket),
            ):
                mesh = trimesh.load_mesh(ROOT / layout / f"{part}.stl")
                for radius, angle in positions:
                    with self.subTest(layout=layout, part=part, angle=angle):
                        check(mesh, radius, angle)

    def check_tongue(self, mesh, radius, angle):
        # The 4 mm web ends at 11.2. The R1.85 slot then opens into two arms.
        half_gap = np.sqrt(1.85**2 - (13.05 - 12.0)**2)
        profiles = {
            7.3: [-5.605, 5.605],  # flared root
            11.1: [-4.15, 4.15],
            12.0: [-4.15, -half_gap, half_gap, 4.15],
            15.0: [-4.15, -1.85, 1.85, 4.15],
            25.3: [-5.02, -1.85, 1.85, 5.02],  # teeth
        }
        for depth, expected in profiles.items():
            # The face prints upside down, reversing the angle and Z direction.
            lines = joint_section(mesh, depth, radius, -angle)
            assert_allclose(np.max(abs(lines[:, :, 1])), 3.55, atol=0.01)
            for offset in (-3.54, 0, 3.54):
                assert_allclose(crossings(lines, offset), expected, atol=0.01,
                                err_msg=f"tongue at depth {depth}, offset {offset}")

    def check_socket(self, mesh, radius, angle):
        # The throat retains the tooth. The pocket ends 1.1 mm beyond the tip.
        profiles = {
            23.7: [-8, -4.5, 4.5, 8],
            29.4: [-8, -5.65, 5.65, 8],
            29.6: [-8, 8],
        }
        for depth, expected in profiles.items():
            lines = joint_section(mesh, 40 - depth, radius, angle)
            assert_allclose(crossings(lines), expected, atol=0.01,
                            err_msg=f"socket at depth {depth}")
            if depth < 29.5:
                assert_allclose(crossings(lines[:, :, ::-1]), [-6.5, -4.1, 4.1, 6.5], atol=0.01)


if __name__ == "__main__":
    unittest.main()
