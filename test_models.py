"""Check printed parts and assembled STEP geometry. Run with python test_models.py."""

import unittest
from itertools import combinations
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh
from numpy.testing import assert_allclose

ROOT = Path(__file__).resolve().parent
# Pan depth, duct Y and (radius, angle in degrees) for the three joints.
SHIFTED_SNAPS = ((72, 18), (72, 162), (61, 270))
LAYOUTS = {
    "straight": (40, 0, ((70, 90), (70, 210), (70, 330))),
    "shifted/40mm deep": (40, 35, SHIFTED_SNAPS),
    "shifted/50mm deep": (50, 35, SHIFTED_SNAPS),
}
SHARED_HEIGHTS = {
    "test_mount.stl": 10.4,
    "04_clip.stl": 7.2,
    **{f"03_collar_{p}mm_projection.stl": p + 5 for p in (10, 15, 20)},
    **{f"insert_{d}mm.stl": 2 for d in (65, 75, 85)},
}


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
    return lines[np.all(abs(lines) < 12, axis=(1, 2))]


class VentModels(unittest.TestCase):
    def test_step_assemblies(self):
        for layout, (depth, y, snaps) in LAYOUTS.items():
            with self.subTest(layout=layout):
                path = ROOT / layout / f"assembled_{depth}plus10.step"
                solids = cq.importers.importStep(str(path)).solids().vals()
                self.assertEqual(len(solids), 6)
                for solid in solids:
                    self.assertTrue(solid.isValid())
                for a, b in combinations(solids, 2):
                    self.assertLess(a.intersect(b).Volume(), 1e-6)

                pan, face, collar, *clips = sorted(solids, key=lambda solid: -solid.Volume())
                self.assertAlmostEqual(face.distance(pan), 0, places=5)
                self.assertAlmostEqual(collar.distance(pan), 0, places=5)
                for part, radius, centre in (
                    (pan, 105, (0, 0, 0)),
                    (pan, 49.3, (0, y, -depth)),
                    (face, 86, (0, 0, -0.4)),
                    (collar, 47, (0, y, -depth-10)),
                ):
                    self.assertTrue(any(
                        edge.geomType() == "CIRCLE"
                        and abs(edge.radius() - radius) < 1e-5
                        and np.allclose(edge.arcCenter().toTuple(), centre, atol=1e-5, rtol=0)
                        for edge in part.Edges()
                    ), f"Missing circle of radius {radius} at {centre}")

                # Each clip must sit on its own mount, aligned with the radial socket.
                for radius, angle in snaps:
                    t = np.deg2rad(angle)
                    centre = radius * np.array([np.cos(t), np.sin(t)])
                    clip = min(clips, key=lambda c: np.linalg.norm(c.Center().toTuple()[:2] - centre))
                    clips.remove(clip)
                    self.assertAlmostEqual(clip.distance(face), 0, places=5)
                    local = clip.rotate((0, 0, 0), (0, 0, 1), -angle).translate((-radius, 0, 0))
                    box = local.BoundingBox()
                    assert_allclose([box.xmin, box.ymin, box.zmin], [-7.2, -3.6, -34.2], atol=1e-4)
                    assert_allclose([box.xmax, box.ymax, box.zmax], [7.2, 3.6, -5.6], atol=1e-4)

    def test_solid_and_print_orientation(self):
        for layout, (depth, _, _) in LAYOUTS.items():
            heights = {**SHARED_HEIGHTS, "01_pan.stl": depth, "02_face.stl": 10.4,
                       "test_socket.stl": depth - 10.4}
            self.assertEqual({p.name for p in (ROOT / layout).glob("*.stl")}, set(heights))
            for name, height in heights.items():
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
                    # Downward faces excluding the bed. The steepest designed
                    # overhang is 45 degrees from vertical, plus STL rounding.
                    nz = mesh.face_normals[z.max(axis=1) > 0.001, 2]
                    limit = 0.01 if name == "04_clip.stl" else 45.2
                    self.assertGreaterEqual(nz.min(), -np.sin(np.radians(limit)))
                    self.assertGreater(bottom, 0)
                    self.assertGreaterEqual(bottom + 0.01, top)

    def test_joint_plate(self):
        for layout in LAYOUTS:
            folder = ROOT / layout
            scene = trimesh.load_scene(folder / "test_joint.3mf")
            parts = sorted(scene.to_geometry().split(), key=lambda m: m.bounds[0, 0])
            self.assertEqual(len(parts), 3)
            for a, b in zip(parts, parts[1:]):
                self.assertGreaterEqual(b.bounds[0, 0] - a.bounds[1, 0], 6)
            for mesh, name in zip(parts, ("test_mount", "04_clip", "test_socket")):
                original = trimesh.load_mesh(folder / f"{name}.stl")
                self.assertTrue(mesh.is_volume)
                self.assertAlmostEqual(mesh.bounds[0, 2], 0)
                assert_allclose(mesh.extents, original.extents, atol=1e-4)
                assert_allclose(mesh.volume, original.volume, rtol=1e-5)

    def test_shared_parts(self):
        for name in SHARED_HEIGHTS:
            with self.subTest(part=name):
                self.assertEqual(len({(ROOT / layout / name).read_bytes() for layout in LAYOUTS}), 1)
        for name in ("02_face.stl", "test_socket.stl"):
            with self.subTest(part=name):
                reference = ROOT / "shifted/40mm deep" / name
                other = "shifted/50mm deep" if name == "02_face.stl" else "straight"
                self.assertTrue(reference.read_bytes() == (ROOT / other / name).read_bytes())

    def test_rim_and_duct(self):
        for layout, (_, y, _) in LAYOUTS.items():
            with self.subTest(layout=layout):
                pan = trimesh.load_mesh(ROOT / layout / "01_pan.stl")
                assert_allclose(pan.bounds[:, :2], [[-105, -105], [105, 105]], atol=0.01)
                # Measure the opening across both axes halfway through the floor.
                floor = section(pan, 1.5) - [0, y]
                for lines in (floor, floor[:, :, ::-1]):
                    x = crossings(lines)
                    assert_allclose(x[abs(x) < 50], [-49.3, 49.3], atol=0.01)

    def test_snap_sections(self):
        for layout, (pan_depth, _, snaps) in LAYOUTS.items():
            for part, positions, check in (
                ("test_mount", [(0, 0)], self.check_mount),
                ("test_socket", [(0, 0)], self.check_socket),
                ("02_face", snaps, self.check_mount),
                ("01_pan", snaps, self.check_socket),
            ):
                mesh = trimesh.load_mesh(ROOT / layout / f"{part}.stl")
                for radius, angle in positions:
                    with self.subTest(layout=layout, part=part, angle=angle):
                        check(mesh, radius, angle, pan_depth)

    def test_flat_clip(self):
        # The print bed spans the clip profile. Y measures depth from the face.
        half_gap = np.sqrt(2**2 - (16.4 - 15.4)**2)
        profiles = {
            6.0: [-7.2, 7.2],  # captive foot
            14.3: [-4.5, 4.5],  # end of solid stem
            15.4: [-4.5, -half_gap, half_gap, 4.5],  # R2 slot
            16.4: [-4.5, -2, 2, 4.5],
            23.0: [-4.25, -2, 2, 4.25],  # tapered arms
            29.6: [-4, -2, 2, 4],
            31.1: [-4.85, -2, 2, 4.85],  # teeth
        }
        for layout in LAYOUTS:
            clip = trimesh.load_mesh(ROOT / layout / "04_clip.stl")
            assert_allclose(clip.bounds[:, 1], [5.6, 34.2], atol=0.01)
            for z in (0.01, 3.6, 7.19):
                lines = section(clip, z)
                for depth, expected in profiles.items():
                    with self.subTest(layout=layout, depth=depth, z=z):
                        assert_allclose(crossings(lines, depth), expected, atol=0.01)

    def check_mount(self, mesh, radius, angle, _pan_depth):
        # The face prints upside down. Check the floor, dovetail, neck and end stop.
        for depth, width in ((5.5, None), (6.0, 7.6), (8.5, 6.2), (10.3, 4.9)):
            lines = joint_section(mesh, depth, radius, -angle)
            expected = [-11, -width, width, 11] if width else [-11, 11]
            assert_allclose(crossings(lines), expected, atol=0.01)
            if width:
                # The two right-hand mounts are rotated to put the stop downhill.
                stop = [3.6, 9.5] if angle in (18, 330) else [-9.5, -3.6]
                assert_allclose(crossings(lines[:, :, ::-1]), stop, atol=0.01)

    def check_socket(self, mesh, radius, angle, pan_depth):
        # Keep the catch and pocket at a fixed depth behind the face.
        # At 35.3 mm the shallow socket is in its flare, the deep one
        # is still in the straight post. Both have the same base at the floor.
        half = 11 if pan_depth == 40 else 8
        profiles = {
            10.41: [-8, -6.4, 6.4, 8],
            29.7: [-8, -4.5, 4.5, 8],
            35.3: [-half, -5.65, 5.65, half],
            35.5: [-half, half],
            pan_depth - 4.0: [-11, 11],
        }
        for depth, expected in profiles.items():
            lines = joint_section(mesh, pan_depth - depth, radius, angle)
            assert_allclose(crossings(lines), expected, atol=0.01,
                            err_msg=f"socket at depth {depth}")
            if depth < 35.4:
                edge = expected[-1] - 1.5
                assert_allclose(crossings(lines[:, :, ::-1]), [-edge, -4.2, 4.2, edge], atol=0.01)


if __name__ == "__main__":
    unittest.main()
