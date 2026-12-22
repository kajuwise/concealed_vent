"""Generate the V7 concealed vents and their supported depths in millimetres.

The finished wall is at Z=0, +Z points into the room and +Y is up. All CAD
parts use installation coordinates. The STL writer puts each part on the bed.
"""
import argparse
import math
from dataclasses import dataclass
from pathlib import Path

import cadquery as cq
import lib3mf
import trimesh


@dataclass(frozen=True)
class Variant:
    name: str
    top_to_axis: float
    # (radius, angle in degrees CCW from +X) about the frame centre
    snaps: tuple[tuple[float, float], ...]
    depth: int

    @property
    def folder(self):
        if self.name == "straight":
            return Path(self.name)
        return Path(self.name) / f"{self.depth}mm deep"

    @property
    def floor_z(self):
        return 3.0 - self.depth

    @property
    def flange_z(self):
        return self.floor_z + 2.0

    @property
    def duct_y(self):
        return RIM_RADIUS - self.top_to_axis

    def on_duct(self, part):
        return part.translate((0, self.duct_y, 0))

    def on_flange(self, part):
        return part.translate((0, self.duct_y, self.flange_z - PART_FLANGE_Z))


# Model the shared parts once in the original V7 coordinates so their print
# meshes stay identical at every depth. Translate them only for assembly.
PART_FLANGE_Z = -35.0
RIM_RADIUS = 105.0
SHIFTED_SNAPS = ((72, 18), (72, 162), (61, 270))
VARIANTS = (
    Variant("straight", 105, ((70, 90), (70, 210), (70, 330)), 40),
    Variant("shifted", 70, SHIFTED_SNAPS, 40),
    Variant("shifted", 70, SHIFTED_SNAPS, 50),
)
PAN_OPENING = 98.6
FACE_THICKNESS = 3.2
ANGLES = (30, 150, 270)
PORTS = (85, 75, 65)
PROJECTIONS = (10, 15, 20)

# Positive depths below the finished wall. The two teeth and the matching
# socket throat share a datum so the joint seats at the correct height.
FACE_PAD_HEIGHT = 7.2
PAN_PAD_HEIGHT = 6.0
SEAT = FACE_THICKNESS + FACE_PAD_HEIGHT
STEM_HEIGHT = 4.0
SPLIT = SEAT + STEM_HEIGHT
SLOT_RADIUS = 2.0
THROAT = 30.0
TIP_HALF_WIDTH = 4.85
CLIP_WIDTH = 7.2
FOOT = 5.6
WALL_RADIUS = 1.2


def turned(points):
    return cq.Workplane("XZ").polyline(points).close().revolve(360, (0, 0), (0, 1))


def cyl(d, z0, z1, x=0, y=0):
    return cq.Workplane("XY", origin=(x, y, z0)).circle(d/2).extrude(z1-z0)


def box(x, y, z0, z1):
    return cq.Workplane("XY", origin=(0, 0, z0)).box(
        x, y, z1-z0, centered=(True, True, False)
    )


def place(part, r, angle):
    return part.translate((r, 0, 0)).rotate((0, 0, 0), (0, 0, 1), angle)


def rounded_wire(z, extra):
    """16 x 13 R1 seat expanded by 'extra' on each side."""
    w = cq.Workplane("XY", origin=(0, 0, z)).rect(16+2*extra, 13+2*extra).val()
    return w.fillet2D(1+extra, w.Vertices())


def support(z, direction, height, land):
    """Flare from a 16 x 13 seat to a 22 x 19 footprint on the plate."""
    wires = [rounded_wire(z, 3), rounded_wire(z+direction*land, 3),
             rounded_wire(z+direction*height, 0)]
    return cq.Workplane("XY").newObject([cq.Solid.makeLoft(wires, ruled=True)])


def make_mount():
    """Side-entry dovetail with a solid stop at +Y and two 45 degree rails."""
    pad = box(22, 19, -SEAT, -FACE_THICKNESS).edges("|Z").fillet(4)
    profile = [(7.6, -FOOT), (7.6, -7.1), (4.9, -9.8), (4.9, -SEAT-1)]
    channel = cq.Workplane("XZ", origin=(0, CLIP_WIDTH/2, 0)).polyline(
        profile + [(-x, z) for x, z in reversed(profile)]
    ).close().extrude(15)
    return pad.cut(channel)


def mount_angle(angle):
    # With the frame upright, let gravity push each foot towards its stop.
    # The 12 and 6 o'clock mounts have horizontal channels.
    return 180 if math.cos(math.radians(angle)) > 1e-8 else 0


def make_clip():
    """Replacement clip. The complete outline lies in each print layer."""
    d = THROAT
    r = SLOT_RADIUS
    # The shoulder follows x + depth = 14.2 before blending into the neck.
    neck = 4.5
    R = WALL_RADIUS
    cx = neck + R
    depth = 14.2 - cx + R*math.sqrt(2)

    def blend(deg, sign=1):
        a = math.radians(deg)
        return (sign*(cx - R*math.cos(a)), -depth + R*math.sin(a))

    base = [(6.8, -FOOT), (7.2, -FOOT-.4), (7.2, -7), blend(45)]
    arm = [(neck, -SPLIT-r), (4, -d+.4), (4.3, -d),
           (TIP_HALF_WIDTH, -d-.8), (TIP_HALF_WIDTH, -d-1.4),
           (3.8, -d-4.2), (r, -d-4.2), (r, -SPLIT-r)]
    outline = cq.Workplane("XZ").polyline(base).threePointArc(blend(22.5), blend(0))
    outline = outline.polyline(arm, includeCurrent=True)
    outline = outline.threePointArc((0, -SPLIT), (-r, -SPLIT-r))
    outline = outline.polyline([(-x, z) for x, z in reversed(arm[:-1])]
                               + [blend(0, -1)], includeCurrent=True)
    outline = outline.threePointArc(blend(22.5, -1), blend(45, -1))
    outline = outline.polyline([(-x, z) for x, z in reversed(base[:-1])],
                               includeCurrent=True)
    return outline.close().extrude(CLIP_WIDTH/2, both=True)


def make_socket(variant):
    # The cavity stays at the same depth behind the face. Only the post
    # below the cavity grows when the rear floor moves further back.
    d = THROAT
    half = [(0, -SEAT+.4), (6.55, -SEAT+.4), (5.65, -SEAT-2),
            (5.65, -d+2.4), (4.5, -d+1), (4.5, -d),
            (5.65, -d-1.4), (5.65, -d-5.4), (0, -d-5.4)]
    outline = half + [(-x, z) for x, z in reversed(half[1:-1])]
    cavity = cq.Workplane("XZ").polyline(outline).close().extrude(4.2, both=True)
    base = support(variant.floor_z, 1, PAN_PAD_HEIGHT, 2)
    post = box(16, 13, variant.floor_z+PAN_PAD_HEIGHT, -SEAT).edges("|Z").fillet(1)
    return base.union(post).cut(cavity)


def collar(projection):
    floor_z = PART_FLANGE_Z - 2
    tip_z = floor_z - 3 - projection
    return turned([(47,tip_z),(48.4,tip_z),(49,tip_z+.6),(49,floor_z),
                   (55,floor_z),(55,PART_FLANGE_Z),(47.6,PART_FLANGE_Z),(47,PART_FLANGE_Z-.6)])


def restrictor(d):
    z = PART_FLANGE_Z
    plate = cyl(110, z, z+2)
    for a in ANGLES:
        arm = box(10,9,z,z+2).translate((57,0,0)).union(cyl(9,z,z+2,62,0))
        plate = plate.union(place(arm,0,a)).cut(place(cyl(3.4,z-1,z+3),62,a))
    return plate.cut(cyl(d,z-1,z+3))


def make_pan(variant, socket):
    pan = turned([(0,-variant.depth),(98.8,-variant.depth),(98.8,-7.2),(RIM_RADIUS,-1),
                  (RIM_RADIUS,0),(96.4,0),(96,-.4),(96,variant.floor_z+1.5),
                  (94.5,variant.floor_z),(0,variant.floor_z)])
    pan = pan.cut(variant.on_duct(cyl(PAN_OPENING, -variant.depth-1, variant.floor_z+1)))
    for radius, angle in variant.snaps:
        pan = pan.union(place(socket, radius, angle))
    # Wall fixings stay on the frame. Only insert bosses follow the duct.
    for a in ANGLES:
        pan = pan.cut(place(cyl(4.5, -variant.depth-1, variant.floor_z+1), 79, a))
        pan = pan.union(variant.on_duct(place(cyl(9, variant.floor_z, variant.flange_z), 62, a)))
        pilot = cyl(2.5, variant.flange_z-4.65, variant.flange_z+1)
        pan = pan.cut(variant.on_duct(place(pilot, 62, a)))
    return pan


def make_face(variant, mount):
    disc = turned([(0,-FACE_THICKNESS),(85.4,-FACE_THICKNESS),(86,-2.6),
                   (86,-.4),(85.6,0),(0,0)])
    for radius, angle in variant.snaps:
        oriented = mount.rotate((0,0,0), (0,0,1), mount_angle(angle))
        disc = disc.union(place(oriented, radius, angle))
    return disc


def check_fit(variant, pan, face, socket, clip):
    def separate(a, b):
        if a.val().intersect(b.val()).Volume() > 1e-6:
            raise ValueError(f"{variant.name} has an interference in the seated assembly")

    separate(pan, face)
    # Swept volumes of the spigot and flange during straight insertion.
    sweep = variant.on_duct(cyl(98, -variant.depth-max(PROJECTIONS), variant.floor_z)
                            .union(cyl(110, variant.floor_z, 1)))
    separate(pan, sweep)
    plate = variant.on_flange(restrictor(min(PORTS)))
    separate(pan, plate)
    separate(face, plate)
    separate(face, variant.on_flange(collar(10)))
    # Sweeping the clip through the dovetail extends its cross-section
    # along Y. 22 mm of travel clears the open end of the mount.
    full = clip.faces(">Y").val()
    swept = cq.Solid.extrudeLinear(full.outerWire(), full.innerWires(),
                                   (0, -CLIP_WIDTH-22, 0))
    travel = cq.Workplane("XY").newObject([swept])
    for radius, angle in variant.snaps:
        post = place(socket, radius, angle).val()
        motion = travel.rotate((0,0,0), (0,0,1), mount_angle(angle))
        separate(face, place(motion, radius, angle))
        spring = place(clip, radius, angle)
        for obj in (pan, plate, sweep):
            separate(obj, spring)
        if min(post.distance(sweep.val()), post.distance(plate.val())) <= 1:
            raise ValueError("Insufficient clearance around the socket")
    for a in ANGLES:
        driver = place(cyl(10, variant.floor_z+.01, 1), 79, a)
        for part in (pan, plate, sweep):
            separate(driver, part)


def write(out, name, obj, face_down=False, z_shift=0):
    if face_down:
        obj = obj.rotate((0,0,0), (1,0,0), 180)
    obj = obj.translate((0,0,z_shift))
    if not obj.val().isValid() or len(obj.solids().vals()) != 1:
        raise ValueError(f"Invalid solid for {name}")
    path = str(out/(name+'.stl'))
    if name in ('01_pan', '02_face', '04_clip', 'test_socket', 'test_mount'):
        ok = obj.val().exportStl(path, tolerance=.009, angularTolerance=4*math.pi/359.5,
                                 relative=False)
        if not ok:
            raise RuntimeError(f"STL export failed for {name}")
    else:
        cq.exporters.export(obj, path, tolerance=.04, angularTolerance=.055)


def write_test_plate(out):
    """Three separate, bed-aligned objects with at least 6 mm of space."""
    wrapper = lib3mf.get_wrapper()
    plate = wrapper.CreateModel()
    for name, x in (("test_mount", 17), ("04_clip", 43), ("test_socket", 69)):
        mesh = trimesh.load_mesh(out / f"{name}.stl")
        centre = mesh.bounds.mean(axis=0)
        mesh.apply_translation([x - centre[0], 20 - centre[1], 0])
        part = plate.AddMeshObject()
        part.SetName(name)
        part.SetGeometry(
            [lib3mf.Position(tuple(v)) for v in mesh.vertices.round(6)],
            [lib3mf.Triangle(tuple(f)) for f in mesh.faces],
        )
        if not part.IsValid():
            raise ValueError(f"Invalid test plate part {name}")
        plate.AddBuildItem(part, wrapper.GetIdentityTransform())
    plate.QueryWriter("3mf").WriteToFile(str(out / "test_joint.3mf"))


def build(variant, root):
    out = root / variant.folder
    out.mkdir(parents=True, exist_ok=True)
    socket = make_socket(variant)
    mount = make_mount()
    clip = make_clip()
    pan = make_pan(variant, socket)
    face = make_face(variant, mount)
    check_fit(variant, pan, face, socket, clip)
    write(out, '01_pan', pan, z_shift=variant.depth)
    write(out, '02_face', face, True)
    flat = clip.rotate((0,0,0), (1,0,0), 90)
    write(out, '04_clip', flat, z_shift=CLIP_WIDTH/2)
    for p in PROJECTIONS:
        write(out, f'03_collar_{p}mm_projection', collar(p), True, PART_FLANGE_Z)
    for diameter in PORTS:
        write(out, f'insert_{diameter}mm', restrictor(diameter), z_shift=-PART_FLANGE_Z)
    write(out, 'test_socket', box(24,22,-variant.depth,variant.floor_z).union(socket), z_shift=variant.depth)
    write(out, 'test_mount', box(24,22,-FACE_THICKNESS,0).union(mount), True)
    write_test_plate(out)
    asm = cq.Assembly(name=f"Flush_vent_V7_{variant.name}_{variant.depth}mm")
    asm.add(pan, name="pan", color=cq.Color(.46, .67, .61))
    asm.add(face, name="face", color=cq.Color(.91, .78, .54))
    asm.add(variant.on_flange(collar(10)), name="collar_10mm_projection", color=cq.Color(.55, .74, .82))
    for i, (radius, angle) in enumerate(variant.snaps, start=1):
        asm.add(place(clip, radius, angle), name=f"clip_{i}", color=cq.Color(.83, .46, .22))
    asm.export(str(out/f'assembled_{variant.depth}plus10.step'))
    print(f"Built {out} with duct centre {variant.top_to_axis} mm below the rim")


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--variant", choices=["straight", "shifted", "both"], default="both")
    parser.add_argument("--depth", type=int, choices=[40, 50],
                        help="Pan depth in mm, excluding the collar. Default is all available depths.")
    parser.add_argument("--output", type=Path, default=Path(__file__).resolve().parent)
    args = parser.parse_args()
    selected = [spec for spec in VARIANTS if args.variant in ("both", spec.name)
                and args.depth in (None, spec.depth)]
    if not selected:
        parser.error("The 50 mm pan is available only in the shifted layout.")
    for spec in selected:
        build(spec, args.output)
