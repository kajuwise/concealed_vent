"""Generate both V6 concealed vent variants in millimetres.

The finished wall is at Z=0, +Z points into the room and +Y is up. All CAD
parts use installation coordinates. The STL writer puts each part on the bed.
"""
import argparse
import math
from dataclasses import dataclass
from pathlib import Path

import cadquery as cq


@dataclass(frozen=True)
class Variant:
    name: str
    top_to_axis: float
    # (radius, angle in degrees CCW from +X) about the frame centre
    snaps: tuple[tuple[float, float], ...]

    @property
    def duct_y(self):
        return RIM_RADIUS - self.top_to_axis

    def on_duct(self, part):
        return part.translate((0, self.duct_y, 0))


RIM_RADIUS = 105.0
VARIANTS = {
    "straight": Variant("straight", 105, ((70, 90), (70, 210), (70, 330))),
    "shifted": Variant("shifted", 70, ((72, 18), (72, 162), (61, 270))),
}
BODY_DEPTH = 40.0
PAN_OPENING = 98.6
FACE_THICKNESS = 3.2
FLOOR_Z = 3.0 - BODY_DEPTH
FLANGE_Z = FLOOR_Z + 2.0
ANGLES = (30, 150, 270)
PORTS = (85, 75, 65)
PROJECTIONS = (10, 15, 20)

# Positive depths below the finished wall. The two teeth and the matching
# socket throat share a datum so the joint seats at the correct height.
FACE_PAD_HEIGHT = 4.0
PAN_PAD_HEIGHT = 6.0
SEAT = FACE_THICKNESS + FACE_PAD_HEIGHT
STEM_HEIGHT = 4.0
SPLIT = SEAT + STEM_HEIGHT
SLOT_RADIUS = 1.85
THROAT = 24.2
TIP_HALF_WIDTH = 5.02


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


def root_curve(path, points, mesh):
    """Use exact cubic curves in STEP and a uniform sampling in both STLs."""
    if not mesh:
        return path.bezier(points[1:], includeCurrent=True)
    samples = []
    for i in range(1, 41):
        t = i / 40
        w = ((1-t)**3, 3*t*(1-t)**2, 3*t*t*(1-t), t**3)
        samples.append(tuple(sum(p[j]*a for p,a in zip(points,w)) for j in (0,1)))
    return path.polyline(samples, includeCurrent=True)


def make_tongue(mesh=False):
    """A continuous stem with a round-ended slot cut between the two arms."""
    d = THROAT
    r = SLOT_RADIUS
    flare = [(5.9, -SEAT), (5.1, -SEAT), (4.15, -SEAT-.6*STEM_HEIGHT), (4.15, -SPLIT)]
    right = [(4.15, -d+.36), (4.44, -d), (TIP_HALF_WIDTH, -d-.85),
             (TIP_HALF_WIDTH, -d-1.45), (3.55, -d-4.2), (r, -d-4.2), (r, -SPLIT-r)]
    section = cq.Workplane("XZ").moveTo(*flare[0])
    section = root_curve(section, flare, mesh).polyline(right, includeCurrent=True)
    # The U is tangent to the parallel edges of the slot. There is no seam
    # down the middle of the stem or sharp corner at the end of the split.
    section = section.threePointArc((0, -SPLIT), (-r, -SPLIT-r))
    section = section.polyline([(-x, z) for x, z in reversed(right[:-1])]
                               + [(-4.15, -SPLIT)], includeCurrent=True)
    section = root_curve(section, [(-x, z) for x, z in reversed(flare)], mesh)
    fork = section.close().extrude(3.55, both=True)
    return support(-FACE_THICKNESS, -1, FACE_PAD_HEIGHT, 1).union(fork)


def make_socket():
    d = THROAT
    half = [(0, -SEAT+.4), (6.65, -SEAT+.4), (5.65, -SEAT-1.8),
            (5.65, -d+2.05), (4.5, -d+.85), (4.5, -d),
            (5.65, -d-1.15), (5.65, -d-5.3), (0, -d-5.3)]
    outline = half + [(-x, z) for x, z in reversed(half[1:-1])]
    cavity = cq.Workplane("XZ").polyline(outline).close().extrude(4.1, both=True)
    base = support(FLOOR_Z, 1, PAN_PAD_HEIGHT, 2)
    post = box(16, 13, FLOOR_Z+PAN_PAD_HEIGHT, -SEAT).edges("|Z").fillet(1)
    return base.union(post).cut(cavity)


def collar(projection):
    tip_z = -BODY_DEPTH - projection
    return turned([(47,tip_z),(48.4,tip_z),(49,tip_z+.6),(49,FLOOR_Z),
                   (55,FLOOR_Z),(55,FLANGE_Z),(47.6,FLANGE_Z),(47,FLANGE_Z-.6)])


def restrictor(d):
    z = FLANGE_Z
    plate = cyl(110, z, z+2)
    for a in ANGLES:
        arm = box(10,9,z,z+2).translate((57,0,0)).union(cyl(9,z,z+2,62,0))
        plate = plate.union(place(arm,0,a)).cut(place(cyl(3.4,z-1,z+3),62,a))
    return plate.cut(cyl(d,z-1,z+3))


def make_pan(variant, socket):
    pan = turned([(0,-BODY_DEPTH),(98.8,-BODY_DEPTH),(98.8,-7.2),(RIM_RADIUS,-1),
                  (RIM_RADIUS,0),(96.4,0),(96,-.4),(96,FLOOR_Z+1.5),
                  (94.5,FLOOR_Z),(0,FLOOR_Z)])
    pan = pan.cut(variant.on_duct(cyl(PAN_OPENING, -BODY_DEPTH-1, FLOOR_Z+1)))
    for radius, angle in variant.snaps:
        pan = pan.union(place(socket, radius, angle))
    # Wall fixings stay on the frame. Only insert bosses follow the duct.
    for a in ANGLES:
        pan = pan.cut(place(cyl(4.5, -BODY_DEPTH-1, FLOOR_Z+1), 79, a))
        pan = pan.union(variant.on_duct(place(cyl(9, FLOOR_Z, FLANGE_Z), 62, a)))
        pilot = cyl(2.5, FLANGE_Z-4.65, FLANGE_Z+1)
        pan = pan.cut(variant.on_duct(place(pilot, 62, a)))
    return pan


def make_face(variant, tongue):
    disc = turned([(0,-FACE_THICKNESS),(85.4,-FACE_THICKNESS),(86,-2.6),
                   (86,-.4),(85.6,0),(0,0)])
    for radius, angle in variant.snaps:
        disc = disc.union(place(tongue, radius, angle))
    return disc


def check_fit(variant, pan, face, socket):
    def separate(a, b):
        if a.val().intersect(b.val()).Volume() > 1e-6:
            raise ValueError(f"{variant.name} has an interference in the seated assembly")

    separate(pan, face)
    # Swept volumes of the spigot and flange during straight insertion.
    sweep = variant.on_duct(cyl(98, -BODY_DEPTH-max(PROJECTIONS), FLOOR_Z)
                            .union(cyl(110, FLOOR_Z, 1)))
    separate(pan, sweep)
    plate = variant.on_duct(restrictor(min(PORTS)))
    separate(pan, plate)
    separate(face, plate)
    separate(face, variant.on_duct(collar(10)))
    for radius, angle in variant.snaps:
        post = place(socket, radius, angle).val()
        if min(post.distance(sweep.val()), post.distance(plate.val())) <= 1:
            raise ValueError("Insufficient clearance around the socket")
    for a in ANGLES:
        driver = place(cyl(10, FLOOR_Z+.01, 1), 79, a)
        for part in (pan, plate, sweep):
            separate(driver, part)


def write(out, name, obj, face_down=False, z_shift=0):
    if face_down:
        obj = obj.rotate((0,0,0), (1,0,0), 180)
    obj = obj.translate((0,0,z_shift))
    if not obj.val().isValid() or len(obj.solids().vals()) != 1:
        raise ValueError(f"Invalid solid for {name}")
    path = str(out/(name+'.stl'))
    if name in ('01_pan', '02_face', 'test_socket', 'test_tongue'):
        ok = obj.val().exportStl(path, tolerance=.009, angularTolerance=4*math.pi/359.5,
                                 relative=False)
        if not ok:
            raise RuntimeError(f"STL export failed for {name}")
    else:
        cq.exporters.export(obj, path, tolerance=.04, angularTolerance=.055)


def build(variant, root):
    out = root / variant.name
    out.mkdir(parents=True, exist_ok=True)
    socket = make_socket()
    pan = make_pan(variant, socket)
    face = make_face(variant, make_tongue())
    check_fit(variant, pan, face, socket)
    print_tongue = make_tongue(mesh=True)
    write(out, '01_pan', pan, z_shift=BODY_DEPTH)
    write(out, '02_face', make_face(variant, print_tongue), True)
    for p in PROJECTIONS:
        write(out, f'03_collar_{p}mm_projection', collar(p), True, FLANGE_Z)
    for diameter in PORTS:
        write(out, f'insert_{diameter}mm', restrictor(diameter), z_shift=-FLANGE_Z)
    write(out, 'test_socket', box(24,22,-BODY_DEPTH,FLOOR_Z).union(socket), z_shift=BODY_DEPTH)
    write(out, 'test_tongue', box(24,22,-FACE_THICKNESS,0).union(print_tongue), True)
    asm = cq.Assembly(name=f"Flush_vent_V6_{variant.name}")
    asm.add(pan, name="pan", color=cq.Color(.46, .67, .61))
    asm.add(face, name="face", color=cq.Color(.91, .78, .54))
    asm.add(variant.on_duct(collar(10)), name="collar_10mm_projection", color=cq.Color(.55, .74, .82))
    asm.export(str(out/'assembled_40plus10.step'))
    print(f"Built {out} with duct centre {variant.top_to_axis} mm below the rim")


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--variant", choices=[*VARIANTS, "both"], default="both")
    parser.add_argument("--output", type=Path, default=Path(__file__).resolve().parent)
    args = parser.parse_args()
    for name, spec in VARIANTS.items():
        if args.variant in ("both", name):
            build(spec, args.output)
