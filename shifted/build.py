"""Flush vent V5. CadQuery 2.x, dimensions in mm.

Assembly coordinates have +Y up, +Z towards the room, Z=0 at the wall face.
The frame is centred on (0,0). The duct axis is (0,35) in the 70 mm version.
STLs are exported in print orientation. Run with Python to rebuild in this folder.
"""
from pathlib import Path
import math
import cadquery as cq

OUT = Path(__file__).resolve().parent
RIM_RADIUS = 105.0
TOP_TO_AXIS = 70.0           # Measure from the outer edge of the finished rim
DUCT_Y = RIM_RADIUS - TOP_TO_AXIS
PAN_OPENING = 98.6
TIP_HALF_WIDTH = 5.02        # 4.5 mm receiver throat half-width. Tune on coupon first.
PORTS = (85, 75, 65)
BODY_DEPTH = 40.0
PROJECTIONS = (10, 15, 20)
floor_z = 3.0 - BODY_DEPTH
seat_z = floor_z + 2.0
# (Radius, degrees CCW from +X) about the FRAME axis for sockets AND tongues.
SNAPS = ((72, 18), (72, 162), (61, 270))
# Fixings use the frame axis. Insert bosses and tabs use the raised duct axis.
ANGLES = (30, 150, 270)


def turned(points):
    return cq.Workplane("XZ").polyline(points).close().revolve(360, (0, 0), (0, 1))


def cyl(d, z0, z1, x=0, y=0):
    return cq.Workplane("XY", origin=(x, y, z0)).circle(d/2).extrude(z1-z0)


def box(x, y, z0, z1):
    return cq.Workplane("XY", origin=(0, 0, z0)).box(x, y, z1-z0, centered=(True, True, False))


def prism(points, halfdepth):
    return cq.Workplane("XZ").polyline(points).close().extrude(halfdepth, both=True)


def place(part, r, angle):
    return part.translate((r, 0, 0)).rotate((0, 0, 0), (0, 0, 1), angle)


def on_duct(part):
    return part.translate((0, DUCT_Y, 0))


# V5 supports. Each end grows into a 22 x 19 mm pad, with R4 corners.
FACE_THICKNESS = 3.2
FACE_PAD_HEIGHT = 4.0
PAN_PAD_HEIGHT = 6.0
SEAT = FACE_THICKNESS + FACE_PAD_HEIGHT  # Depth to plinth/socket contact
EXTRA_REACH = 0.4  # Compensate for the longer root taper
SHIFT = FACE_PAD_HEIGHT + EXTRA_REACH  # Offset of both tooth and matching throat


def rounded_wire(z, extra):
    """16 x 13 R1 seat expanded by 'extra' on each side."""
    w = cq.Workplane("XY", origin=(0, 0, z)).rect(16+2*extra, 13+2*extra).val()
    return w.fillet2D(1+extra, w.Vertices())


def support(z, direction, height, land):
    """Rounded, tapered solid foot. Start with a flat land next to the plate."""
    wires = [rounded_wire(z, 3), rounded_wire(z+direction*land, 3),
             rounded_wire(z+direction*height, 0)]
    return cq.Workplane("XY").newObject([cq.Solid.makeLoft(wires, ruled=True)])


def root_curve(path, points, mesh):
    """Use exact cubic curves in STEP. Sample uniformly for matching STL sections."""
    if not mesh:
        return path.bezier(points[1:], includeCurrent=True)
    # A consistent polyline avoids different triangulations of the same
    # curved root in different orientations or on the test piece.
    samples = []
    for i in range(1, 41):
        t = i / 40
        w = ((1-t)**3, 3*t*(1-t)**2, 3*t*t*(1-t), t**3)
        samples.append(tuple(sum(p[j]*a for p,a in zip(points,w)) for j in (0,1)))
    return path.polyline(samples, includeCurrent=True)


def tine(mesh=False):
    # The 5.2 mm root blends into the 2.30 mm beam over the first 4 mm.
    s = -SEAT
    outer = [(5.9,s), (5.10,s), (4.15,s-2.4), (4.15,s-4)]
    inner = [(1.85,s-4), (1.85,s-2.4), (1.35,s), (.7,s)]
    path = cq.Workplane("XZ").moveTo(*inner[-1]).lineTo(*outer[0])
    path = root_curve(path, outer, mesh)
    path = (path.lineTo(4.15, -16.64-SHIFT).lineTo(4.44, -17-SHIFT)
            .lineTo(TIP_HALF_WIDTH, -17.85-SHIFT)
            .lineTo(TIP_HALF_WIDTH, -18.45-SHIFT)
            .lineTo(3.55, -21.2-SHIFT).lineTo(1.85, -21.2-SHIFT)
            .lineTo(*inner[0]))
    return root_curve(path, inner, mesh).close().extrude(3.55, both=True)


def make_tongue(mesh=False):
    finger = tine(mesh)
    foot = support(-FACE_THICKNESS, -1, FACE_PAD_HEIGHT, 1)
    return foot.union(finger).union(finger.mirror("YZ"))


def make_socket():
    # Entrance follows the raised seat, tooth and throat move together.
    half = [(0,-SEAT+.4),(6.65,-SEAT+.4),(5.65,-SEAT-1.8),
            (5.65,-14.95-SHIFT),(4.5,-16.15-SHIFT),(4.5,-17-SHIFT),
            (5.65,-18.15-SHIFT),(5.65,-22.3-SHIFT),(0,-22.3-SHIFT)]
    cavity = prism(half + [(-x, z) for x, z in reversed(half[1:-1])], 4.1)
    base = support(floor_z, 1, PAN_PAD_HEIGHT, 2)
    post = box(16, 13, floor_z+PAN_PAD_HEIGHT, -SEAT).edges("|Z").fillet(1)
    socket = base.union(post).cut(cavity)
    return socket


def collar(projection):
    tip_z = -BODY_DEPTH - projection
    return turned([(47,tip_z),(48.4,tip_z),(49,tip_z+.6),(49,floor_z),
                   (55,floor_z),(55,seat_z),(47.6,seat_z),(47,seat_z-.6)])


def restrictor(d):
    plate = cyl(110, seat_z, seat_z+2)
    for a in ANGLES:
        arm = box(10,9,seat_z,seat_z+2).translate((57,0,0)).union(cyl(9,seat_z,seat_z+2,62,0))
        plate = plate.union(place(arm,0,a)).cut(place(cyl(3.4,seat_z-1,seat_z+3),62,a))
    return plate.cut(cyl(d,seat_z-1,seat_z+3))


tongue, socket = make_tongue(), make_socket()
# Revolve a continuous floor before cutting the off-centre hole.
pan = turned([(0,-BODY_DEPTH),(98.8,-BODY_DEPTH),(98.8,-7.2),(RIM_RADIUS,-1),
              (RIM_RADIUS,0),(96.4,0),(96,-.4),(96,floor_z+1.5),(94.5,floor_z),(0,floor_z)])
pan = pan.cut(on_duct(cyl(PAN_OPENING, -BODY_DEPTH-1, floor_z+1)))


def make_face(pair):
    disc = turned([(0,-FACE_THICKNESS),(85.4,-FACE_THICKNESS),(86,-2.6),
                   (86,-.4),(85.6,0),(0,0)])
    for radius, angle in SNAPS:
        disc = disc.union(place(pair, radius, angle))
    return disc


face = make_face(tongue)
for radius, angle in SNAPS:
    pan = pan.union(place(socket, radius, angle))

for angle in ANGLES:
    pan = pan.cut(place(cyl(4.5, -BODY_DEPTH-1, floor_z+1), 79, angle))
    pan = pan.union(on_duct(place(cyl(9, floor_z, seat_z), 62, angle)))
    pan = pan.cut(on_duct(place(cyl(2.5, seat_z-4.65, seat_z+1), 62, angle)))


def check_fit():
    # Clearance for the 110 mm flange and tabs travelling in from the room.
    assert pan.val().intersect(face.val()).Volume() < 1e-6
    assert socket.val().intersect(tongue.val()).Volume() < 1e-6
    assert abs(DUCT_Y) + 55 < 94.5
    for angle in ANGLES:
        t = math.radians(angle)
        assert math.hypot(62*math.cos(t), DUCT_Y + 62*math.sin(t)) + 4.5 < 94.5
    envelope = on_duct(cyl(110, floor_z, 1))
    plate = on_duct(restrictor(85))
    for radius, angle in SNAPS:
        post = place(socket, radius, angle).val()
        assert post.distance(envelope.val()) > 1
        assert post.distance(plate.val()) > 1
    assert pan.val().intersect(on_duct(collar(10)).val()).Volume() < 1e-6
    assert pan.val().intersect(plate.val()).Volume() < 1e-6


def write(name, obj, face_down=False, z_shift=0):
    if face_down:
        obj = obj.rotate((0,0,0), (1,0,0), 180)
    obj = obj.translate((0,0,z_shift))
    assert obj.val().isValid() and len(obj.solids().vals()) == 1
    path = str(OUT/(name+'.stl'))
    if name in ('01_pan', '02_face', 'test_socket', 'test_tongue'):
        # Match the samples and full joints with an absolute mesh tolerance.
        ok = obj.val().exportStl(path, tolerance=.009, angularTolerance=4*math.pi/359.5,
                                 relative=False)
        if not ok:
            raise RuntimeError(f"STL export failed for {name}")
    else:
        cq.exporters.export(obj, path, tolerance=.04, angularTolerance=.055)


if __name__ == '__main__':
    check_fit()
    write('01_pan', pan, z_shift=BODY_DEPTH)
    print_tongue = make_tongue(mesh=True)
    write('02_face', make_face(print_tongue), True)
    for p in PROJECTIONS:
        write(f'03_collar_{p}mm_projection', collar(p), True, seat_z)
    for d in PORTS:
        write(f'insert_{d}mm', restrictor(d), z_shift=-seat_z)
    write('test_socket', box(24,22,-BODY_DEPTH,floor_z).union(socket), z_shift=BODY_DEPTH)
    write('test_tongue', box(24,22,-FACE_THICKNESS,0).union(print_tongue), True)
    asm = cq.Assembly(name="Flush_vent_V5")
    asm.add(pan, name="pan", color=cq.Color(.46, .67, .61))
    asm.add(face, name="face", color=cq.Color(.91, .78, .54))
    asm.add(on_duct(collar(10)), name="collar_10mm_projection", color=cq.Color(.55, .74, .82))
    asm.export(str(OUT/'assembled_40plus10.step'))
