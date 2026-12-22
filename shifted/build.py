"""Flush vent V4. CadQuery 2.x, dimensions in mm.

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


def latch():
    # Original snap section and coupons. Only the mounting locations have changed.
    side = [(1.15,-3.15),(4.9,-3.15),(4.15,-6),(4.15,-16.64),(4.44,-17),
            (TIP_HALF_WIDTH,-17.85),(TIP_HALF_WIDTH,-18.45),(3.55,-21.2),
            (1.85,-21.2),(1.85,-5.7)]
    tongue = prism(side, 3.55).union(prism([(-x, z) for x, z in side], 3.55))
    half = [(0,-2.8),(6.65,-2.8),(5.65,-5),(5.65,-14.95),(4.5,-16.15),
            (4.5,-17),(5.65,-18.15),(5.65,-22.3),(0,-22.3)]
    cavity = prism(half + [(-x, z) for x, z in reversed(half[1:-1])], 4.1)
    socket = box(16, 13, floor_z, -3.2).cut(cavity)
    return tongue, socket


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


tongue, socket = latch()
# Revolve a continuous floor before cutting the off-centre hole.
pan = turned([(0,-BODY_DEPTH),(98.8,-BODY_DEPTH),(98.8,-7.2),(RIM_RADIUS,-1),
              (RIM_RADIUS,0),(96.4,0),(96,-.4),(96,floor_z+1.5),(94.5,floor_z),(0,floor_z)])
pan = pan.cut(on_duct(cyl(PAN_OPENING, -BODY_DEPTH-1, floor_z+1)))
face = turned([(0,-3.2),(85.4,-3.2),(86,-2.6),(86,-.4),(85.6,0),(0,0)])

for radius, angle in SNAPS:
    pan = pan.union(place(socket, radius, angle))
    face = face.union(place(tongue, radius, angle))

for angle in ANGLES:
    pan = pan.cut(place(cyl(4.5, -BODY_DEPTH-1, floor_z+1), 79, angle))
    pan = pan.union(on_duct(place(cyl(9, floor_z, seat_z), 62, angle)))
    pan = pan.cut(on_duct(place(cyl(2.5, seat_z-4.65, seat_z+1), 62, angle)))


def check_fit():
    # Clearance for the 110 mm flange and tabs travelling in from the room.
    assert abs(DUCT_Y) + 55 < 94.5
    for angle in ANGLES:
        t = math.radians(angle)
        assert math.hypot(62*math.cos(t), DUCT_Y + 62*math.sin(t)) + 4.5 < 94.5
    envelope = on_duct(cyl(110, floor_z, 1))
    plate = on_duct(restrictor(85))
    for radius, angle in SNAPS:
        post = place(socket, radius, angle).val()
        assert post.distance(envelope.val()) > 0
        assert post.distance(plate.val()) > 0
    assert pan.val().intersect(on_duct(collar(10)).val()).Volume() < 1e-6
    assert pan.val().intersect(plate.val()).Volume() < 1e-6


def write(name, obj, face_down=False, z_shift=0):
    if face_down:
        obj = obj.rotate((0,0,0), (1,0,0), 180)
    obj = obj.translate((0,0,z_shift))
    assert obj.val().isValid() and len(obj.solids().vals()) == 1
    # A full circle has 360 segments on the revised parts, including the extrema.
    angle = 4*math.pi/359.5 if name in ('01_pan', '02_face') else .055
    cq.exporters.export(obj, str(OUT/(name+'.stl')), tolerance=.04, angularTolerance=angle)


if __name__ == '__main__':
    check_fit()
    write('01_pan', pan, z_shift=BODY_DEPTH)
    write('02_face', face, True)
    for p in PROJECTIONS:
        write(f'03_collar_{p}mm_projection', collar(p), True, seat_z)
    for d in PORTS:
        write(f'insert_{d}mm', restrictor(d), z_shift=-seat_z)
    write('test_socket', box(24,22,-BODY_DEPTH,floor_z).union(socket), z_shift=BODY_DEPTH)
    write('test_tongue', box(24,22,-3.2,0).union(tongue), True)
    asm = cq.Assembly(name="Flush_vent_V4")
    asm.add(pan, name="pan", color=cq.Color(.46, .67, .61))
    asm.add(face, name="face", color=cq.Color(.91, .78, .54))
    asm.add(on_duct(collar(10)), name="collar_10mm_projection", color=cq.Color(.55, .74, .82))
    asm.save(str(OUT/'assembled_40plus10.step'))
