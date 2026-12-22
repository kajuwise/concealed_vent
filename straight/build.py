"""CadQuery 2.x. Millimetres. Room is +Z, finished wall at Z=0."""
from pathlib import Path
import cadquery as cq
OUT = Path(__file__).parent
TIP_HALF_WIDTH = 5.02  # 4.5 mm receiver throat half-width. Tune on coupon first.
PORTS = (85,75,65)
BODY_DEPTH = 40.0             # Finished face to rear of pan
PROJECTIONS = (10,15,20)      # Rear of pan to tip
floor_z = 3.0 - BODY_DEPTH    # Room side of pan floor
seat_z = floor_z + 2.0        # Collar flange / restrictor seat
def turned(points):
    return cq.Workplane("XZ").polyline(points).close().revolve(360,(0,0),(0,1))
def cyl(d,z0,z1,x=0,y=0):
    return cq.Workplane("XY",origin=(x,y,z0)).circle(d/2).extrude(z1-z0)
def box(x,y,z0,z1):
    return cq.Workplane("XY",origin=(0,0,z0)).box(x,y,z1-z0,centered=(True,True,False))
def prism(points,halfdepth):
    return cq.Workplane("XZ").polyline(points).close().extrude(halfdepth,both=True)
def place(part,r,angle):
    return part.translate((r,0,0)).rotate((0,0,0),(0,0,1),angle)
def write(name,obj,face_down=False,z_shift=0):
    if face_down: obj=obj.rotate((0,0,0),(1,0,0),180)
    obj=obj.translate((0,0,z_shift))
    assert obj.val().isValid() and len(obj.solids().vals())==1
    cq.exporters.export(obj,str(OUT/(name+'.stl')),tolerance=.04,angularTolerance=.055)

def latch():
    # Two cantilevers, flared roots and sloping flanks for insertion and release.
    side=[(1.15,-3.15),(4.9,-3.15),(4.15,-6),(4.15,-16.64),(4.44,-17),
          (TIP_HALF_WIDTH,-17.85),(TIP_HALF_WIDTH,-18.45),(3.55,-21.2),
          (1.85,-21.2),(1.85,-5.7)]
    tongue=prism(side,3.55).union(prism([(-x,z) for x,z in side],3.55))
    # Wider entrance guides the tines. The narrow waist grips behind both teeth.
    half=[(0,-2.8),(6.65,-2.8),(5.65,-5),(5.65,-14.95),(4.5,-16.15),
          (4.5,-17),(5.65,-18.15),(5.65,-22.3),(0,-22.3)]
    cavity=prism(half+[(-x,z) for x,z in reversed(half[1:-1])],4.1)
    socket=box(16,13,floor_z,-3.2).cut(cavity)
    return tongue,socket

tongue,socket=latch()
pan=turned([(49.3,-BODY_DEPTH),(98.8,-BODY_DEPTH),(98.8,-7.2),(105,-1),(105,0),(96.4,0),
            (96,-.4),(96,floor_z+1.5),(94.5,floor_z),(49.3,floor_z)])
face=turned([(0,-3.2),(85.4,-3.2),(86,-2.6),(86,-.4),(85.6,0),(0,0)])
def collar(projection):
    tip_z = -BODY_DEPTH - projection
    return turned([(47,tip_z),(48.4,tip_z),(49,tip_z+.6),(49,floor_z),
                   (55,floor_z),(55,seat_z),(47.6,seat_z),(47,seat_z-.6)])

for a in (90,210,330):
    pan=pan.union(place(socket,70,a))
    face=face.union(place(tongue,70,a))
for a in (30,150,270):
    pan=pan.cut(place(cyl(4.5,-BODY_DEPTH-1,floor_z+1),79,a))
    pan=pan.union(place(cyl(9,floor_z,seat_z),62,a)).cut(place(cyl(2.5,seat_z-4.65,seat_z+1),62,a))
def restrictor(d):
    # Tabs leave room to reach the wall fasteners. All sizes share their bolt pattern.
    plate=cyl(110,seat_z,seat_z+2)
    for a in (30,150,270):
        arm=box(10,9,seat_z,seat_z+2).translate((57,0,0)).union(cyl(9,seat_z,seat_z+2,62,0))
        plate=plate.union(place(arm,0,a)).cut(place(cyl(3.4,seat_z-1,seat_z+3),62,a))
    return plate.cut(cyl(d,seat_z-1,seat_z+3))

if __name__=='__main__':
    write('01_pan',pan,z_shift=BODY_DEPTH)
    write('02_face',face,True)
    for p in PROJECTIONS: write(f'03_collar_{p}mm_projection',collar(p),True,seat_z)
    for d in PORTS: write('insert_'+str(d)+'mm',restrictor(d),z_shift=-seat_z)
    write('test_socket',box(24,22,-BODY_DEPTH,floor_z).union(socket),z_shift=BODY_DEPTH)
    write('test_tongue',box(24,22,-3.2,0).union(tongue),True)
    asm=cq.Assembly()
    for name,obj in [('pan',pan),('face',face),('collar_10mm_projection',collar(10))]:
        asm.add(obj,name=name)
    asm.save(str(OUT/'assembled_40plus10.step'))
