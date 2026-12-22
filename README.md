# Concealed vent for a 100 mm duct

V7 uses a flush Ø172 mm face, a Ø210 mm rim and three replaceable PLA clips. Measure **vertically from the top of the outer rim to the duct centre**. Both layouts use the same visible face diameter and 10 mm air gap.

| Straight · 105 mm from the top | Shifted · 70 mm from the top |
| :---: | :---: |
| [![Straight pan, opening in the centre](images/straight.png)](straight/) | [![Shifted pan, opening 35 mm above centre](images/shifted.png)](shifted/) |

### Choose a pan depth

Measure from the finished wall surface to the back of the pan. The collar projects another 10, 15 or 20 mm. The STEP assemblies show the 10 mm collar.

| Layout | Pan depth | Depth with collar | Print files | Drawings |
| --- | ---: | ---: | --- | --- |
| [Straight](straight/) | 40 mm | 50–60 mm | [ZIP](https://github.com/kajuwise/concealed_vent/releases/download/v7/concealed-vent-v7-straight.zip) | [Guide](straight/Vent-installation-and-parts.pdf) · [STEP](straight/assembled_40plus10.step) |
| [Shifted](shifted/40mm%20deep/) | 40 mm | 50–60 mm | [ZIP](https://github.com/kajuwise/concealed_vent/releases/download/v7.1.0/concealed-vent-shifted-40mm.zip) | [Guide](shifted/40mm%20deep/Vent-installation-and-parts.pdf) · [STEP](shifted/40mm%20deep/assembled_40plus10.step) |
| [Shifted](shifted/50mm%20deep/) | 50 mm | 60–70 mm | [ZIP](https://github.com/kajuwise/concealed_vent/releases/download/v7.1.0/concealed-vent-shifted-50mm.zip) | [Guide](shifted/50mm%20deep/Vent-installation-and-parts.pdf) · [STEP](shifted/50mm%20deep/assembled_50plus10.step) |

The two shifted pans share the **same face, clips, collars and inserts**. The 50 mm pan has taller socket posts to keep the face flush. If you already printed the V7 shifted vent, only the pan needs reprinting for the deeper version. Check the collar projection against your measured duct setback.

Match the face to the layout. With the cover removed, the straight pan has one socket at 12 o’clock. The shifted pan has one at 6 o’clock. Install the shifted pan with the opening uppermost.

## Print the joint first

Choose the test plate for your pan depth. The [40 mm plate](https://github.com/kajuwise/concealed_vent/releases/download/v7/test_joint.3mf) fits both 40 mm layouts. The [50 mm plate](https://github.com/kajuwise/concealed_vent/releases/download/v7.1.0/test-joint-50mm.3mf) includes the taller socket. Open the 3MF as geometry and select your printer and PLA profile. You can also load `test_mount.stl`, `04_clip.stl` and `test_socket.stl` separately. The guide covers the test on pages 5–6.

| Flat clip | Empty mount | Clip at the stop | Section through the socket |
| :---: | :---: | :---: | :---: |
| ![Print the clip on its broad side](images/clip.png) | ![Dovetail channel](images/mount.png) | ![Clip fitted to mount](images/tongue.png) | ![Engaged teeth in section](images/joint.png) |

1. Start with a **0.4 mm nozzle, 0.20 mm layers and at least four walls**. Print the clip solid, flat on its broad side and 7.2 mm tall. Use solid infill locally in the mounts and socket bases. Check the preview for gaps and keep supports out of all openings.
2. Slide the wide foot into the open end of the dovetail, all the way to the stop. Press the assembly straight into the test socket. Check that the faces seat, the catch holds and both arms return to position on release.
3. Repeat several times. Check for whitening, cracks, separation between layers or a loose fit. If the foot binds, stop and check for first-layer spreading on the clip or rough edges in the channel. Verify the grip on the complete face before installation.

### Why the clip is separate

Printing the fork flat puts the arm length in the plane of the layers. Each 22 × 19 mm mount rises 7.2 mm from the face. The clip has a 14.4 mm wide foot and a solid stem extending 4 mm beyond the mount. A rounded slot with a 2 mm end radius divides the stem into two arms that taper from 2.5 to 2.0 mm.

Each arm travels **0.35 mm** past the throat, down from 0.52 mm on V6. Less travel also changes the retaining force. The seated arms have clearance to relax. A damaged clip can be replaced individually. The approach follows [Protolabs’ snap-fit design guidance](https://www.hubs.com/knowledge-base/how-design-snap-fit-joints-3d-printing/).

**Validation so far** covers the CAD and print geometry. Grip, retention over repeated use and installed airflow still need physical testing. Use PLA in room-temperature conditions and keep it away from hot air and direct heat. See [Prusa’s PLA material guide](https://help.prusa3d.com/article/pla_2062).

## Parts for one vent

| File | Count | Notes |
| --- | ---: | --- |
| `01_pan.stl` | 1 | Allow a 210 mm circular bed area plus any brim or skirt. Print rear down. |
| `02_face.stl` | 1 | Print the smooth room side down. Match the pan layout. |
| `03_collar_…stl` | 1 | Choose 10, 15 or 20 mm projection using the duct setback on page 3. |
| `04_clip.stl` | 3 | All three are identical. A good test clip can be reused. |
| `insert_…stl` | 0 or 1 | Start fully open. Fit a restrictor only if measured flow is high. |

All STL files use millimetres and are oriented for the bed. Load the clips with the face lying flat. Hold each clip against its stop as you turn the face upright, especially the horizontal clip. Align all three sockets before pressing evenly. Each STEP file shows the seated assembly with the 10 mm collar and no restrictor.

## Airflow at 17 L/s

The target is **61.2 m³/h**. For 0.017 m³/s through a sealed vent with no insert, dividing flow by open area gives the following mean speeds in either direction.

| Section | Nominal open area | Mean speed |
| --- | ---: | ---: |
| Ø100 mm duct | 7,854 mm² | 2.16 m/s |
| Ø94 mm collar bore | 6,940 mm² | 2.45 m/s |
| Annular slot between Ø172 and Ø192 mm | 5,718 mm² | 2.97 m/s |

Both versions have the same nominal areas. The offset changes the path inside the pan and can make flow uneven around the rim. Available fan pressure and losses determine actual flow. Measure the whole vent with the face installed, separately for supply and extract. A single reading at one point in the slot can be misleading.

## Rebuild and check

Run these commands from the repository root with Python 3.12. The checked-in files can be printed directly.

```sh
python3.12 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements.txt
python build.py
python test_models.py -v
```

[build.py](build.py) regenerates STLs, 3MF test plates and STEP assemblies. The illustrated guides and README images are separate. The default build generates all three folders. Use `--variant shifted` to build both shifted depths, or select a single depth and a separate output directory for experiments.

```sh
python build.py --variant shifted --depth 50 --output out
```

The generator checks seated fit, clip insertion along the dovetail, collar installation, insert clearance and tool access. [test_models.py](test_models.py) checks exported solids, hole positions, clip profiles, print orientation, overhangs, test plates and the six-part assemblies.

## Version history

| Tag | Change |
| --- | --- |
| [V7.1.0](https://github.com/kajuwise/concealed_vent/releases/tag/v7.1.0) | 40 mm and 50 mm shifted pans with the same face and clips |
| [V7](https://github.com/kajuwise/concealed_vent/releases/tag/v7) · [source with test dependencies](https://github.com/kajuwise/concealed_vent/tree/v7.0.1) | Both layouts with replaceable flat-printed PLA clips |
| [V6](https://github.com/kajuwise/concealed_vent/tree/v6) | Both layouts with joined stems printed directly on the face |
| [V5](https://github.com/kajuwise/concealed_vent/tree/v5) | Reinforced foundations on the shifted version |
| [V4](https://github.com/kajuwise/concealed_vent/tree/v4) | Shifted opening 70 mm below the rim |
| [V3](https://github.com/kajuwise/concealed_vent/tree/v3) | Original centred vent |
