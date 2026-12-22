# Concealed vent V6

The [straight](straight/) and [shifted](shifted/) versions share a Ø210 mm rim, Ø172 mm removable face, 10 mm air slot and Ø94 mm collar bore. Measure from the top of the outside rim to the duct centre.

| Straight · 105 mm | Shifted · 70 mm |
| :---: | :---: |
| ![Centred pan](images/straight.png) | ![Pan with the opening 35 mm higher](images/shifted.png) |
| [Straight guide](straight/Vent-installation-and-parts.pdf) | [Shifted guide](shifted/Vent-installation-and-parts.pdf) |

V6 has integrated clips on the face. Both arms share a solid stem for 4 mm beyond a reinforced base. The split ends in a 1.85 mm radius. The catches sit 2.8 mm deeper than V5. Keep the face and pan together from the same folder and version.

| Test tongue | Seated section |
| :---: | :---: |
| ![Integral stem](images/tongue.png) | ![Joint in section](images/joint.png) |

Print the small tongue and socket samples first. Check that the joint holds and releases without cracks. The model has been checked in CAD and still needs physical testing. Each folder includes the print parts, a STEP assembly with the 10 mm projection and an installation guide.

Use Python 3.12 and install the dependencies with `python -m pip install -r requirements.txt`. Run `python build.py` to regenerate the STLs and STEP assemblies and `python test_models.py` to check the exports.
