# Measured outer body

The outer skin was measured from photographs, because no body drawing of the 323 BA sedan with usable curves could be found.

* **First car** (v2.0): six photos (front, rear, four corners) solved together: camera positions, lens and about 45 panel lines, with the
  left/right symmetry of the body and the 2605 mm wheelbase as scale.
  Wikimedia Commons, "1995-1996 Mazda 323 (BH) 1.6 Interplay Sedan (10-04-2018) 01-06" (same body shell as the BA sedan, right-hand drive).
* **Owner's car** (v2.2): seven photos of the front and one of the rear, solved together with the first six. The photos are private and not stored
  here, only numbers read from them.
* Rulers besides the wheelbase: the 14 inch rims (three views) and the 520 mm number plates, front and rear. They check each other: with the rims
  as the only ruler the front plate holder comes out at 523 mm; with the plates as the only ruler the rim comes out at 387 mm (nominal 389.4).

| Check | Model | Catalogue |
|---|---|---|
| Length over the bumpers | 4323 mm | 4335 to 4340 mm |
| Width | 1701 mm | 1695 to 1710 mm, depending on the source |
| Height over the ground (loaded tyre radius 285 mm) | 1429 mm | 1420 mm |

So the whole body is good to about 0.6 %. Edges of the front bumper, lamps and grille fit the photos within 1 to 3 pixels, that is about 3 mm; free
surfaces between them about 5 mm. The photographed cars sat about 30 mm lower than the catalogue height (old springs); the CAD
adds 34 mm in z (`DZ` in `cad/shellgeo.py`).

Corrected in v2.2:

* The middle of the front bumper in v2.0/2.1 had been set by hand so that the length matched the catalogue. It is now measured (face at x 793 mm; the old
  surface had a belly up to 819 mm).
* The gap above the bumper was 24 mm off in the middle, the lower edge of the grille opening about 20 mm.
* The depth of the rear bumper had also been set by hand. A symmetry test on the edge between paint and black plastic confirms it within about 4 mm.

Files:

* `lines.json`   panel gaps and edges of the left half (mm, vehicle axes, photographed ride height)
* `details.json` smaller outlines
* `skin.npz`     smooth surface through those lines (left half): points X, triangles F, unrolled plane q, centre-line mask ctr
* `photos.json`  cameras of the first six photos (v2.2 solution, and `cameras_v21`) and the traced outlines used for the crown of roof and bumpers
* `tools/`       the scripts, for reference (they expect the photos next to them). `rescale.py` and `own_front.py` made the v2.2 files from the v2.1 files

The front bumper itself is described in `cad/bumper.py`.
