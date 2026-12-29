# Measured outer body

The outer skin was measured from photographs, because no body drawing of the 323 BA sedan with usable curves could be found.

* Six photos of one car (front, rear, four corners) were solved together: camera positions, lens and about 45 panel lines,
  with the left/right symmetry of the body and the 2605 mm wheelbase as scale.  Typical line error 1-2 mm.
* Photos: Wikimedia Commons, "1995-1996 Mazda 323 (BH) 1.6 Interplay Sedan (10-04-2018) 01-06" (same body shell as the BA sedan).
  They are not stored here, only the numbers read from them.
* `lines.json`   panel gaps and edges of the left half (mm, vehicle axes, photographed ride height)
* `skin.npz`     smooth surface through those lines (left half): points X, triangles F, unrolled plane q, centre-line mask ctr
* `photos.json`  solved cameras and the traced outlines used for the crown of roof and bumpers
* `tools/`       the scripts, for reference (they expect the photos next to them)

The photographed car sat 38 mm lower than the catalogue height of 1420 mm (tired springs), so the CAD adds 38 mm in z.
Checks: length 4336 mm (catalogue 4335), width over the arches 1684 mm (catalogue 1695 with trim), rim 396 mm (nominal 390).
