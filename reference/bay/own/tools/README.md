# How the engine bay was measured

Source: 14 photos of the owner's engine bay. They are private (number plate, VIN plate and the VIN stamped in the cowl are readable) and are not in the repository. Without them these scripts only document the method. They use fixed paths of a scratch folder: `ph/p01.jpg` to `p14.jpg` are the photos, `S/` holds enlarged crops.

| Script | Does |
|---|---|
| `obs.py`, `ba.py`, `geo.py` | Points read in the photos, all cameras solved together (0.56 px) |
| `model.py`, `fr.py` | From the solution to the frame of the car and of the engine (scale: spark plugs 92.5 mm apart, strut towers) |
| `cut.py`, `rl.py` | Enlarged crops with a ruler, positions read there, point from two or more photos |
| `curve.py`, `snap.py`, `snapall.sh` | Course of a hose in space from its middle line in several photos, then fitted to both of its edges |
| `circ.py` | Round edges (clamps, vacuum chamber) from points in several photos |
| `chf.py`, `chfit.py`, `runfit*.py` | Intake chamber: its frame, course of the four bends from their outlines in six photos |
| `expo.py` | Writes `../lines.json`, which `cad/layout.py` reads |
| `view.py`, `ovl.py`, `pj.py` | Model seen through the cameras of the photos, lines and points drawn into the photos |
| `near.py`, `real.py`, `hit.py` | What a hose touches, where a straight line meets the parts |
| `tube.py`, `poly.py` | Best method: a tube with free course and thickness (or a bent steel pipe with straight pieces) fitted to both of its edges in all photos at once |
| `zoom.py`, `sec.py`, `unroll.py`, `rect.py`, `rect2.py` | Strongly enlarged crop with ruler; section through the model; a pipe or a patch of the firewall unrolled from a photo |
| `thick.py` | Thickness of every visible hose, pipe or lead measured in the photos and compared with the model |
| `pview.py`, `pviews.py` | The real viewer seen through the camera of a photo: one picture with parts hidden, or all photos in one go (both need Chrome with a debugging port) |
| `tyregap.py`, `sec2.py` | Smallest distance of the front tyres to everything fixed over steering angle and travel; section through all parts with the tyre in its extreme positions |
| `rimfit.py`, `course.py`, `quick.py` | Tilted rim of the air cleaner fitted to its edge; whole course of a line over an enlarged photo; puts single rebuilt modules into the present scene |
| `free.py`, `lineends.py` | Planned course against all parts with its tightest bend; every end of every line must sit in a plug, node or fitting |
| `vis.py`, `v14.sh` | Final test: only the visible stretches of all lines drawn over the photos, each one has to lie on something real |
| `rq.sh`, `look.sh`, `final.sh`, `chk2.sh` | Routes single lines, lists contacts, runs seats, bolt holes and all checks |
| `kinpose.py` | Runs `viewer/src/kin.js` in a browser and writes the moving positions for `cad/poses.py` |
