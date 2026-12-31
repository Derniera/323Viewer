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
| `kinpose.py` | Runs `viewer/src/kin.js` in a browser and writes the moving positions for `cad/poses.py` |
