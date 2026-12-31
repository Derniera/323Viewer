# Mazda 323 S 1.8 16V (BA sedan, BP-ZE, 84 kW), 3D model

**Open `viewer/index.html`** with a double click (Firefox, Chrome or Edge). It works offline. Keep the folder complete.

## What you can do in it

| Button | Use |
|---|---|
| Views at the top | Whole car, engine bay, chassis, engine, internals, gearbox, axles, exhaust, cooling, underbody |
| Outer body, Frame | Solid, see-through or off. `Open` moves bonnet, boot, doors and fuel lid. Paint colours are at the top |
| Light | `bright`: always the same light, moving or not, and it reaches into hidden places. `studio`: works out soft shadows when you stop, for a nicer picture. Your choice is remembered |
| Click a part | Name, size, weight, the bolts on it with thread, spanner and torque, manual page, notes field |
| Parts / Bolts | Search all parts, search all bolts, colour bolts by spanner size |
| Repairs | 32 step-by-step guides, based on your service manual |
| Explode, Section | Pull the car apart, or cut through it in three directions |
| Measure | Click two holes, edges or faces. Holes snap to their centre and show the diameter |
| Drive | Run the engine slowly, open the intake shutters, select gears, press the clutch, steer, compress the suspension |
| My part | Load an STL you designed and place it in the car to see whether it fits |

Keys: `F` fit, `I` isolate, `X` see through the rest, `H` hide, `M` measure, `L` light, `Space` run or stop, `Esc` back.

## On the phone

The same model with all its details, but another interface: the car fills the screen, and everything else comes up from the bottom edge (from the right when the phone lies on its side). It appears by itself on a small touch screen or in a window narrower than 620 pixels.

| Finger | Does |
|---|---|
| One finger | Turn |
| Two fingers | Move and zoom |
| Tap | What is this part or bolt? Next to a small bolt is close enough |
| Double tap | Zoom in there. Keep the second tap down and slide to zoom with one hand |
| Press and hold | Hide the part to see behind it. `Undo` brings it back |

A part or bolt chosen from the list is shown even when it sits behind others: the rest turns to glass. Repair guides keep the screen on, and after a break the page comes back to the same step. To measure, move the model under the cross and press `Set point`, or tap the spot.

Ways to open it:

1. **From the internet:** put the folder `viewer/phone` on a web server. The first start loads 32 MB, later ones take the model from the phone's memory.
2. **At home over Wi-Fi, with the pages of the service manual:** run `python3 -m http.server 8323 --directory viewer` here and open `http://<address of this PC>:8323` on the phone. Everyone in the same network can open it while this runs. Stop it with Ctrl+C.
3. **Without any network:** copy the single file `viewer/phone/mazda323.html` (33 MB) to the phone and open it with Chrome.

### A copy for friends

`viewer/share` is made for phones you do not know: half the triangles (at most 0.5 mm away from the full shapes), 17 MB, and texts without personal remarks. It runs in the browser on Android and on iPhones from iOS 15, without installing anything.

- **As a link (Android and iPhone):** put the folder on a web server and send its address.
- **As a file (Android only):** send `viewer/share/Mazda323.html` (18 MB) and open it with Chrome. An iPhone shows a sent file only as a preview in which nothing runs.

Left out on the phone: `My part` and saving STL or STEP files. Notes stay on the device where you write them. The scanned manual pages are only in way 2; elsewhere you see the page number.

## How far to trust the sizes

Every part shows where its size comes from.

| Label | Meaning | Use |
|---|---|---|
| Factory manual / Mazda data / Catalogue | Published number | Directly |
| Derived | Calculated from known numbers (e.g. steering arm from rack stroke and steering angles) | Usually within a few mm |
| Measured from photos | Scaled from square-on photos of the real part, or from solved camera positions | About 0.5 mm for gaskets, 1 to 5 mm for castings, 3 mm for body gaps, 8 mm for the free body surface |
| Estimated | Right place, right kind of shape | **Measure on the car before you make a part** |

Things to know:

- The equipment follows your car: rear drum brakes, ABS, air conditioning, left-hand drive. The outside follows your own photos: 1994-96 front with fog lamps, champagne paint, 7-spoke alloy wheels, no side mouldings, rear bumper with a black lower part. The gearbox is modelled as F25M-R until you have read the code on it.
- The engine bay follows 14 photos of your own car, taken from all sides and solved together: engine position, intake, throttle body, right engine mount, hoses, pipes and wiring. What several photos show is within about 5 mm. Where all photos look from the same side, the depth can be off by 15 mm. Your strut brace and other accessories are not in the model.
- The intake is the 1.8 one with VICS (four curved runners, shutters, vacuum actuator). Chamber, throttle body and everything on them were measured on your photos, about ±4 mm. The lower half is hidden from above and comes from photos of other 1.8 engines, about ±8 mm. Many web photos labelled 1.8 show the 1.5.
- Where the EGR valve would sit, the model has a blanking plate. Other 1.8 cars have either version. Your photos show a third solenoid valve and a second vacuum hose, which suggests that yours has the valve, but the place itself is hidden (manual p. 241).
- Brake pipes: the layout (valve in the middle of the firewall behind the intake, three pipes together over the brake booster) is from Mazda's parts catalogue for the 323 with ABS and rear drums, the place of the valve from your photos. On your car the black cover hides the pipes, so between the ABS unit and the valve their exact course is estimated. The ABS unit below the battery is hidden too; its place and size are from the manual.
- Of the wiring, only what your photos show is measured. Estimated are the stretches below the intake manifold, along the engine block, behind the strut towers and in front of the radiator panel. Wiring of horns, ABS and rear lamps is not in the model.
- Your manual is the US 1996 Protege edition. Engine internals are not in it; they come from Mazda data for the same BP engine in the MX-5 1.8.
- Torques are from the manual. Thread sizes follow from the torque class and Mazda practice, bolt lengths are estimated. Check your bolt before you buy one.
- Every bolt sits on something and screws into something, but the exact position of bracket bolts on block, gearbox and body is estimated unless the part says otherwise.
- The outer body was measured from 14 photos of two sedans, one of them yours, with wheelbase, rims and number plates as rulers. Length 4323 mm, width 1701 mm (catalogue 4335 to 4340 and 1695 to 1710). Expect about 3 mm on edges of the front bumper, lamps and grille, 5 mm on free surfaces. The sheet metal behind it is a boundary around the known mounting points, about ±15 mm.
- Of the fog lamps only the glass is measured; housing, bulb and bracket are estimated, and so is the seal in the gap below the headlamps. Width and offset of your alloy wheels are assumed (5.5J, ET45): the real numbers are cast on the inside of the wheel. They decide the clearance to the bodywork; in the model the rear tyre reaches the edge of the bumper after 30 mm of spring travel, so the slider ends there. The front slider ends at 45 mm, where the strut meets its rubber stop. The end of the tail pipe is read from one photo, about ±20 mm.
- The engine leans 9° forwards at the top, about ±1.5°, and sits within about ±8 mm. The sheet metal around it is less certain, so measure the room to the radiator and the firewall on the car before you build something there.
- Clutch size differs between catalogues: 200 mm for the European BA 1.8 16V, 215 mm in an Australian one.

What is still open, what to measure on the car and ideas for later: [TODO.md](TODO.md).

## Designing your own part

1. Select the neighbouring part. `STEP file` gives exact geometry for FreeCAD, Fusion and others. `Save STL` works for every part.
2. STEP and STL are in car coordinates (mm): x forward, y left, z up, zero between the front wheel centres. Neighbours line up by themselves.
3. Export your design as STL and load it with **My part**.

STEP files are in `export/step/`. Castings and pressings have no STEP file, only STL.

## Versions

The folder is a git repository. Each release has a tag, with your changes in between.

    git tag                       # v1.0  v2.0  v2.1  v2.2  v2.3  v2.4
    git log --oneline             # what changed
    git switch -c my-change       # try something without touching the release
    git switch --detach v1.0      # go back to an old version, then ./rebuild.sh

Rebuilt files (`build`, `viewer/data`, `viewer/phone`, `viewer/share`, `export`), the Python packages and the scanned manual pages are not in git. In a fresh copy run `./setup.sh` once (needs internet and `uv` or Python 3.12), then `./rebuild.sh` (about six minutes the first time). For the manual pages the PDF has to lie in a folder `Manuals` next to the model folder.

## Changing the model

Dimensions are in `cad/dims.py`, mounting points in `cad/layout.py`, the parts in `cad/m_*.py`. The strength of both lights is set in `LIGHT` in `viewer/src/materials.js`.

    ./rebuild.sh         # new geometry and viewer data, about three minutes
    ./rebuild.sh step    # also the STEP files, about two minutes more

The phone interface is in `viewer/src/phone.js` and `viewer/phone.css`, its files are packed by `cad/phone.py`. `phone.py light` makes a version with half the triangles for a weak phone, `phone.py share` the copy for friends (both need `pip install meshoptimizer` and a C++ compiler). `viewer/src/inflate.js` unpacks the data on phones whose browser cannot. `tools/thumbs.py` renders the small pictures of the views again.

After you move something, run these from `cad/` with `../.venv/bin/python`:

| Tool | What it does |
|---|---|
| `route.py [name ...]` | Lays hoses, pipes and cables again so they clear everything |
| `weld.py` | Puts weld nuts behind sheet metal where a bolt needs one |
| `bolts.py --drill` | Cuts bolt holes and spot faces into the parts |
| `bolts.py` | Lists bolts that sit loose, screw into nothing or run into something |
| `clash.py` | Lists parts that run into each other |
| `loose.py --pieces` | Lists parts that are attached to nothing and line ends that go nowhere |
| `ends.py 3.5 60` | Lists pipe ends and nipples with nothing on them. Bearings, bushes and studs show up too |
| `poses.py` | The same as `clash.py` in 66 positions of steering, suspension, engine and opening panels |

Sources and working notes are in `reference/NOTES.md`, how the body was measured in `reference/body/README.md`, the searchable text of the manual in `reference/manual_text/`.
