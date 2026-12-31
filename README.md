# Mazda 323 BA 1.8 16V in 3D

An interactive 3D model of the mechanical side of a 1996 Mazda 323 S sedan (BA) with the 1.8 16V engine (BP-ZE, 84 kW): 1103 parts, 875 bolts with thread, spanner size and torque, and 32 step-by-step repair guides. Use it to see how something is fixed before you take it apart, to plan a repair, or to design a new part.

![Engine bay of the model in the viewer](pictures/viewer.jpg)

## Open it

- **[In the browser](https://derniera.github.io/323Viewer/)**, on a PC, tablet or phone. Nothing to install, it loads about 13 MB.
- **As a file:** download [`Mazda323.html`](Mazda323.html) with the download button on its page and open it in a browser. This works without internet, on a PC and on Android (open it with Chrome). An iPhone only shows a preview of a downloaded file, so use the link there.

It should run on iPhones from iOS 15, on Android phones from about 2017 and in any current browser on a PC.

## Which car it is

The model follows one real car, left-hand drive and built for Europe: 1.8 16V with the VICS intake, 5-speed manual gearbox, rear drum brakes, ABS, air conditioning, the 1994-96 front with fog lamps, 7-spoke alloy wheels. In the USA the same car was sold as the Protegé.

Other versions differ, so take care with these:

- **323 F:** longer front, so the engine bay is a different one.
- **Smaller engines:** another engine and another intake. Many photos on the web labelled 1.8 show the 1.5.
- **Rear disc brakes, no ABS or right-hand drive:** other brake parts, pipes and pedals.

## What you can do in it

| Button | Use |
|---|---|
| Views at the top | Whole car, engine bay, chassis, engine, internals, gearbox, axles, exhaust, cooling, underbody |
| Outer body, Frame | Solid, see-through or off. `Open` moves bonnet, boot, doors and fuel lid. Paint colours are at the top |
| Light | `bright`: always the same light, moving or not, and it reaches into hidden places. `studio`: works out soft shadows when you stop, for a nicer picture |
| Click a part | Name, size, weight, the bolts on it with thread, spanner and torque, page in the service manual, a field for your notes |
| Parts / Bolts | Search all parts, search all bolts, colour bolts by spanner size |
| Repairs | 32 step-by-step guides, based on the Mazda service manual |
| Explode, Section | Pull the car apart, or cut through it in three directions |
| Measure | Click two holes, edges or faces. Holes snap to their centre and show the diameter |
| Drive | Run the engine slowly, open the intake shutters, select gears, press the clutch, steer, compress the suspension |
| My part | Load an STL you designed and place it in the car to see whether it fits |

Keys: `F` fit, `I` isolate, `X` see through the rest, `H` hide, `M` measure, `L` light, `Space` run or stop, `Esc` back.

![The engine pulled apart](pictures/exploded.jpg)

### On a phone

The same model with another interface: the car fills the screen, and everything else comes up from the bottom edge (from the right when the phone lies on its side). It appears by itself on a small touch screen or in a window narrower than 620 pixels.

| Finger | Does |
|---|---|
| One finger | Turn |
| Two fingers | Move and zoom |
| Tap | What is this part or bolt? Next to a small bolt is close enough |
| Double tap | Zoom in there. Keep the second tap down and slide to zoom with one hand |
| Press and hold | Hide the part to see behind it. `Undo` brings it back |

A part or bolt chosen from the list is shown even when it sits behind others: the rest turns to glass. Repair guides keep the screen on, and after a break the page comes back to the same step. To measure, move the model under the cross and press `Set point`, or tap the spot. `My part` and saving files are only in the PC interface. Notes stay on the device where you write them.

## How far to trust the sizes

This is a hobby project without any guarantee. Check sizes and torques on the car or in the service manual before you rely on them, above all on brakes, steering and suspension.

Every part shows where its size comes from.

| Label | Meaning | Use |
|---|---|---|
| Factory manual / Mazda data / Catalogue | Published number | Directly |
| Derived | Calculated from known numbers (e.g. steering arm from rack stroke and steering angles) | Usually within a few mm |
| Measured from photos | Scaled from square-on photos of the real part, or from solved camera positions | About 0.5 mm for gaskets, 1 to 5 mm for castings, 3 mm for body gaps, 8 mm for the free body surface |
| Estimated | Right place, right kind of shape | **Measure on the car before you make a part** |

Things to know:

- **Engine bay:** it follows 14 photos of the car, taken from all sides and solved together: engine position, intake, throttle body, right engine mount, hoses, pipes and wiring. What several photos show is within about 5 mm. Where all photos look from the same side, the depth can be off by 15 mm.
- **Intake:** four curved runners with shutters and vacuum actuator (VICS). Chamber, throttle body and everything on them were measured on the photos, about ±4 mm. The lower half is hidden from above and comes from photos of other 1.8 engines, about ±8 mm.
- **EGR valve:** where it would sit, the model has a blanking plate. 1.8 cars have either version (manual p. 241).
- **Brake pipes:** the layout (valve in the middle of the firewall behind the intake, three pipes together over the brake booster) is from Mazda's parts catalogue for the 323 with ABS and rear drums, the place of the valve from photos. Between the ABS unit and the valve the exact course is estimated. Place and size of the ABS unit are from the manual.
- **Wiring:** only what the photos show is measured. Estimated are the stretches below the intake manifold, along the engine block, behind the strut towers and in front of the radiator panel. Wiring of horns, ABS and rear lamps is not in the model.
- **Engine internals:** the manual used is the US 1996 Protegé edition, which does not cover them. They come from Mazda data for the same BP engine in the MX-5 1.8.
- **Gearbox:** modelled as F25M-R. Read the code on yours, others were fitted too.
- **Clutch:** catalogues differ, 200 mm for the European BA 1.8 16V, 215 mm in an Australian one.
- **Bolts:** torques are from the manual. Thread sizes follow from the torque class and Mazda practice, bolt lengths are estimated. Check your bolt before you buy one. Every bolt sits on something and screws into something, but the exact position of bracket bolts on block, gearbox and body is estimated unless the part says otherwise.
- **Outer body:** measured from 14 photos of two sedans, with wheelbase, rims and number plates as rulers. Length 4323 mm, width 1701 mm (catalogue 4335 to 4340 and 1695 to 1710). Expect about 3 mm on edges of the front bumper, lamps and grille, 5 mm on free surfaces. The sheet metal behind it is a boundary around the known mounting points, about ±15 mm.
- **Lamps and wheels:** of the fog lamps only the glass is measured. Width and offset of the alloy wheels are assumed (5.5J, ET45). They decide the clearance to the bodywork: in the model the rear tyre reaches the edge of the bumper after 30 mm of spring travel, so the slider ends there. The front slider ends at 45 mm, where the strut meets its rubber stop. The end of the tail pipe is read from one photo, about ±20 mm.
- **Engine position:** the engine leans 9° forwards at the top, about ±1.5°, and sits within about ±8 mm. The sheet metal around it is less certain, so measure the room to the radiator and the firewall on the car before you build something there.

What is still open, and which measurements would help most: [TODO.md](TODO.md). Corrections and measurements are welcome as an issue.

## Designing your own part

1. Select the neighbouring part and press `Save STL`. All files are in car coordinates (mm): x forward, y left, z up, zero between the front wheel centres. Neighbours line up by themselves.
2. Export your design as STL and load it with **My part**.

The web page and `Mazda323.html` hold slightly simplified shapes, at most 0.5 mm off. For the exact ones, and for STEP files for FreeCAD, Fusion and others, build the full version as described below. Castings and pressings have no STEP file, only STL.

## Building the full version

It runs on Linux and needs an internet connection once, plus [uv](https://docs.astral.sh/uv) or Python 3.12. The scripts are prepared for macOS too, but have not been tried there.

    git clone https://github.com/Derniera/323Viewer.git
    cd 323Viewer
    ./setup.sh           # once: Python packages and esbuild
    ./rebuild.sh         # geometry and viewer, about six minutes the first time, later three
    ./rebuild.sh step    # also STEP and STL files in export/, about two minutes more

Then open `viewer/index.html` with a double click. It works offline.

- **Service manual:** it is copyrighted and not included. If you have the US 1996 Protegé manual as a PDF, save it as `Manuals/Protege-1996-1.pdf` next to the project folder (needs `pdftoppm` from Poppler). The viewer then shows the right page beside each part. Do not pass such a copy on.
- **Full model on a phone:** put the folder `viewer/phone` (32 MB) on a web server, or open the single file `viewer/phone/mazda323.html` with Chrome on Android. At home over Wi-Fi: run `python3 -m http.server 8323 --directory viewer` and open `http://<address of the PC>:8323` on the phone. Everyone in the same network can open it while this runs.
- **Light version for the web page:** `viewer/share`, made by `cad/phone.py share`. It needs `meshoptimizer` in the same Python (with uv: `uv pip install --python .venv/bin/python meshoptimizer`) and a C++ compiler; without them the rebuild skips it.

## Changing the model

Dimensions are in `cad/dims.py`, mounting points in `cad/layout.py`, the parts in `cad/m_*.py`. The viewer is in `viewer/src`: `app.js` with model, light and tools, `phone.js` with the phone interface, `procedures.js` with the repair guides. The strength of both lights is set in `LIGHT` in `materials.js`.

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

Working notes and sources are in [reference/NOTES.md](reference/NOTES.md), how the body was measured in [reference/body/README.md](reference/body/README.md), how the engine bay was measured in [reference/bay/own/tools/README.md](reference/bay/own/tools/README.md).

## Versions

| Tag | What came with it |
|---|---|
| v1.0 | First mechanical model |
| v2.0 | Sedan body, drum brakes, ABS and air conditioning, the 1.8 intake, every bolt seated |
| v2.1 | Bright and studio light |
| v2.2 | Front end, rear details and wheels after photos of the car |
| v2.3 | Phone interface |
| v2.4 | Engine bay after photos of the car |
| v2.5 | One file and web page for everyone |

For a release: write its name into `VERSION`, run `./rebuild.sh`, copy `viewer/share/Mazda323.html` into the top folder, commit and tag. The web page is served from the branch `gh-pages`: `git push origin main main:gh-pages` updates both.

## Sources and rights

- Sizes and torques: Mazda service manual (US 1996 Protegé), Mazda parts catalogue, catalogues of part makers and photos. The links are in the working notes. Manual, catalogue and photos are not part of this repository.
- The viewer uses [three.js](https://threejs.org) and [three-mesh-bvh](https://github.com/gkjohnson/three-mesh-bvh), both under the MIT licence (texts in `viewer/src/lib`).
- This project has no connection with Mazda. Mazda, 323 and Protegé are names of Mazda Motor Corporation and only say which car this is.
