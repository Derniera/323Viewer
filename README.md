# Mazda 323 S 1.8 16V (BA, BP-ZE, 84 kW), mechanical 3D model

**Open `viewer/index.html`** with a double click (Firefox, Chrome or Edge). It works offline. Keep the folder complete.

## What you can do in it

| Button | Use |
|---|---|
| Views at the top | Whole car, engine bay, engine, engine internals, gearbox, axles, exhaust, cooling, underbody |
| Click a part | Name, size, weight, bolts on it with thread, spanner and torque, manual page, notes field |
| Parts / Bolts | Search all parts, search all bolts, colour bolts by spanner size |
| Repairs | 24 step-by-step guides in the order of your service manual |
| Explode, Section | Pull the car apart, or cut through it in three directions |
| Measure | Click two holes, edges or faces. Holes snap to their centre and show the diameter |
| Drive | Run the engine slowly, select gears, press the clutch, steer, compress the suspension |
| My part | Load an STL you designed and place it in the car to see whether it fits |

Keys: `F` fit, `I` isolate, `X` see through the rest, `H` hide, `M` measure, `Space` run or stop, `Esc` back.

## How far to trust the sizes

Every part shows where its size comes from.

| Label | Meaning | Use |
|---|---|---|
| Factory manual / Mazda data / Catalogue | Published number | Directly |
| Derived | Calculated from known numbers (e.g. steering arm from rack stroke and steering angles) | Usually within a few mm |
| Measured from photos | Scaled from square-on photos of the real part | About 0.5 mm for gaskets, 1 to 5 mm for castings |
| Estimated | Right place, right kind of shape | **Measure on the car before you make a part** |

Things to know:

- Your manual is the US 1996 Protege edition. Engine internals are not in it; they come from Mazda data for the same BP engine in the MX-5 1.8.
- Torques are from the manual. Thread sizes follow from the torque class and Mazda practice, bolt lengths are estimated. Check your bolt before you buy one.
- The body panels are boundaries placed around the known mounting points. They were shaped so that nothing touches at full steering lock and full suspension travel.
- Worth checking on your car, because versions differ: rear discs or drums, ABS, air conditioning, wheel size, gearbox code (F25M-R assumed), clutch size (200 mm for the BA 1.8 16V in European catalogues, 215 mm in an Australian one).

## Designing your own part

1. Select the neighbouring part. `STEP file` gives exact geometry for FreeCAD, Fusion and others. `Save STL` works for every part.
2. STEP and STL are in car coordinates (mm): x forward, y left, z up, zero between the front wheel centres. Neighbours line up by themselves.
3. Export your design as STL and load it with **My part**.

STEP files are in `export/step/`. Castings and pressings have no STEP file, only STL.

## Changing the model

Dimensions are in `cad/dims.py`, mounting points in `cad/layout.py`, the parts in `cad/m_*.py`.

    ./rebuild.sh         # new geometry and viewer data, under a minute
    ./rebuild.sh step    # also the STEP files, about two minutes

The hidden folder `.venv` (0.9 GB) and `build` are only needed for rebuilding.

`cad/clash.py` lists parts that run into each other. Sources and working notes are in `reference/NOTES.md`, the searchable text of the manual in `reference/manual_text/`.
