#!/bin/bash
# Rebuilds the model after a change in cad/*.py.   ./rebuild.sh        geometry + viewer
#                                                  ./rebuild.sh step   also STEP and STL export
cd "$(dirname "$0")" || exit 1
(cd cad && ../.venv/bin/python pack.py) || exit 1
tools/esbuild viewer/src/app.js --bundle --minify --format=iife --target=firefox115,chrome110,safari15 --alias:three=./viewer/src/lib/three.module.js --outfile=viewer/app.js --log-level=warning || exit 1
[ "$1" = step ] && (cd cad && ../.venv/bin/python export.py)
(cd cad && ../.venv/bin/python pages.py)
(cd cad && ../.venv/bin/python phone.py && { ../.venv/bin/python phone.py share || echo "No copy for friends made (it needs the package meshoptimizer)."; })
echo "Done. Open viewer/index.html. For the phone: viewer/phone"
