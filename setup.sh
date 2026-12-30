#!/bin/bash
# Prepares a fresh copy from git for rebuilding: Python packages into .venv, esbuild into tools/.
# Needs uv (it fetches Python 3.12 by itself) or python3.12, and an internet connection once.  Afterwards run ./rebuild.sh
cd "$(dirname "$0")" || exit 1
set -e
if command -v uv >/dev/null; then
  [ -x .venv/bin/python ] || uv venv --python 3.12 .venv
  uv pip install --python .venv/bin/python -r requirements.txt
elif command -v python3.12 >/dev/null; then
  [ -x .venv/bin/python ] || python3.12 -m venv .venv
  .venv/bin/python -m pip install --upgrade pip >/dev/null
  .venv/bin/python -m pip install -r requirements.txt
else
  echo "Please install uv (https://docs.astral.sh/uv) or Python 3.12 first."; exit 1
fi
if [ ! -x tools/esbuild ]; then
  case "$(uname -s)-$(uname -m)" in
    Linux-x86_64) P=linux-x64;; Linux-aarch64) P=linux-arm64;; Darwin-arm64) P=darwin-arm64;; Darwin-x86_64) P=darwin-x64;;
    *) echo "No ready-made esbuild for this computer. Put version 0.24.2 into tools/esbuild yourself."; exit 1;;
  esac
  mkdir -p tools; T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
  curl -fsSL "https://registry.npmjs.org/@esbuild/$P/-/$P-0.24.2.tgz" -o "$T/e.tgz"; tar -xzf "$T/e.tgz" -C "$T"; cp "$T/package/bin/esbuild" tools/esbuild; chmod +x tools/esbuild
fi
echo "Ready. Now run ./rebuild.sh"
