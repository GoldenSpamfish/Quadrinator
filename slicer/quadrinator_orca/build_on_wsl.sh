#!/usr/bin/env bash
# One-command reproducible build & install of Tier-2 Native Quadrinator-Orca C++ on WSL2 Ubuntu 24.04.
# Usage (from inside WSL2 Ubuntu-24.04):
#   bash slicer/quadrinator_orca/build_on_wsl.sh
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
ORCA_DIR="${ORCA_DIR:-$HOME/quadrinator-orca}"
ORCA_COMMIT="44305b1178e994178a0de95a355b68b4d7ce9728"
JOBS="${JOBS:-16}"

echo "=== [1/5] Checking WSL2 build tools & Mesa D3D12 ==="
sudo apt-get update -qq
sudo apt-get install -y -qq git cmake ninja-build build-essential ccache pkg-config python3 libgtk-3-dev libgl1-mesa-dri mesa-utils

echo "=== [2/5] Cloning OrcaSlicer ($ORCA_COMMIT) into $ORCA_DIR (native ext4) ==="
if [ ! -d "$ORCA_DIR/.git" ]; then
    mkdir -p "$ORCA_DIR"
    cd "$ORCA_DIR"
    git init
    git remote add origin https://github.com/SoftFever/OrcaSlicer.git
    git fetch --depth 1 origin "$ORCA_COMMIT"
    git checkout FETCH_HEAD
fi

echo "=== [3/5] Installing & building OrcaSlicer C++ dependencies (first run ~6-12 min) ==="
cd "$ORCA_DIR"
if [ ! -d "$ORCA_DIR/deps/build/OrcaSlicer_dep" ]; then
    ./build_linux.sh -u
    ./build_linux.sh -d -J 4 -j "$JOBS"
fi

echo "=== [4/5] Applying Quadrinator Tier-2 C++ patches & compiling ($JOBS jobs) ==="
python3 "$SCRIPT_DIR/apply_quadrinator_patch.py" "$ORCA_DIR"
cmake -S . -B build \
    -DCMAKE_LINKER=/usr/bin/ld \
    -DCMAKE_EXE_LINKER_FLAGS='' \
    -DCMAKE_SHARED_LINKER_FLAGS='' \
    -DCMAKE_MODULE_LINKER_FLAGS='' \
    -DCMAKE_C_COMPILER_LAUNCHER=/usr/bin/ccache \
    -DCMAKE_CXX_COMPILER_LAUNCHER=/usr/bin/ccache \
    -G 'Ninja Multi-Config' \
    -DSLIC3R_PCH=ON -DORCA_TOOLS=ON
cmake --build build --config Release --target OrcaSlicer -j "$JOBS"

echo "=== [5/5] Installing /usr/local/bin/quadrinator-orca, GPU launcher & WSLg .desktop ==="
python3 -c "
import pathlib, subprocess
src = pathlib.Path('$REPO_ROOT/slicer/quadrinator-orca.sh').read_bytes().replace(b'\r\n', b'\n')
tmp = pathlib.Path('/tmp/quadrinator-orca.sh')
tmp.write_bytes(src)
subprocess.run(['sudo', 'cp', str(tmp), '/usr/local/bin/quadrinator-orca'], check=True)
subprocess.run(['sudo', 'chmod', '+x', '/usr/local/bin/quadrinator-orca'], check=True)
"
sudo cp "$ORCA_DIR/resources/images/OrcaSlicer_192px.png" /usr/share/pixmaps/quadrinator-orca.png
cp "$ORCA_DIR/resources/images/OrcaSlicer.ico" "$REPO_ROOT/slicer/Quadrinator-Orca.ico"

sudo tee /usr/share/applications/quadrinator-orca.desktop > /dev/null << 'EOF'
[Desktop Entry]
Name=Quadrinator-Orca
GenericName=Quadrinator 4-Quad Native 3D Slicer
Comment=Tier-2 Native 4-Quadrant Clipper2 Fork of OrcaSlicer (GPU Accelerated)
Exec=/usr/local/bin/quadrinator-orca %U
Icon=/usr/share/pixmaps/quadrinator-orca.png
Terminal=false
Type=Application
Categories=Graphics;3DGraphics;Engineering;
StartupNotify=true
MimeType=model/stl;application/vnd.ms-3mfdocument;application/prs.wavefront-obj;
EOF

echo "DONE! Now run on Windows PowerShell: .\\slicer\\install_desktop_shortcuts.ps1"
