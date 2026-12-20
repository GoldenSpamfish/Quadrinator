#!/usr/bin/env bash
# One-command reproducible build & install of Tier-2 Native Quadrinator-Orca C++ on WSL2 Ubuntu 24.04.
# Usage (from inside WSL2 Ubuntu-24.04):
#   bash slicer/quadrinator_orca/build_on_wsl.sh
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
ORCA_DIR="${ORCA_DIR:-$HOME/quadrinator-orca}"
ORCA_COMMIT="44305b1178e994178a0de95a355b68b4d7ce9728"
# Cap parallel C++ jobs by available RAM (~2.6 GB per heavy CGAL/GUI TU) so WSL2 never thrashes swap
MEM_KB="$(awk '/MemTotal/ {print $2}' /proc/meminfo 2>/dev/null || echo 16000000)"
MAX_RAM_JOBS="$(( MEM_KB / 2600000 ))"
[ "$MAX_RAM_JOBS" -lt 2 ] && MAX_RAM_JOBS=2
CPU_JOBS="$(nproc 2>/dev/null || echo 4)"
DEFAULT_JOBS="$(( CPU_JOBS < MAX_RAM_JOBS ? CPU_JOBS : MAX_RAM_JOBS ))"
[ "$DEFAULT_JOBS" -gt 12 ] && DEFAULT_JOBS=12
JOBS="${JOBS:-$DEFAULT_JOBS}"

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

echo "=== [4/5] Applying Quadrinator Tier-2 C++ patches, Orange 4x Branding & compiling ($JOBS jobs) ==="
python3 "$SCRIPT_DIR/apply_quadrinator_patch.py" "$ORCA_DIR"
python3 "$SCRIPT_DIR/apply_quadslicer_branding.py" "$ORCA_DIR"
mkdir -p "$ORCA_DIR/resources/models"
for q in 1 2 3 4; do
    if [ -f "$REPO_ROOT/cad/exports/toolhead_rev7_q${q}.stl" ]; then
        cp "$REPO_ROOT/cad/exports/toolhead_rev7_q${q}.stl" "$ORCA_DIR/resources/models/quadrinator_toolhead_q${q}.stl"
    fi
done
if [ -f "$REPO_ROOT/cad/exports/toolhead_rev7_moving.stl" ]; then
    cp "$REPO_ROOT/cad/exports/toolhead_rev7_moving.stl" "$ORCA_DIR/resources/models/quadrinator_toolhead.stl"
elif [ -f "$REPO_ROOT/cad/exports/toolhead_rev5_moving.stl" ]; then
    cp "$REPO_ROOT/cad/exports/toolhead_rev5_moving.stl" "$ORCA_DIR/resources/models/quadrinator_toolhead.stl"
fi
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
sudo cp "$ORCA_DIR/resources/images/OrcaSlicer_192px.png" /usr/share/pixmaps/quadslicer.png
cp "$ORCA_DIR/resources/images/OrcaSlicer.ico" "$REPO_ROOT/slicer/Quadrinator-Orca.ico"
cp "$ORCA_DIR/resources/images/OrcaSlicer.ico" "$REPO_ROOT/slicer/QuadSlicer.ico"

sudo tee /usr/share/applications/quadrinator-orca.desktop > /dev/null << 'EOF'
[Desktop Entry]
Name=QuadSlicer
GenericName=Quadrinator 4x Native CAD-Proofed 3D Slicer
Comment=Tier-2 Native 4-Quadrant Clipper2 Fork of OrcaSlicer with Rev 7.1 CAD Anti-Crash & MCP
Exec=/usr/local/bin/quadrinator-orca %U
Icon=/usr/share/pixmaps/quadslicer.png
Terminal=false
Type=Application
Categories=Graphics;3DGraphics;Engineering;
StartupNotify=true
MimeType=model/stl;application/vnd.ms-3mfdocument;application/prs.wavefront-obj;
EOF

echo "DONE! Now run on Windows PowerShell: .\\slicer\\install_desktop_shortcuts.ps1"
