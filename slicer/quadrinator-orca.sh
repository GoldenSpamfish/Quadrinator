#!/usr/bin/env bash
set -e

export GDK_BACKEND=x11
export GALLIUM_DRIVER=d3d12
export LIBGL_ALWAYS_INDIRECT=0
export LIBGL_ALWAYS_SOFTWARE=0
export LD_LIBRARY_PATH="/usr/lib/wsl/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export WEBKIT_DISABLE_DMABUF_RENDERER=1
export LC_ALL=C.UTF-8

DATADIR="$HOME/.config/QuadrinatorOrca"
mkdir -p "$DATADIR/user/default/machine" "$DATADIR/user/default/process" "$DATADIR/user/default/filament"

# Pre-seed Quadrinator 4-Quad Machine, Process (both native modes), and High-Flow PLA presets if missing
M_FILE="$DATADIR/user/default/machine/Quadrinator 4-Quad 0.4 nozzle.json"
if [ ! -f "$M_FILE" ]; then
cat > "$M_FILE" << 'JSON'
{
  "type": "machine",
  "name": "Quadrinator 4-Quad 0.4 nozzle",
  "from": "User",
  "instantiation": "true",
  "inherits": "MyKlipper 0.4 nozzle",
  "printer_technology": "FFF",
  "gcode_flavor": "klipper",
  "printable_area": ["0x0", "256x0", "256x256", "0x256"],
  "printable_height": "200",
  "nozzle_diameter": ["0.4"],
  "extruder_offset": ["0x0"],
  "use_relative_e_distances": "1",
  "retraction_length": ["0.8"],
  "retraction_speed": ["35"],
  "deretraction_speed": ["35"],
  "z_hop": ["0.4"],
  "machine_max_acceleration_x": ["60000"],
  "machine_max_acceleration_y": ["60000"],
  "machine_max_acceleration_z": ["1500"],
  "machine_max_acceleration_extruding": ["45000"],
  "machine_max_speed_x": ["950"],
  "machine_max_speed_y": ["950"],
  "layer_change_gcode": ";LAYER_CHANGE\n;Z:[layer_z]\n;HEIGHT:[layer_height]\n",
  "version": "2.0.0.0"
}
JSON
fi

P1_FILE="$DATADIR/user/default/process/0.25mm Quadrinator Interlock Islands.json"
if [ ! -f "$P1_FILE" ]; then
cat > "$P1_FILE" << 'JSON'
{
  "type": "process",
  "name": "0.25mm Quadrinator Interlock Islands",
  "from": "User",
  "instantiation": "true",
  "inherits": "0.20mm Standard @MyKlipper",
  "layer_height": "0.25",
  "initial_layer_print_height": "0.25",
  "line_width": "0.50",
  "outer_wall_line_width": "0.50",
  "inner_wall_line_width": "0.50",
  "wall_loops": "2",
  "sparse_infill_density": "10%",
  "sparse_infill_pattern": "grid",
  "enable_arc_fitting": "0",
  "quadrinator_enable": "1",
  "quadrinator_seam_mode": "interlock_islands",
  "quadrinator_seam_cx": "128",
  "quadrinator_seam_cy": "128",
  "quadrinator_stagger_delta": "1.5",
  "quadrinator_stagger_pattern": "ortho_cycle",
  "quadrinator_max_reach": "10",
  "quadrinator_seam_overlap": "0.3",
  "quadrinator_infill_seam_keepout": "0",
  "compatible_printers": ["Quadrinator 4-Quad 0.4 nozzle"],
  "version": "2.0.0.0"
}
JSON
fi

P2_FILE="$DATADIR/user/default/process/0.25mm Quadrinator Split-Fill Monolithic.json"
if [ ! -f "$P2_FILE" ]; then
cat > "$P2_FILE" << 'JSON'
{
  "type": "process",
  "name": "0.25mm Quadrinator Split-Fill Monolithic",
  "from": "User",
  "instantiation": "true",
  "inherits": "0.20mm Standard @MyKlipper",
  "layer_height": "0.25",
  "initial_layer_print_height": "0.25",
  "line_width": "0.50",
  "outer_wall_line_width": "0.50",
  "inner_wall_line_width": "0.50",
  "wall_loops": "2",
  "sparse_infill_density": "10%",
  "sparse_infill_pattern": "grid",
  "enable_arc_fitting": "0",
  "quadrinator_enable": "1",
  "quadrinator_seam_mode": "split_fill_interlock",
  "quadrinator_seam_cx": "128",
  "quadrinator_seam_cy": "128",
  "quadrinator_stagger_delta": "1.5",
  "quadrinator_stagger_pattern": "ortho_cycle",
  "quadrinator_max_reach": "10",
  "quadrinator_seam_overlap": "0.3",
  "quadrinator_infill_seam_keepout": "0",
  "compatible_printers": ["Quadrinator 4-Quad 0.4 nozzle"],
  "version": "2.0.0.0"
}
JSON
fi

F_FILE="$DATADIR/user/default/filament/Quadrinator High-Flow PLA (CHC XL).json"
if [ ! -f "$F_FILE" ]; then
cat > "$F_FILE" << 'JSON'
{
  "type": "filament",
  "name": "Quadrinator High-Flow PLA (CHC XL)",
  "from": "User",
  "instantiation": "true",
  "inherits": "Generic PLA",
  "filament_max_volumetric_speed": ["75"],
  "nozzle_temperature": ["225"],
  "nozzle_temperature_initial_layer": ["225"],
  "compatible_printers": ["Quadrinator 4-Quad 0.4 nozzle"],
  "version": "2.0.0.0"
}
JSON
fi

ARGS=()
for arg in "$@"; do
    if [[ "$arg" =~ ^[A-Za-z]:\\ ]] || [[ "$arg" =~ ^[A-Za-z]:/ ]]; then
        ARGS+=("$(wslpath -u "$arg")")
    else
        ARGS+=("$arg")
    fi
done

ORCA_BIN="${ORCA_BIN:-$HOME/quadrinator-orca/build/src/Release/orca-slicer}"
exec "$ORCA_BIN" --datadir "$DATADIR" "${ARGS[@]}"
