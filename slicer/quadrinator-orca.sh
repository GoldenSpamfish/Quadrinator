#!/usr/bin/env bash
set -e

export GDK_BACKEND=x11
export GALLIUM_DRIVER=d3d12
export LIBGL_ALWAYS_INDIRECT=0
export LIBGL_ALWAYS_SOFTWARE=0
export LD_LIBRARY_PATH="/usr/lib/wsl/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export WEBKIT_DISABLE_DMABUF_RENDERER=1
export SSL_CERT_FILE=/etc/ssl/certs/ca-certificates.crt
export LC_ALL=C.UTF-8

DATADIR="$HOME/.config/QuadrinatorOrca"
mkdir -p "$DATADIR/user/default/machine" "$DATADIR/user/default/process" "$DATADIR/user/default/filament"
ORCA_ROOT="${ORCA_ROOT:-$HOME/quadrinator-orca}"
if [ ! -e "$DATADIR/system" ] && [ -d "$ORCA_ROOT/resources/profiles" ]; then
    ln -s "$ORCA_ROOT/resources/profiles" "$DATADIR/system"
fi

# Pre-seed / upgrade Quadrinator 4-Quad Machine, Process (all 4 native modes), and High-Flow CPAP PLA presets
PRESET_VER="7"
VER_FILE="$DATADIR/user/default/.quadslicer_preset_ver"
REFRESH_PRESETS=0
if [ ! -f "$VER_FILE" ] || [ "$(cat "$VER_FILE" 2>/dev/null)" != "$PRESET_VER" ]; then
    REFRESH_PRESETS=1
fi

M_FILE="$DATADIR/user/default/machine/Quadrinator 4-Quad 0.4 nozzle.json"
if [ "$REFRESH_PRESETS" -eq 1 ] || [ ! -f "$M_FILE" ]; then
cat > "$M_FILE" << 'JSON'
{
  "type": "machine",
  "name": "Quadrinator 4-Quad 0.4 nozzle",
  "printer_settings_id": "Quadrinator 4-Quad 0.4 nozzle",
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
  "retraction_length": ["0.6"],
  "retraction_speed": ["65"],
  "deretraction_speed": ["65"],
  "z_hop": ["0"],
  "machine_max_acceleration_x": ["60000"],
  "machine_max_acceleration_y": ["60000"],
  "machine_max_acceleration_z": ["1500"],
  "machine_max_acceleration_e": ["15000", "15000", "15000", "15000", "15000", "15000"],
  "machine_max_acceleration_retracting": ["15000", "15000", "15000", "15000", "15000", "15000"],
  "machine_max_acceleration_extruding": ["60000"],
  "machine_max_acceleration_travel": ["60000"],
  "machine_max_speed_x": ["950"],
  "machine_max_speed_y": ["950"],
  "machine_max_speed_z": ["40", "40", "40", "40", "40", "40"],
  "machine_max_speed_e": ["120", "120", "120", "120", "120", "120"],
  "machine_max_jerk_x": ["45", "45", "45", "45", "45", "45"],
  "machine_max_jerk_y": ["45", "45", "45", "45", "45", "45"],
  "machine_max_jerk_z": ["1.5", "1.5", "1.5", "1.5", "1.5", "1.5"],
  "machine_max_jerk_e": ["15", "15", "15", "15", "15", "15"],
  "version": "2.0.0.0"
}
JSON
fi

P1_FILE="$DATADIR/user/default/process/0.25mm Quadrinator Auto (Adaptive).json"
if [ "$REFRESH_PRESETS" -eq 1 ] || [ ! -f "$P1_FILE" ]; then
cat > "$P1_FILE" << 'JSON'
{
  "type": "process",
  "name": "0.25mm Quadrinator Auto (Adaptive)",
  "from": "User",
  "instantiation": "true",
  "inherits": "0.20mm Standard @MyKlipper",
  "layer_height": "0.25",
  "initial_layer_print_height": "0.25",
  "line_width": "0.50",
  "outer_wall_line_width": "0.50",
  "inner_wall_line_width": "0.50",
  "sparse_infill_line_width": "0.50",
  "internal_solid_infill_line_width": "0.50",
  "top_surface_line_width": "0.50",
  "initial_layer_line_width": "0.50",
  "wall_loops": "2",
  "top_shell_layers": "3",
  "bottom_shell_layers": "3",
  "top_shell_thickness": "0",
  "bottom_shell_thickness": "0",
  "ensure_vertical_shell_thickness": "none",
  "brim_type": "no_brim",
  "sparse_infill_density": "10%",
  "sparse_infill_pattern": "rectilinear",
  "resolution": "0.03",
  "enable_arc_fitting": "0",
  "outer_wall_speed": ["580", "580", "580"],
  "inner_wall_speed": ["780", "780", "780"],
  "sparse_infill_speed": ["900", "900", "900"],
  "internal_solid_infill_speed": ["800", "800", "800"],
  "top_surface_speed": ["520", "520", "520"],
  "gap_infill_speed": ["600", "600", "600"],
  "support_speed": ["680", "680", "680"],
  "support_interface_speed": ["400", "400", "400"],
  "bridge_speed": ["260", "260", "260"],
  "overhang_1_4_speed": ["0", "0", "0"],
  "overhang_2_4_speed": ["380", "380", "380"],
  "overhang_3_4_speed": ["280", "280", "280"],
  "overhang_4_4_speed": ["220", "220", "220"],
  "initial_layer_speed": ["240", "240", "240"],
  "initial_layer_infill_speed": ["360", "360", "360"],
  "travel_speed": ["1100", "1100", "1100"],
  "default_acceleration": ["45000", "45000", "45000"],
  "outer_wall_acceleration": ["35000", "35000", "35000"],
  "inner_wall_acceleration": ["45000", "45000", "45000"],
  "top_surface_acceleration": ["30000", "30000", "30000"],
  "travel_acceleration": ["60000", "60000", "60000"],
  "initial_layer_acceleration": ["15000", "15000", "15000"],
  "default_jerk": ["24", "24", "24"],
  "outer_wall_jerk": ["18", "18", "18"],
  "inner_wall_jerk": ["24", "24", "24"],
  "infill_jerk": ["30", "30", "30"],
  "top_surface_jerk": ["18", "18", "18"],
  "travel_jerk": ["32", "32", "32"],
  "accel_to_decel_enable": "0",
  "quadrinator_enable": "1",
  "quadrinator_seam_mode": "interlock_islands",
  "quadrinator_scale_mode": "auto",
  "quadrinator_seam_cx": "128",
  "quadrinator_seam_cy": "128",
  "quadrinator_stagger_delta": "1.5",
  "quadrinator_stagger_pattern": "ortho_cycle",
  "quadrinator_max_reach": "10",
  "quadrinator_seam_overlap": "0.3",
  "quadrinator_infill_seam_keepout": "0",
  "compatible_printers": [],
  "compatible_printers_condition": "",
  "version": "2.0.0.0"
}
JSON
fi

P1S_FILE="$DATADIR/user/default/process/0.25mm Quadrinator Small SpeedBoat (Shared).json"
if [ "$REFRESH_PRESETS" -eq 1 ] || [ ! -f "$P1S_FILE" ]; then
cat > "$P1S_FILE" << 'JSON'
{
  "type": "process",
  "name": "0.25mm Quadrinator Small SpeedBoat (Shared)",
  "from": "User",
  "instantiation": "true",
  "inherits": "0.20mm Standard @MyKlipper",
  "layer_height": "0.25",
  "initial_layer_print_height": "0.25",
  "line_width": "0.50",
  "outer_wall_line_width": "0.50",
  "inner_wall_line_width": "0.50",
  "sparse_infill_line_width": "0.50",
  "internal_solid_infill_line_width": "0.50",
  "top_surface_line_width": "0.50",
  "initial_layer_line_width": "0.50",
  "wall_loops": "2",
  "top_shell_layers": "3",
  "bottom_shell_layers": "3",
  "top_shell_thickness": "0",
  "bottom_shell_thickness": "0",
  "ensure_vertical_shell_thickness": "none",
  "brim_type": "no_brim",
  "sparse_infill_density": "10%",
  "sparse_infill_pattern": "rectilinear",
  "resolution": "0.03",
  "enable_arc_fitting": "0",
  "outer_wall_speed": ["750", "750", "750"],
  "inner_wall_speed": ["900", "900", "900"],
  "sparse_infill_speed": ["950", "950", "950"],
  "internal_solid_infill_speed": ["900", "900", "900"],
  "top_surface_speed": ["680", "680", "680"],
  "gap_infill_speed": ["750", "750", "750"],
  "support_speed": ["800", "800", "800"],
  "support_interface_speed": ["480", "480", "480"],
  "bridge_speed": ["380", "380", "380"],
  "enable_overhang_speed": ["0", "0", "0"],
  "initial_layer_speed": ["360", "360", "360"],
  "initial_layer_infill_speed": ["520", "520", "520"],
  "travel_speed": ["1250", "1250", "1250"],
  "default_acceleration": ["60000", "60000", "60000"],
  "outer_wall_acceleration": ["50000", "50000", "50000"],
  "inner_wall_acceleration": ["60000", "60000", "60000"],
  "top_surface_acceleration": ["45000", "45000", "45000"],
  "travel_acceleration": ["60000", "60000", "60000"],
  "initial_layer_acceleration": ["25000", "25000", "25000"],
  "default_jerk": ["40", "40", "40"],
  "outer_wall_jerk": ["35", "35", "35"],
  "inner_wall_jerk": ["40", "40", "40"],
  "infill_jerk": ["45", "45", "45"],
  "top_surface_jerk": ["35", "35", "35"],
  "travel_jerk": ["45", "45", "45"],
  "accel_to_decel_enable": "0",
  "quadrinator_enable": "1",
  "quadrinator_seam_mode": "split_fill_interlock",
  "quadrinator_scale_mode": "small_speed",
  "quadrinator_seam_cx": "128",
  "quadrinator_seam_cy": "128",
  "quadrinator_stagger_delta": "1.5",
  "quadrinator_stagger_pattern": "ortho_cycle",
  "quadrinator_max_reach": "10",
  "quadrinator_seam_overlap": "0.3",
  "quadrinator_infill_seam_keepout": "0",
  "compatible_printers": [],
  "compatible_printers_condition": "",
  "version": "2.0.0.0"
}
JSON
fi

P3_FILE="$DATADIR/user/default/process/0.20mm Quadrinator Large Tough Lap-Joint.json"
if [ "$REFRESH_PRESETS" -eq 1 ] || [ ! -f "$P3_FILE" ]; then
cat > "$P3_FILE" << 'JSON'
{
  "type": "process",
  "name": "0.20mm Quadrinator Large Tough Lap-Joint",
  "from": "User",
  "instantiation": "true",
  "inherits": "0.20mm Standard @MyKlipper",
  "layer_height": "0.20",
  "initial_layer_print_height": "0.20",
  "line_width": "0.45",
  "outer_wall_line_width": "0.45",
  "inner_wall_line_width": "0.45",
  "wall_loops": "3",
  "sparse_infill_density": "20%",
  "sparse_infill_pattern": "gyroid",
  "enable_arc_fitting": "0",
  "outer_wall_speed": ["340", "340", "340"],
  "inner_wall_speed": ["520", "520", "520"],
  "sparse_infill_speed": ["650", "650", "650"],
  "internal_solid_infill_speed": ["550", "550", "550"],
  "top_surface_speed": ["320", "320", "320"],
  "support_speed": ["480", "480", "480"],
  "initial_layer_speed": ["160", "160", "160"],
  "initial_layer_infill_speed": ["240", "240", "240"],
  "travel_speed": ["950", "950", "950"],
  "default_acceleration": ["32000", "32000", "32000"],
  "outer_wall_acceleration": ["20000", "20000", "20000"],
  "inner_wall_acceleration": ["32000", "32000", "32000"],
  "travel_acceleration": ["50000", "50000", "50000"],
  "default_jerk": ["20", "20", "20"],
  "outer_wall_jerk": ["15", "15", "15"],
  "inner_wall_jerk": ["20", "20", "20"],
  "infill_jerk": ["25", "25", "25"],
  "travel_jerk": ["28", "28", "28"],
  "accel_to_decel_enable": "0",
  "quadrinator_enable": "1",
  "quadrinator_seam_mode": "interlock_islands",
  "quadrinator_scale_mode": "large_deterministic",
  "quadrinator_seam_cx": "128",
  "quadrinator_seam_cy": "128",
  "quadrinator_stagger_delta": "3.5",
  "quadrinator_stagger_pattern": "ortho_cycle",
  "quadrinator_max_reach": "10",
  "quadrinator_seam_overlap": "0.35",
  "quadrinator_infill_seam_keepout": "0",
  "compatible_printers": [],
  "compatible_printers_condition": "",
  "version": "2.0.0.0"
}
JSON
fi

P2_FILE="$DATADIR/user/default/process/0.25mm Quadrinator Split-Fill Monolithic.json"
if [ "$REFRESH_PRESETS" -eq 1 ] || [ ! -f "$P2_FILE" ]; then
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
  "top_shell_layers": "3",
  "bottom_shell_layers": "3",
  "sparse_infill_density": "10%",
  "sparse_infill_pattern": "rectilinear",
  "resolution": "0.03",
  "enable_arc_fitting": "0",
  "outer_wall_speed": ["580", "580", "580"],
  "inner_wall_speed": ["760", "760", "760"],
  "sparse_infill_speed": ["880", "880", "880"],
  "internal_solid_infill_speed": ["780", "780", "780"],
  "top_surface_speed": ["520", "520", "520"],
  "support_speed": ["650", "650", "650"],
  "travel_speed": ["1100", "1100", "1100"],
  "default_acceleration": ["48000", "48000", "48000"],
  "outer_wall_acceleration": ["36000", "36000", "36000"],
  "inner_wall_acceleration": ["48000", "48000", "48000"],
  "travel_acceleration": ["60000", "60000", "60000"],
  "default_jerk": ["30", "30", "30"],
  "outer_wall_jerk": ["24", "24", "24"],
  "inner_wall_jerk": ["30", "30", "30"],
  "infill_jerk": ["36", "36", "36"],
  "travel_jerk": ["40", "40", "40"],
  "accel_to_decel_enable": "0",
  "quadrinator_enable": "1",
  "quadrinator_seam_mode": "split_fill_interlock",
  "quadrinator_scale_mode": "small_speed",
  "quadrinator_seam_cx": "128",
  "quadrinator_seam_cy": "128",
  "quadrinator_stagger_delta": "1.5",
  "quadrinator_stagger_pattern": "ortho_cycle",
  "quadrinator_max_reach": "10",
  "quadrinator_seam_overlap": "0.3",
  "quadrinator_infill_seam_keepout": "0",
  "compatible_printers": [],
  "compatible_printers_condition": "",
  "version": "2.0.0.0"
}
JSON
fi

F_FILE="$DATADIR/user/default/filament/Quadrinator High-Flow PLA (CHC XL).json"
if [ "$REFRESH_PRESETS" -eq 1 ] || [ ! -f "$F_FILE" ]; then
cat > "$F_FILE" << 'JSON'
{
  "type": "filament",
  "name": "Quadrinator High-Flow PLA (CHC XL)",
  "from": "User",
  "instantiation": "true",
  "inherits": "Generic PLA",
  "filament_max_volumetric_speed": ["90", "90", "90", "90", "90", "90"],
  "nozzle_temperature": ["240"],
  "nozzle_temperature_initial_layer": ["240"],
  "slow_down_for_layer_cooling": ["1"],
  "slow_down_layer_time": ["0.4"],
  "slow_down_min_speed": ["120"],
  "fan_min_speed": ["100"],
  "fan_max_speed": ["100"],
  "overhang_fan_speed": ["100"],
  "compatible_printers": [],
  "compatible_printers_condition": "",
  "version": "2.0.0.0"
}
JSON
fi

if [ "$REFRESH_PRESETS" -eq 1 ]; then
    echo "$PRESET_VER" > "$VER_FILE"
fi

# Enforce quiet UX defaults in OrcaSlicer.conf (suppress Daily Tips, splash screen, import-rename dialogs, login nag, etc.)
CONF_FILE="$DATADIR/OrcaSlicer.conf"
if [ -f "$CONF_FILE" ] && command -v python3 >/dev/null 2>&1; then
python3 - "$CONF_FILE" << 'PYEOF' 2>/dev/null || true
import json, sys
p = sys.argv[1]
d = json.load(open(p))
app = d.setdefault("app", {})
quiet = {
    "show_daily_tips": False,
    "show_hints": False,
    "show_fila_switch_tips": False,
    "show_preview_slow_render_hint": False,
    "show_shared_profiles_notification": False,
    "show_splash_screen": False,
    "hide_login_side_panel": True,
    "import_names_3mf_show_dialog": False,
    "import_names_amf_show_dialog": False,
    "import_names_cleanup_show_dialog": False,
    "enable_primitive_size_dialog": False,
    "pop_up_filament_map_dialog": False,
    "preset_bundle_auto_update": False,
    "project_load_behaviour": "load_all",
}
changed = False
for k, v in quiet.items():
    if app.get(k) != v:
        app[k] = v
        changed = True
if changed:
    with open(p, "w") as f:
        json.dump(d, f, indent=4)
PYEOF
fi

ARGS=()
IS_CLI_ONLY=0
HAS_MCP_FLAG=0
for arg in "$@"; do
    case "$arg" in
        --slice|--slice=*|--help|-h|--version|--mcp-stdio|--export-*) IS_CLI_ONLY=1 ;;
        --mcp|--mcp-port|--mcp-port=*) HAS_MCP_FLAG=1 ;;
    esac
    if [[ "$arg" =~ ^[A-Za-z]:\\ ]] || [[ "$arg" =~ ^[A-Za-z]:/ ]]; then
        ARGS+=("$(wslpath -u "$arg")")
    else
        ARGS+=("$arg")
    fi
done

# Auto-enable live side-by-side MCP server (127.0.0.1:13619) whenever launching interactive GUI
if [ "$IS_CLI_ONLY" -eq 0 ] && [ "$HAS_MCP_FLAG" -eq 0 ]; then
    ARGS=("--mcp" "${ARGS[@]}")
fi

ORCA_BIN="${ORCA_BIN:-$HOME/quadrinator-orca/build/src/Release/orca-slicer}"
exec "$ORCA_BIN" --datadir "$DATADIR" "${ARGS[@]}"
