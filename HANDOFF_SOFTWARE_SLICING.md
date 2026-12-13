# Quadrinator — Software, Slicing & Tier-2 OrcaSlicer Fork Handoff

> **Concise state transfer for the next agent / new workstation.** Read this alongside [PROJECT_STATE.md](PROJECT_STATE.md) and [system.yaml](system.yaml).

---

## 1. What Has Been Built & Verified

### A. Tier-2 Native Quad-Native OrcaSlicer C++ Fork (`slicer/quadrinator_orca/`)
Instead of post-processing single-nozzle G-code alone, we forked OrcaSlicer (`libslic3r` + `libslic3r_gui`) cleanly via an idempotent source + patch system so it builds on any WSL2/Linux machine without checking 200 MB binaries into Git:
- **Core C++ Engine:** [slicer/quadrinator_orca/Quadrinator.hpp](slicer/quadrinator_orca/Quadrinator.hpp), [slicer/quadrinator_orca/Quadrinator.cpp](slicer/quadrinator_orca/Quadrinator.cpp), [slicer/quadrinator_orca/apply_quadrinator_patch.py](slicer/quadrinator_orca/apply_quadrinator_patch.py).
- **9 Native Config Options** (CLI `--load-settings`, `.3mf` project files, AND native GUI **`Process → Quality → Quadrinator 4-Quad`**):
  - `quadrinator_enable`, `quadrinator_seam_mode` (`interlock_islands` | `split_fill_interlock`), `quadrinator_seam_cx/cy`, `quadrinator_stagger_delta`, `quadrinator_stagger_pattern` (`ortho_cycle` | `even_odd` | `quad_cycle`), `quadrinator_max_reach`, `quadrinator_seam_overlap`, `quadrinator_infill_seam_keepout`.
- **Two Native Clipper2 Polygon Slicing Modes:**
  1. **`interlock_islands` (default):** Partitions `LayerRegion::slices` into 4 staggered brick-wall Clipper2 quadrant islands *before* `PerimeterGenerator` runs (leaving `Layer::lslices` unbroken so top/bottom skin & bridge detection stay 100% intact) → **0 cut walls**, 100% closed wall loops, intact chimneys/small islands `<= max_reach`, and protected bridges.
  2. **`split_fill_interlock`:** Monolithic outer shell + Clipper2 quad-bounded fills (`Fill/Fill.cpp`) before `Fill::fill_surface_extrusion` + perimeter splitting.
- **Native G-code Metadata & 3D Preview Visualization:**
  - `GCode.cpp` emits `;QUAD_SPLIT X=... Y=... DX=... DY=... MODE=... REACH=...` per layer and `;QUAD_OWNER Q1..Q4` / `Q0` per path (with `ExtrusionPath` copy/move ctor preservation and `extruder_offset` compensation).
  - `GCodeProcessor` + `LibVGCodeWrapper` + `GCodeViewer` parse `;QUAD_OWNER` directly into **vivid Q1–Q4 colored paths** (`#F26C1D` Orange, `#2EC4B6` Teal, `#E6B800` Amber, `#A78BFA` Violet) in OrcaSlicer's native **Filament (`ColorPrint`)** view with `Q1..Q4` legend rows, per-quadrant filament usage, AND **4 simultaneous 30° tilted toolheads** animating in parallel on exact Z-layers as you scrub the preview slider!
- **Hardware GPU Acceleration on WSL2:** [slicer/quadrinator-orca.sh](slicer/quadrinator-orca.sh) explicitly sets `GALLIUM_DRIVER=d3d12`, `LD_LIBRARY_PATH=/usr/lib/wsl/lib`, and `LIBGL_ALWAYS_INDIRECT=0` so Mesa uses the host Windows GPU (D3D12 OpenGL 4.6) instead of falling back to slow CPU `llvmpipe`.
- **Verified Benchmarks (3DBenchy & Raw CAD STL):**
  - 3DBenchy `interlock_islands`: **`1.89 s`** slice, `192/192` layers tagged, **`0` seam cuts**, **`0` reach violations** (`max_intr 8.1–8.6 mm <= 10 mm`), `0.0000 mm` E error, `48v_60k` Async 3D CAD Proof **`PASS` (`0` crashes, `1.57 mm` min clr, `95.55%` zero-stop, `02:29.3`)**.
  - 3DBenchy `split_fill_interlock`: **`1.81 s`** slice, **`0` reach violations** (`7.9–9.4 mm`), **`PASS` (`0` crashes, `1.53 mm` min clr, `02:18.8`)**.
  - Raw CAD `.stl` (`TH_PACF_Saddle.stl`): **`0.99 s`** slice, `228/228` layers, **`0` reach violations**.

### B. Python Post-Processor, 3D CAD Collision Scheduler & Studio Web App (`sim/`)
- **[sim/quad_splitter.py](sim/quad_splitter.py):** `;TYPE:`-aware G-code splitter + native `;QUAD_OWNER`/`QUAD_SPLIT` fast pass-through (zero heuristic re-splitting on Quadrinator-Orca files), staggered `ortho-cycle`/`even-odd`/`quad-cycle` brick-wall seams, scarf flow-fade (100% E conserved), 3-tier bridge reach engine (Tier-0 whole strand, Tier-1 `L-1` rib-anchored, Tier-2 sinusoidal wave-pier or zero-support midair-stitch), `--single-nozzle-sim` (physically printed & verified on user's Bambu P1S!), and `--quad-bundle` (4 Klipper files + `manifest.json`).
- **[sim/toolhead_cad.py](sim/toolhead_cad.py):** Exact 3D Z-slab SAT broad+narrow collider using Mechanical's actual Rev 4.0 toolhead export (`30°` Volcano + Dual-Web PPA-CF saddle + CPAP duct + 2510 fan + 2-piece crossing: `adj_safe_sep = 3.95 mm`, `diag_safe_sep = 2.09 mm`, `bed_clearance = +1.07 mm`).
- **[sim/collision_scheduler.py](sim/collision_scheduler.py):** 4-Tier Zero-Ooze 3D CAD Collision Avoidance Path Scheduler + Klipper junction-deviation/trapezoidal physics + independent Corner-Z multi-layer Async Z pipelining + exact O(1) neighbor-vertex crossing check + un-capped Tier-4 un-cached SAT proof + corner-preserving (`<= 0.15 mm`, `>10°` turn) 4D trajectory packing (`0` crashes, `0` ooze stops, `0` warnings across `107,767` `10 ms` frames on `3×` Benchy Auto-Center!).
- **[sim/orca_bridge.py](sim/orca_bridge.py) & [sim/quad_viz.py](sim/quad_viz.py):** Live local WebGL 3D + 2D Studio (`http://127.0.0.1:8765/`) supporting direct `.stl`/`.obj`/`.step`/`.3mf`/`.gcode` drop-in slicing, one-click `Process & Simulate`, multi-stage `0–100%` progress bar, and P1S/4-Quad export.
- **[sim/test_quad_splitter.py](sim/test_quad_splitter.py) & [sim/stress_test_edge_cases.py](sim/stress_test_edge_cases.py):** `25/25` unit tests PASS (`~8 s`) + `14/14` edge-case stress tests PASS.

---

## 2. Key Engineering Findings & User Decisions (Do Not Re-Litigate)
1. **P1S Physical Seam Validation Passed:** The user already printed a 4-quadrant split 3DBenchy on their Bambu P1S via `--single-nozzle-sim` and confirmed *"the print on the P1S turned out great!"*
2. **48V XY Stepper Upgrade Approved:** Physics & scale study proved `48V` (`45k–60k mm/s²`, `800–950 mm/s`) cuts collision avoidance tax & brings `#SpeedBoatRace` 3DBenchy into the `2:00–2:20` regime (`6.2×` vs P1S on `4×` Benchy, `10.1–12.0×` vs P1S on full-bed `220×220 mm` parts where CHC XL hits `64–75 mm³/s/head`). Mechanical & Electrical already updated Rev 5.0 to `LRS-350-48` + `4× Dual-TMC5160` (`48V` XY).
3. **Desktop Quadrinator-Orca is Primary UI:** User prefers launching Desktop **Quadrinator-Orca** directly over the web UI (`quad_viz.py` remains valuable for detailed 4D collision physics audits & P1S simulation export).
4. **Windows Python Note:** Always run Python tools on **64-bit Python** (not 32-bit `py`, which caps RAM at `2 GB` on `3×`/`4×` Benchys). Keep WSL2 C++ builds on native ext4 (`~/quadrinator-orca`), NEVER on `/mnt/c/`, and cap rebuilds at `-j 16` to keep desktop responsive.

---

## 3. Setting Up on the New Computer (Exact Steps)
1. **Clone repo:**
   ```powershell
   git clone https://github.com/GoldenSpamfish/Quadrinator.git
   cd Quadrinator
   ```
2. **Install Python 64-bit (3.11+ / `uv`):** No third-party packages are required for `sim/` (100% Python stdlib!). Verify:
   ```powershell
   python sim/test_quad_splitter.py
   ```
3. **Build & Install Tier-2 Native Quadrinator-Orca C++ in WSL2 (`Ubuntu-24.04`):**
   ```powershell
   wsl -d Ubuntu-24.04 -- bash -c "bash /mnt/c/<PATH_TO_REPO>/slicer/quadrinator_orca/build_on_wsl.sh"
   .\slicer\install_desktop_shortcuts.ps1
   ```
   *(First cold build takes ~12–18 min; afterwards `ccache` makes incremental C++ rebuilds ~20–40 s. Uses `GALLIUM_DRIVER=d3d12` + `/usr/lib/wsl/lib` for hardware GPU rendering!)*
4. **Launch Desktop Quadrinator-Orca:** Press `Win` → type **`Quadrinator-Orca`** → Enter (or double-click `Quadrinator-Orca.lnk`). Select Printer **`Quadrinator 4-Quad 0.4 nozzle`** + Process **`0.25mm Quadrinator Interlock Islands`**.

---

## 4. Recommended Next Milestones for Next Agent
1. **OrcaSlicer Post-Processing Export Hook:** Add a one-click post-process script inside Desktop Quadrinator-Orca (`post_process` option calling `quad_splitter.py --avoid-collisions --quad-bundle` / `--single-nozzle-sim`) so clicking **Export G-code** in Desktop Orca directly emits collision-verified 4-Klipper or P1S-test G-code.
2. **Real Rev 5.0 Toolhead STL in Both Orca & Studio:** Export Mechanical's Rev 5.0 production toolhead (`01_cpap_nozzle_duct` + `01_toolhead_saddle_pacf` + `00_ref_chc_xl`) and load it as the 3D marker mesh inside Desktop Orca's `GCodeViewer` AND `sim/toolhead_cad.py`.
3. **True Collision-Avoided Parallel Playback Inside Desktop Orca:** Currently Desktop Orca's 4 toolheads animate in proportional lockstep (`frac 0..1` per layer) for instant preview; optionally import `collision_scheduler.py` timestamps (`;QUAD_T0=...`) so Desktop Orca's horizontal slider plays back the exact zero-ooze avoided timeline.
4. **4-Instance Klipper Coordinator Daemon (`firmware/`):** Build the Raspberry Pi 4B Linux Unix-socket coordinator syncing `klipper-q1..q4` on `;SYNC_LAYER`, `;ASYNC_CORNER_Z`, and `;CAD_PARK_WAIT`, plus ADS1220 load-cell nozzle-tip auto-calibration (`±0.05 mm` X/Y/Z alignment across Q1–Q4).
5. **Physical P1S / H2D Verification Print of `interlock_islands`:** Export `reports/quadrinator_orca_test/benchy_native_interlock_islands.gcode` via `--single-nozzle-sim` and print on P1S/H2D to physically verify zero cut walls + brick-wall seam strength!
