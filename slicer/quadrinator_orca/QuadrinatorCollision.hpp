#ifndef slic3r_QuadrinatorCollision_hpp_
#define slic3r_QuadrinatorCollision_hpp_

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace Slic3r {

class Print;
struct GCodeProcessorResult;

namespace Quadrinator {

// One time-synchronized 3D keyframe for native 4D Preview playback inside QuadSlicer.
// state: 0 = travel/dogleg/park_retreat, 1 = extrude, 2 = park_wait, 3 = z_step
struct QuadTrajPoint {
    float   t     = 0.0f;
    float   x     = 0.0f;
    float   y     = 0.0f;
    float   z     = 0.0f;
    uint8_t state = 0;
};

// Complete native C++ collision avoidance, Rev 7.1 CAD verification, and apples-to-apples
// single-nozzle speedup summary stored directly on GCodeProcessorResult.
struct QuadrinatorSimResult {
    bool        valid               = false;
    std::string verdict             = "PASS";  // "PASS" | "MARGIN_WARN" | "CRASH"
    std::string trust_badge         = "CERTIFIED COLLISION-FREE";
    std::string cad_model_name      = "Rev 7.1 Monoblock CAD";
    std::string scale_mode          = "small_speed";
    std::string strategy_title      = "High-Speed Shared Small Part";

    // Apples-to-apples timing at identical machine accels, velocity caps, and volumetric flow
    double      single_nozzle_s     = 0.0;
    double      parallel_s          = 0.0;
    double      speedup_x           = 1.0;
    double      accel_mm_s2         = 45000.0;
    double      max_vel_mm_s        = 800.0;
    double      max_vol_flow_mm3_s  = 75.0;

    // Tier-4 un-cached 3D CAD + Cantilever collision proof
    int         hard_crashes        = 0;
    int         margin_warns        = 0;
    double      safety_margin_mm    = 1.0;
    double      min_cad_clr_mm      = 99.0;
    double      min_cantilever_clr_mm = 99.0;
    double      adj_safe_sep_mm     = 5.32;
    double      diag_safe_sep_mm    = 3.45;
    double      bed_clearance_mm    = 1.37;

    // Motion & seam quality metrics
    double      zero_stop_pct       = 100.0;
    int         total_paths         = 0;
    int         park_waits          = 0;
    double      park_wait_s         = 0.0;
    int         dogleg_detours      = 0;
    int         travel_paces        = 0;
    int         feed_mods           = 0;
    double      lap_width_mm        = 3.0;
    double      median_weld_dt_s    = 0.0;
    double      quad_balance_pct    = 100.0;
    std::array<double, 4> quad_work_s = { 0.0, 0.0, 0.0, 0.0 };

    // Plate origin & seam center (plate-local -> world scene coords for multi-plate preview!)
    float       plate_origin_x      = 0.0f;
    float       plate_origin_y      = 0.0f;
    float       seam_cx             = 128.0f;
    float       seam_cy             = 128.0f;

    // Output bundle path (populated when exporting to a real user G-code path)
    std::string bundle_dir;

    // Per-layer synchronized collision-free 4-head trajectories for native 3D Preview
    std::vector<float> layer_zs;
    std::vector<float> layer_durations;
    std::vector<std::array<std::vector<QuadTrajPoint>, 4>> layer_trajs;

    void reset() { *this = QuadrinatorSimResult{}; }
};

// Run the full native C++ Rev 7.1 CAD collision-avoidance scheduler, apples-to-apples
// single-nozzle speedup benchmark, un-cached Tier-4 CAD verification, and (for non-temp
// export paths) direct 4-Klipper bundle emission (q1..q4.gcode + manifest.json).
void run_native_collision_avoidance(
    GCodeProcessorResult &result,
    const Print          &print,
    const std::string    &export_path);

} // namespace Quadrinator
} // namespace Slic3r

#endif // slic3r_QuadrinatorCollision_hpp_
