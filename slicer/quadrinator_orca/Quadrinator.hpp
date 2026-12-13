#ifndef slic3r_Quadrinator_hpp_
#define slic3r_Quadrinator_hpp_

#include <array>
#include <cstdint>
#include <utility>
#include <vector>

#include "ExPolygon.hpp"
#include "ExtrusionEntity.hpp"
#include "ExtrusionEntityCollection.hpp"
#include "Point.hpp"
#include "PrintConfig.hpp"
#include "SurfaceCollection.hpp"

namespace Slic3r {

class Layer;
class PrintObject;

namespace Quadrinator {

struct LayerSplitPlane {
    // Bed-frame coordinates (mm)
    double bed_cx_mm      = 128.0;
    double bed_cy_mm      = 128.0;
    double dx_mm          = 0.0;
    double dy_mm          = 0.0;
    double bed_x_split_mm = 128.0;
    double bed_y_split_mm = 128.0;

    // Object-local scaled integer coordinates (coord_t, 1e-6 mm)
    coord_t obj_cx            = 0;
    coord_t obj_cy            = 0;
    coord_t obj_x_split       = 0;
    coord_t obj_y_split       = 0;
    coord_t obj_max_reach     = 0;
    coord_t obj_overlap       = 0;
    coord_t obj_infill_keepout = 0;
    size_t  layer_id          = 0;
};

// Human-readable enum name for G-code metadata comments.
const char* seam_mode_name(QuadrinatorSeamMode mode);

// Deterministic, thread-safe per-layer split plane computation (bed + object-local coords).
LayerSplitPlane compute_layer_split(const Layer &layer);

// Classify a single object-local point into quadrant Q1..Q4 relative to (obj_x_split, obj_y_split).
// Q1: x>=xs, y>=ys (NE) | Q2: x<xs, y>=ys (NW) | Q3: x<xs, y<ys (SW) | Q4: x>=xs, y<ys (SE)
uint8_t classify_point(const Point &pt, const LayerSplitPlane &sp);

// Compute max hardware intrusion (scaled coord_t) of `bbox` past nominal (obj_cx, obj_cy) if printed by `q`.
coord_t bbox_intrusion(const BoundingBox &bbox, uint8_t q, const LayerSplitPlane &sp);

// Choose best hardware-legal quadrant owner (1..4) for a region with `bbox`, or 0 if none fits within `reach_lim`.
uint8_t choose_legal_owner(const BoundingBox &bbox, const LayerSplitPlane &sp, coord_t reach_lim, size_t salt = 0);

// Recursively stamp `quad_owner = q` onto an ExtrusionEntity and all its children.
void tag_entity_recursive(ExtrusionEntity *ee, uint8_t q);

// Mode 1 (`qsmInterlockIslands`): Partition a LayerRegion's 2D SurfaceCollection into 4 brick-wall
// Clipper2 quadrant SurfaceCollections BEFORE PerimeterGenerator runs (zero cut walls, intact chimneys & bridges!).
std::array<SurfaceCollection, 4> split_surfaces_into_quads(
    const Layer             &layer,
    const SurfaceCollection &slices);

// Mode 2 (`qsmSplitFillInterlock`): Tag/split generated perimeters & thin_fills cleanly across the
// staggered seam while keeping small loops whole inside `max_reach` and absorbing tiny <= 7.5 mm dips.
void split_and_tag_perimeters(
    const Layer               &layer,
    ExtrusionEntityCollection &perimeters,
    ExtrusionEntityCollection &thin_fills);

// Both modes (`Layer::make_fills`): Partition a fill ExPolygon into `(quad_owner, ExPolygon)` pieces
// BEFORE Fill::fill_surface_extrusion runs — protecting bridges intact/rib-anchored and keeping
// sparse/solid infill turnarounds cleanly bounded to each quadrant!
std::vector<std::pair<uint8_t, ExPolygon>> split_fill_expolygon(
    const Layer     &layer,
    const Surface   &surface_meta,
    const ExPolygon &expoly,
    size_t           idx_salt = 0);

} // namespace Quadrinator
} // namespace Slic3r

#endif // slic3r_Quadrinator_hpp_
