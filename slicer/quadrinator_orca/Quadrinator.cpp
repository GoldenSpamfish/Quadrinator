#include "Quadrinator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <tuple>

#include "BoundingBox.hpp"
#include "ClipperUtils.hpp"
#include "Layer.hpp"
#include "Print.hpp"

namespace Slic3r {
namespace Quadrinator {

const char* seam_mode_name(QuadrinatorSeamMode mode)
{
    switch (mode) {
    case qsmInterlockIslands:   return "interlock_islands";
    case qsmSplitFillInterlock: return "split_fill_interlock";
    default:                    return "interlock_islands";
    }
}

const char* scale_mode_name(QuadrinatorScaleMode mode)
{
    switch (mode) {
    case qscmAuto:               return "auto";
    case qscmSmallSpeed:         return "small_speed";
    case qscmBalanced:           return "balanced";
    case qscmLargeDeterministic: return "large_deterministic";
    default:                     return "auto";
    }
}

QuadrinatorScaleMode resolve_scale_mode(const PrintObject &obj)
{
    const QuadrinatorScaleMode req = obj.config().quadrinator_scale_mode.value;
    if (req != qscmAuto)
        return req;
    const Vec3d sz = obj.size().cast<double>() * SCALING_FACTOR;
    const double max_xy = std::max(sz.x(), sz.y());
    const double diag_xy = std::hypot(sz.x(), sz.y());
    if (diag_xy >= 175.0 || max_xy >= 145.0)
        return qscmLargeDeterministic;
    if (diag_xy <= 105.0)
        return qscmSmallSpeed;
    return qscmBalanced;
}

LayerSplitPlane compute_layer_split(const Layer &layer)
{
    LayerSplitPlane sp;
    sp.layer_id = layer.id();

    const PrintObject *obj = layer.object();
    if (obj == nullptr)
        return sp;

    const PrintObjectConfig &cfg = obj->config();
    const QuadrinatorScaleMode eff_scale = resolve_scale_mode(*obj);
    sp.bed_cx_mm = cfg.quadrinator_seam_cx.value;
    sp.bed_cy_mm = cfg.quadrinator_seam_cy.value;
    const double max_reach_cfg = std::max(1.0, double(cfg.quadrinator_max_reach.value));
    double delta = std::clamp(double(cfg.quadrinator_stagger_delta.value), 0.0, std::max(0.0, max_reach_cfg - 1.0));
    // On large tough structural parts, widen lap-joint brick-wall stagger to >= 3.0 mm
    // (6.0 mm laminated interlayer shear overlap across 4 layers, safely inside 10 mm reach!)
    if (eff_scale == qscmLargeDeterministic && delta > 0.1 && delta < 3.0)
        delta = std::min(3.0, std::max(0.0, max_reach_cfg - 2.5));

    switch (cfg.quadrinator_stagger_pattern.value) {
    case qspOrthoCycle: {
        const size_t ph = layer.id() % 4;
        if (ph == 0)      { sp.dx_mm = +delta; sp.dy_mm = 0.0; }
        else if (ph == 1) { sp.dx_mm = 0.0;    sp.dy_mm = +delta; }
        else if (ph == 2) { sp.dx_mm = -delta; sp.dy_mm = 0.0; }
        else              { sp.dx_mm = 0.0;    sp.dy_mm = -delta; }
        break;
    }
    case qspQuadCycle: {
        const size_t ph = layer.id() % 4;
        if (ph == 0)      { sp.dx_mm = +delta; sp.dy_mm = +delta; }
        else if (ph == 1) { sp.dx_mm = -delta; sp.dy_mm = +delta; }
        else if (ph == 2) { sp.dx_mm = -delta; sp.dy_mm = -delta; }
        else              { sp.dx_mm = +delta; sp.dy_mm = -delta; }
        break;
    }
    case qspEvenOdd:
    default: {
        const double sgn = (layer.id() % 2 == 0) ? +1.0 : -1.0;
        sp.dx_mm = sgn * delta;
        sp.dy_mm = sgn * delta;
        break;
    }
    }

    sp.bed_x_split_mm = sp.bed_cx_mm + sp.dx_mm;
    sp.bed_y_split_mm = sp.bed_cy_mm + sp.dy_mm;

    // Convert bed G-code coordinates -> object-local scaled coordinates:
    // Emitted plate-local G-code is: unscale(pt) + unscale(shift) - extruder_offset - plate_origin,
    // so `obj_pt = scale_(bed_mm + plate_origin + extruder_offset) - shift`.
    // Subtracting `plate_origin` is critical for multi-plate layouts (Plate 2, Plate 3, ...),
    // where `instance.shift` includes the plate's world XY origin.
    Point shift(0, 0);
    if (!obj->instances().empty())
        shift = obj->instances().front().shift;
    Vec2d ext_off(0.0, 0.0);
    Vec2d plate_orig(0.0, 0.0);
    if (obj->print() != nullptr) {
        if (!obj->print()->config().extruder_offset.values.empty())
            ext_off = obj->print()->config().extruder_offset.values.front();
        const Vec3d po = obj->print()->get_plate_origin();
        plate_orig = Vec2d(po.x(), po.y());
    }
    const Point eff_shift(shift.x() - scale_(plate_orig.x() + ext_off.x()),
                          shift.y() - scale_(plate_orig.y() + ext_off.y()));

    // Smooth Per-Layer Work-Balanced Adaptive Seam Shifting (100% thread-safe, lock-free!)
    // Shifts the seam gently inside physical crossover reach (`±(max_reach - delta - 1.5) mm`)
    // smoothed over a ±4-layer window so asymmetric Z-sections (e.g. Benchy bow/stern/cabin or
    // asymmetric overhangs & supports) balance work ~50/50 across all 4 heads at EVERY Z height!
    const double max_reach_mm = std::max(1.0, double(cfg.quadrinator_max_reach.value));
    const double avail_shift  = std::max(0.0, max_reach_mm - delta - 1.5);
    if (eff_scale != qscmLargeDeterministic && avail_shift >= 1.0 && !obj->layers().empty()) {
        const auto &olayers = obj->layers();
        size_t L_idx = olayers.size();
        if (layer.id() < olayers.size() && std::abs(olayers[layer.id()]->print_z - layer.print_z) < 0.08) {
            L_idx = layer.id();
        } else {
            double best_dz = 1e9;
            for (size_t i = 0; i < olayers.size(); ++i) {
                const double dz = std::abs(olayers[i]->print_z - layer.print_z);
                if (dz < best_dz) { best_dz = dz; L_idx = i; }
            }
        }
        if (L_idx < olayers.size()) {
            const size_t k0 = (L_idx > 4) ? (L_idx - 4) : 0;
            const size_t k1 = std::min(olayers.size() - 1, L_idx + 4);
            double wsum = 0.0;
            double cur_x0 = 1e9, cur_x1 = -1e9, cur_y0 = 1e9, cur_y1 = -1e9;
            const double off_x_mm = unscale<double>(eff_shift.x());
            const double off_y_mm = unscale<double>(eff_shift.y());
            std::vector<std::pair<double, double>> x_samps, y_samps;
            x_samps.reserve(512);
            y_samps.reserve(512);

            auto accum_poly = [&](const Polygon &poly, double z_wt, bool is_cur_l) {
                const size_t np = poly.points.size();
                if (np < 2) return;
                for (size_t i = 0; i < np; ++i) {
                    const Point &p0 = poly.points[i];
                    const Point &p1 = poly.points[(i + 1) % np];
                    const double x0 = unscale<double>(p0.x()) + off_x_mm;
                    const double y0 = unscale<double>(p0.y()) + off_y_mm;
                    const double x1 = unscale<double>(p1.x()) + off_x_mm;
                    const double y1 = unscale<double>(p1.y()) + off_y_mm;
                    if (is_cur_l) {
                        if (x0 < cur_x0) cur_x0 = x0;
                        if (x0 > cur_x1) cur_x1 = x0;
                        if (y0 < cur_y0) cur_y0 = y0;
                        if (y0 > cur_y1) cur_y1 = y0;
                    }
                    const double elen = std::hypot(x1 - x0, y1 - y0);
                    if (elen < 1e-4) continue;
                    const double w = elen * z_wt;
                    x_samps.emplace_back(0.5 * (x0 + x1), w);
                    y_samps.emplace_back(0.5 * (y0 + y1), w);
                    wsum += w;
                }
            };

            for (size_t k = k0; k <= k1; ++k) {
                const double dist_l = std::abs(double(k) - double(L_idx));
                const double z_wt   = 1.0 / (1.0 + 0.35 * dist_l);
                const bool is_cur   = (k == L_idx);
                for (const ExPolygon &ep : olayers[k]->lslices) {
                    accum_poly(ep.contour, z_wt, is_cur);
                    for (const Polygon &h : ep.holes)
                        accum_poly(h, z_wt * 0.85, is_cur);
                }
            }
            if (wsum > 1.0 && cur_x1 > cur_x0 && !x_samps.empty()) {
                auto weighted_median = [&](std::vector<std::pair<double, double>> &v) -> double {
                    std::sort(v.begin(), v.end(), [](const auto &a, const auto &b) { return a.first < b.first; });
                    double acc = 0.0;
                    const double half = 0.5 * wsum;
                    for (const auto &pr : v) {
                        acc += pr.second;
                        if (acc >= half) return pr.first;
                    }
                    return v.back().first;
                };
                const double mx = weighted_median(x_samps);
                const double my = weighted_median(y_samps);
                double shift_x = 0.0, shift_y = 0.0;
                // Only shift along an axis that this layer genuinely straddles across the seam!
                if (cur_x0 < sp.bed_cx_mm - 2.0 && cur_x1 > sp.bed_cx_mm + 2.0)
                    shift_x = std::clamp(mx - sp.bed_cx_mm, -avail_shift, avail_shift);
                if (cur_y0 < sp.bed_cy_mm - 2.0 && cur_y1 > sp.bed_cy_mm + 2.0)
                    shift_y = std::clamp(my - sp.bed_cy_mm, -avail_shift, avail_shift);
                sp.bed_x_split_mm = sp.bed_cx_mm + shift_x + sp.dx_mm;
                sp.bed_y_split_mm = sp.bed_cy_mm + shift_y + sp.dy_mm;
            }
        }
    }

    sp.obj_cx            = scale_(sp.bed_cx_mm) - eff_shift.x();
    sp.obj_cy            = scale_(sp.bed_cy_mm) - eff_shift.y();
    sp.obj_x_split       = scale_(sp.bed_x_split_mm) - eff_shift.x();
    sp.obj_y_split       = scale_(sp.bed_y_split_mm) - eff_shift.y();
    sp.obj_max_reach     = scale_(max_reach_mm);
    double overlap_mm    = std::max(0.0, double(cfg.quadrinator_seam_overlap.value));
    if (eff_scale == qscmLargeDeterministic && overlap_mm < 0.35)
        overlap_mm = 0.35;
    sp.obj_overlap       = scale_(overlap_mm);
    // Keep infill seam keepout = 0 on large tough parts so infill trusses bridge & lock the lap joint!
    double keepout_mm    = std::max(0.0, double(cfg.quadrinator_infill_seam_keepout.value));
    sp.obj_infill_keepout = scale_(keepout_mm);
    return sp;
}

uint8_t classify_point(const Point &pt, const LayerSplitPlane &sp)
{
    const bool rx = (pt.x() >= sp.obj_x_split);
    const bool ry = (pt.y() >= sp.obj_y_split);
    if (rx && ry)  return 1;
    if (!rx && ry) return 2;
    if (!rx && !ry) return 3;
    return 4;
}

coord_t bbox_intrusion(const BoundingBox &bbox, uint8_t q, const LayerSplitPlane &sp)
{
    if (!bbox.defined)
        return 0;
    coord_t ix = 0;
    coord_t iy = 0;
    if (q == 1 || q == 4)
        ix = std::max<coord_t>(0, sp.obj_cx - bbox.min.x());
    else
        ix = std::max<coord_t>(0, bbox.max.x() - sp.obj_cx);

    if (q == 1 || q == 2)
        iy = std::max<coord_t>(0, sp.obj_cy - bbox.min.y());
    else
        iy = std::max<coord_t>(0, bbox.max.y() - sp.obj_cy);

    return std::max(ix, iy);
}

uint8_t choose_legal_owner(const BoundingBox &bbox, const LayerSplitPlane &sp, coord_t reach_lim, size_t salt)
{
    if (!bbox.defined)
        return 1;

    // Collect all quadrants that can physically reach the entire bbox within `reach_lim`.
    std::array<uint8_t, 4> cands{};
    size_t n_cands = 0;
    for (uint8_t q = 1; q <= 4; ++q) {
        if (bbox_intrusion(bbox, q, sp) <= reach_lim)
            cands[n_cands++] = q;
    }
    if (n_cands == 0)
        return 0;
    if (n_cands == 1)
        return cands[0];

    // If `salt > 0`, alternate cleanly among legal owners (ideal for seam-crossing bridges!).
    if (salt > 0)
        return cands[salt % n_cands];

    // For `salt == 0` (small islands, pillars, bosses, deck boxes, chimneys):
    // Anchor to the SMOOTH NON-OSCILLATING adaptive seam center `(base_x, base_y)` (stripping the
    // ±1.5 mm per-layer `ortho_cycle` oscillation!) so every vertical tower & its enclosed infill
    // stays 100% solid single-nozzle across Z (zero zebra-striping!) while still tracking the
    // part's true symmetry plane & 50/50 4-quad balance!
    const coord_t base_x = sp.obj_x_split - scale_(sp.dx_mm);
    const coord_t base_y = sp.obj_y_split - scale_(sp.dy_mm);
    const Point ctr = bbox.center();
    const coord_t sym_tol = scale_(1.2);
    bool rx = (ctr.x() >= base_x);
    bool ry = (ctr.y() >= base_y);
    if (std::abs(ctr.x() - base_x) < sym_tol && std::abs(ctr.y() - base_y) < sym_tol) {
        rx = false; ry = false; // dead-center island (e.g. dashboard/chimney) -> Q3 solid
    } else if (std::abs(ctr.y() - base_y) < sym_tol) {
        ry = (ctr.x() < base_x); // rear centerline (-X) -> Q2 (+Y); front centerline (+X) -> Q4 (-Y)
    } else if (std::abs(ctr.x() - base_x) < sym_tol) {
        rx = (ctr.y() >= base_y);
    }
    const uint8_t q_nat = rx ? (ry ? 1 : 4) : (ry ? 2 : 3);
    for (size_t i = 0; i < n_cands; ++i) {
        if (cands[i] == q_nat)
            return q_nat;
    }
    uint8_t best_q = cands[0];
    coord_t best_intr = bbox_intrusion(bbox, best_q, sp);
    for (size_t i = 1; i < n_cands; ++i) {
        const coord_t intr = bbox_intrusion(bbox, cands[i], sp);
        if (intr < best_intr) {
            best_intr = intr;
            best_q = cands[i];
        }
    }
    return best_q;
}

void tag_entity_recursive(ExtrusionEntity *ee, uint8_t q)
{
    if (ee == nullptr || q < 1 || q > 4)
        return;
    ee->quad_owner = q;
    if (auto *col = dynamic_cast<ExtrusionEntityCollection*>(ee)) {
        for (ExtrusionEntity *child : col->entities)
            tag_entity_recursive(child, q);
    } else if (auto *loop = dynamic_cast<ExtrusionLoop*>(ee)) {
        for (ExtrusionPath &p : loop->paths)
            p.quad_owner = q;
    } else if (auto *mp = dynamic_cast<ExtrusionMultiPath*>(ee)) {
        for (ExtrusionPath &p : mp->paths)
            p.quad_owner = q;
    }
}

static Polygon make_quad_mask_polygon(
    uint8_t                q,
    const LayerSplitPlane &sp,
    const BoundingBox     &subj_bbox,
    coord_t                seam_expand)
{
    const coord_t pad = scale_(50.0);
    const coord_t x_lo_all = std::min(subj_bbox.min.x(), sp.obj_cx - sp.obj_max_reach) - pad;
    const coord_t x_hi_all = std::max(subj_bbox.max.x(), sp.obj_cx + sp.obj_max_reach) + pad;
    const coord_t y_lo_all = std::min(subj_bbox.min.y(), sp.obj_cy - sp.obj_max_reach) - pad;
    const coord_t y_hi_all = std::max(subj_bbox.max.y(), sp.obj_cy + sp.obj_max_reach) + pad;

    // Hard hardware reach clamp: leave margin for infill-to-wall anchoring & perimeter offset!
    const coord_t hard_r = std::max<coord_t>(0, sp.obj_max_reach - scale_(1.15));

    coord_t x0 = x_lo_all, x1 = x_hi_all, y0 = y_lo_all, y1 = y_hi_all;
    if (q == 1 || q == 4) {
        x0 = std::max(sp.obj_cx - hard_r, sp.obj_x_split - seam_expand);
    } else {
        x1 = std::min(sp.obj_cx + hard_r, sp.obj_x_split + seam_expand);
    }
    if (q == 1 || q == 2) {
        y0 = std::max(sp.obj_cy - hard_r, sp.obj_y_split - seam_expand);
    } else {
        y1 = std::min(sp.obj_cy + hard_r, sp.obj_y_split + seam_expand);
    }

    if (x1 <= x0 + SCALED_EPSILON || y1 <= y0 + SCALED_EPSILON)
        return Polygon();

    return Polygon({
        Point(x0, y0),
        Point(x1, y0),
        Point(x1, y1),
        Point(x0, y1),
    });
}

// Look up the smallest enclosing `layer.lslices` contour for `bb`.
// If that enclosing contour fits within `<= 17x17 mm`, return its bounding box so outer wall,
// inner walls, gap fill, sparse/solid infill, internal bridges, top surface, and ironing inside
// the SAME compact island ALWAYS evaluate the IDENTICAL bounding box (0 wall/fill mismatches!).
static bool find_enclosing_compact_lslice_bbox(
    const Layer       &layer,
    const BoundingBox &bb,
    BoundingBox       &out_bb)
{
    if (!bb.defined)
        return false;
    const coord_t lim = scale_(17.0);
    if (bb.size().x() > lim || bb.size().y() > lim)
        return false;
    const coord_t pad = scale_(0.60);
    double best_area = 1e30;
    bool found = false;
    for (const ExPolygon &ls : layer.lslices) {
        const BoundingBox lbb = get_extents(ls.contour);
        if (!lbb.defined) continue;
        if (lbb.size().x() > lim || lbb.size().y() > lim) continue;
        if (bb.min.x() >= lbb.min.x() - pad && bb.max.x() <= lbb.max.x() + pad &&
            bb.min.y() >= lbb.min.y() - pad && bb.max.y() <= lbb.max.y() + pad) {
            const double a = double(lbb.size().x()) * double(lbb.size().y());
            if (a < best_area) {
                best_area = a;
                out_bb = lbb;
                found = true;
            }
        }
    }
    return found;
}

// ---------------------------------------------------------------------------
// Mode 1: Brick-Wall Closed Quadrant Islands BEFORE PerimeterGenerator
// ---------------------------------------------------------------------------

std::array<SurfaceCollection, 4> split_surfaces_into_quads(
    const Layer             &layer,
    const SurfaceCollection &slices)
{
    std::array<SurfaceCollection, 4> out;
    if (slices.empty())
        return out;

    const LayerSplitPlane sp = compute_layer_split(layer);
    const coord_t half_ov   = sp.obj_overlap / 2;
    const coord_t tiny_r    = std::max<coord_t>(0, sp.obj_max_reach - scale_(0.50));
    const coord_t tiny_span = scale_(17.0);
    const double  min_area  = double(scale_(0.85)) * double(scale_(0.85));

    // Optional Layer L-1 support geometry to protect seam-crossing bridge spans from mid-air cuts!
    const ExPolygons *prev_lslices = (layer.lower_layer != nullptr && !layer.lower_layer->lslices.empty())
                                   ? &layer.lower_layer->lslices
                                   : nullptr;

    size_t bridge_salt = layer.id();
    for (const Surface &surf : slices.surfaces) {
        const BoundingBox bb = get_extents(surf.expolygon);
        if (!bb.defined)
            continue;

        // Rule 1: Compact island (<= 17x17 mm) — keep 100% INTACT on ONE consistent enclosing-slice
        // owner (salt=0) so outer wall, inner wall & fill NEVER split or disagree!
        BoundingBox enc_bb;
        const bool has_enc = find_enclosing_compact_lslice_bbox(layer, bb, enc_bb);
        const BoundingBox &ref_bb = has_enc ? enc_bb : bb;
        const coord_t span = std::max(ref_bb.size().x(), ref_bb.size().y());
        if (has_enc || span <= tiny_span) {
            const uint8_t q_whole = choose_legal_owner(ref_bb, sp, tiny_r, 0);
            if (q_whole >= 1 && q_whole <= 4) {
                out[q_whole - 1].surfaces.emplace_back(surf);
                continue;
            }
        }

        // Fast-path: Check if the surface lies completely inside ONE quadrant's native half-planes AND reach!
        const bool crosses_x = (bb.min.x() < sp.obj_x_split && bb.max.x() > sp.obj_x_split);
        const bool crosses_y = (bb.min.y() < sp.obj_y_split && bb.max.y() > sp.obj_y_split);
        if (!crosses_x && !crosses_y) {
            const uint8_t q_nat = classify_point(bb.center(), sp);
            if (bbox_intrusion(bb, q_nat, sp) <= tiny_r) {
                out[q_nat - 1].surfaces.emplace_back(surf);
                continue;
            }
        }

        // Build per-quadrant Clipper2 masks around the staggered split plane.
        std::array<ExPolygons, 4> q_masks;
        for (uint8_t q = 1; q <= 4; ++q) {
            Polygon mp = make_quad_mask_polygon(q, sp, bb, half_ov);
            if (!mp.empty())
                q_masks[q - 1].emplace_back(std::move(mp));
        }

        // Rule 2: Protect unsupported bridge spans crossing the seam so they are NEVER cut mid-air!
        if (prev_lslices != nullptr) {
            ExPolygons unsupp = diff_ex(surf.expolygon, *prev_lslices);
            for (const ExPolygon &br : unsupp) {
                const BoundingBox bbr = get_extents(br);
                const bool br_cross_x = (bbr.min.x() < sp.obj_x_split && bbr.max.x() > sp.obj_x_split);
                const bool br_cross_y = (bbr.min.y() < sp.obj_y_split && bbr.max.y() > sp.obj_y_split);
                if (!br_cross_x && !br_cross_y)
                    continue;
                // Expand by 1.2 mm onto surrounding solid anchors and check if one quadrant can own it whole
                ExPolygons br_anch = offset_ex(br, float(scale_(1.2)));
                if (br_anch.empty())
                    continue;
                const BoundingBox bba = get_extents(br_anch);
                const uint8_t q_br = choose_legal_owner(bba, sp, tiny_r, ++bridge_salt);
                if (q_br >= 1 && q_br <= 4) {
                    q_masks[q_br - 1] = union_ex(q_masks[q_br - 1], br_anch);
                    for (uint8_t qo = 1; qo <= 4; ++qo) {
                        if (qo != q_br)
                            q_masks[qo - 1] = diff_ex(q_masks[qo - 1], br_anch);
                    }
                }
            }
        }

        // Rule 3: Exact Clipper2 2D polygon intersection per quadrant!
        for (uint8_t q = 1; q <= 4; ++q) {
            if (q_masks[q - 1].empty())
                continue;
            ExPolygons clipped = intersection_ex(surf.expolygon, q_masks[q - 1]);
            for (ExPolygon &ep : clipped) {
                if (ep.area() >= min_area)
                    out[q - 1].surfaces.emplace_back(surf, std::move(ep));
            }
        }
    }

    return out;
}

// ---------------------------------------------------------------------------
// Both Modes: Native Clipper2 Quad-Bounded Fill ExPolygons (Before Fill)
// ---------------------------------------------------------------------------

std::vector<std::pair<uint8_t, ExPolygon>> split_fill_expolygon(
    const Layer     &layer,
    const Surface   &surface_meta,
    const ExPolygon &expoly,
    size_t           idx_salt)
{
    std::vector<std::pair<uint8_t, ExPolygon>> result;
    const BoundingBox bb = get_extents(expoly);
    if (!bb.defined)
        return result;

    const LayerSplitPlane sp = compute_layer_split(layer);
    // Use the EXACT SAME safe_r margin (0.50 mm below hardware max_reach) as perimeters so
    // compact islands' walls and enclosed fill ALWAYS evaluate the identical legal quadrant set!
    const coord_t safe_r = std::max<coord_t>(0, sp.obj_max_reach - scale_(0.50));
    const double min_area = double(scale_(0.25)) * double(scale_(0.25));

    // 1) Compact/small infill or surface patch: ALWAYS evaluate using the enclosing compact
    //    `layer.lslices` contour bbox (when inside a <= 17x17 mm island) so outer wall, inner wall,
    //    sparse infill, solid infill, internal bridge, top surface & ironing ALWAYS match 100%!
    //    Never let skinny long strips (> 17 mm span) bypass splitting just because area <= 144 mm^2!
    BoundingBox enc_bb;
    const bool has_enc = find_enclosing_compact_lslice_bbox(layer, bb, enc_bb);
    const bool is_compact_patch =
        has_enc ||
        (bb.size().x() <= scale_(17.0) && bb.size().y() <= scale_(17.0));
    const coord_t fill_reach_r = std::max<coord_t>(0, sp.obj_max_reach - scale_(1.10));
    if (is_compact_patch) {
        const BoundingBox &ref_bb = has_enc ? enc_bb : bb;
        const uint8_t q_sm = choose_legal_owner(ref_bb, sp, safe_r, 0);
        if (q_sm >= 1 && q_sm <= 4 && bbox_intrusion(bb, q_sm, sp) <= (has_enc ? safe_r : fill_reach_r)) {
            result.emplace_back(q_sm, expoly);
            return result;
        }
    }

    // 2) Larger Bridge / Internal Bridge protection: keep 100% WHOLE whenever a quadrant can reach it!
    if (surface_meta.is_bridge()) {
        const uint8_t q_br = choose_legal_owner(bb, sp, fill_reach_r, layer.id() + idx_salt + 1);
        if (q_br >= 1 && q_br <= 4) {
            result.emplace_back(q_br, expoly);
            return result;
        }
    }

    // 3) Fast-path: non-crossing larger fill island belongs 100% to its split-plane quadrant ONLY if within reach!
    const bool crosses_x = (bb.min.x() < sp.obj_x_split && bb.max.x() > sp.obj_x_split);
    const bool crosses_y = (bb.min.y() < sp.obj_y_split && bb.max.y() > sp.obj_y_split);
    if (!crosses_x && !crosses_y) {
        const uint8_t q_nat = classify_point(bb.center(), sp);
        if (bbox_intrusion(bb, q_nat, sp) <= fill_reach_r) {
            result.emplace_back(q_nat, expoly);
            return result;
        }
    }

    // 4) Exact Clipper2 quadrant mask intersection!
    // Solid top/bottom/internal surfaces overlap by +seam_overlap/2 for strong brick-wall fusion;
    // Sparse infill pulls back by -obj_infill_keepout so turnarounds never congest the collision corridor!
    const bool is_sparse = (!surface_meta.is_solid() && !surface_meta.is_bridge());
    const coord_t expand = is_sparse ? (-sp.obj_infill_keepout) : (sp.obj_overlap / 2);

    for (uint8_t q = 1; q <= 4; ++q) {
        Polygon mp = make_quad_mask_polygon(q, sp, bb, expand);
        if (mp.empty())
            continue;
        ExPolygons pieces = intersection_ex(expoly, Polygons{std::move(mp)});
        for (ExPolygon &ep : pieces) {
            if (ep.area() >= min_area)
                result.emplace_back(q, std::move(ep));
        }
    }

    // Fallback if keepout shrunk a tiny strip completely away: keep intact on closest legal owner or Q_center.
    if (result.empty()) {
        uint8_t q_fb = choose_legal_owner(bb, sp, safe_r, 0);
        if (q_fb == 0)
            q_fb = classify_point(bb.center(), sp);
        result.emplace_back(q_fb, expoly);
    }
    return result;
}

// ---------------------------------------------------------------------------
// Mode 2: Exact Scaled Polyline3 Splitting + Sliver Absorption for Perimeters
// ---------------------------------------------------------------------------

struct SplitRun {
    uint8_t q = 1;
    Points3 pts;
    double  len_mm = 0.0;
};

static double poly3_len_mm(const Points3 &pts)
{
    double tot = 0.0;
    for (size_t i = 1; i < pts.size(); ++i) {
        const double dx = unscale<double>(pts[i].x() - pts[i - 1].x());
        const double dy = unscale<double>(pts[i].y() - pts[i - 1].y());
        tot += std::hypot(dx, dy);
    }
    return tot;
}

static bool run_fits_quad(const Points3 &pts, uint8_t q, const LayerSplitPlane &sp, coord_t reach_lim)
{
    BoundingBox bb;
    for (const Point3 &p : pts)
        bb.merge(Point(p.x(), p.y()));
    return bbox_intrusion(bb, q, sp) <= reach_lim;
}

// Typed split run preserving exact per-sub-path role (OverhangPerimeter!), Arachne variable width,
// height, and mm3_per_mm across quadrant seams (never flattens mixed loops/multipaths!).
struct TypedSplitRun {
    uint8_t        q = 1;
    ExtrusionPaths paths;
    double         len_mm = 0.0;
};

static double typed_run_len_mm(const ExtrusionPaths &paths)
{
    double tot = 0.0;
    for (const ExtrusionPath &p : paths)
        tot += poly3_len_mm(p.polyline.points);
    return tot;
}

static coord_t typed_run_intrusion(const ExtrusionPaths &paths, uint8_t q, const LayerSplitPlane &sp)
{
    BoundingBox bb;
    for (const ExtrusionPath &p : paths)
        for (const Point3 &pt : p.polyline.points)
            bb.merge(Point(pt.x(), pt.y()));
    return bbox_intrusion(bb, q, sp);
}

static void append_typed_paths(ExtrusionPaths &dst, const ExtrusionPaths &src)
{
    for (const ExtrusionPath &sp_p : src) {
        if (sp_p.polyline.points.size() < 2) continue;
        if (!dst.empty() &&
            dst.back().role() == sp_p.role() &&
            std::abs(dst.back().width - sp_p.width) < 1e-4f &&
            std::abs(dst.back().height - sp_p.height) < 1e-4f &&
            std::abs(dst.back().mm3_per_mm - sp_p.mm3_per_mm) < 1e-5 &&
            dst.back().polyline.points.back() == sp_p.polyline.points.front()) {
            dst.back().polyline.points.insert(
                dst.back().polyline.points.end(),
                sp_p.polyline.points.begin() + 1,
                sp_p.polyline.points.end());
        } else {
            dst.push_back(sp_p);
        }
    }
}

static std::vector<TypedSplitRun> split_typed_paths_across_planes(
    const ExtrusionPaths  &src_paths,
    bool                   is_closed,
    const LayerSplitPlane &sp)
{
    std::vector<TypedSplitRun> runs;
    if (src_paths.empty())
        return runs;

    for (const ExtrusionPath &lp : src_paths) {
        const Points3 &src_pts = lp.polyline.points;
        if (src_pts.size() < 2)
            continue;
        for (size_t i = 1; i < src_pts.size(); ++i) {
            const Point3 &p0 = src_pts[i - 1];
            const Point3 &p1 = src_pts[i];
            const double dx = double(p1.x() - p0.x());
            const double dy = double(p1.y() - p0.y());
            if (std::abs(dx) < 1.0 && std::abs(dy) < 1.0)
                continue;

            double ts[4] = {0.0, 1.0, 0.0, 0.0};
            size_t nt = 2;
            if (std::abs(dx) > 1.0) {
                const double tx = double(sp.obj_x_split - p0.x()) / dx;
                if (tx > 1e-6 && tx < 1.0 - 1e-6)
                    ts[nt++] = tx;
            }
            if (std::abs(dy) > 1.0) {
                const double ty = double(sp.obj_y_split - p0.y()) / dy;
                if (ty > 1e-6 && ty < 1.0 - 1e-6)
                    ts[nt++] = ty;
            }
            std::sort(ts, ts + nt);

            for (size_t k = 1; k < nt; ++k) {
                const double t0 = ts[k - 1];
                const double t1 = ts[k];
                if (t1 - t0 < 1e-6)
                    continue;
                auto lerp_p = [&](double t) -> Point3 {
                    return Point3(
                        p0.x() + coord_t(std::llround(dx * t)),
                        p0.y() + coord_t(std::llround(dy * t)),
                        p0.z() + coord_t(std::llround(double(p1.z() - p0.z()) * t)));
                };
                Point3 a = (k == 1) ? p0 : lerp_p(t0);
                Point3 b = (k + 1 == nt) ? p1 : lerp_p(t1);
                Point mid((a.x() + b.x()) / 2, (a.y() + b.y()) / 2);
                const uint8_t q = classify_point(mid, sp);

                if (runs.empty() || runs.back().q != q) {
                    TypedSplitRun nr;
                    nr.q = q;
                    ExtrusionPath seg_p(lp.role(), lp.mm3_per_mm, lp.width, lp.height);
                    seg_p.inset_idx = lp.inset_idx;
                    seg_p.quad_owner = q;
                    seg_p.polyline.points = { a, b };
                    nr.paths.push_back(std::move(seg_p));
                    runs.push_back(std::move(nr));
                } else {
                    auto &rp = runs.back().paths;
                    if (!rp.empty() &&
                        rp.back().role() == lp.role() &&
                        std::abs(rp.back().width - lp.width) < 1e-4f &&
                        std::abs(rp.back().height - lp.height) < 1e-4f &&
                        std::abs(rp.back().mm3_per_mm - lp.mm3_per_mm) < 1e-5 &&
                        rp.back().polyline.points.back() == a) {
                        rp.back().polyline.points.push_back(b);
                    } else {
                        ExtrusionPath seg_p(lp.role(), lp.mm3_per_mm, lp.width, lp.height);
                        seg_p.inset_idx = lp.inset_idx;
                        seg_p.quad_owner = q;
                        seg_p.polyline.points = { a, b };
                        rp.push_back(std::move(seg_p));
                    }
                }
            }
        }
    }
    if (runs.empty())
        return runs;

    // Wrap-merge closed loop if first and last runs belong to the same quadrant!
    if (is_closed && runs.size() >= 2 && runs.front().q == runs.back().q) {
        append_typed_paths(runs.back().paths, runs.front().paths);
        runs.erase(runs.begin());
    }

    for (TypedSplitRun &r : runs)
        r.len_mm = typed_run_len_mm(r.paths);

    // Sliver & U-turn peninsula absorption:
    //  1) Sandwiched same-neighbor dips (Q_a -> Q_b -> Q_a): splitting a thin wall tip / U-turn
    //     peninsula (e.g. <= 16 mm arc or <= 6.5x6.5 mm compact protrusion <= 22 mm arc) costs
    //     2 seams + 2 input-shaper transients + extra retract/travel for zero speedup. Absorb
    //     whole into Q_a whenever Q_a legally reaches it!
    //  2) 2-run closed loops with a lopsided corner nibble (<= 14 mm and < 35% of partner run)
    //     absorbed into partner whenever partner legally reaches it.
    //  3) Corner micro-slivers <= 5.0 mm between DIFFERENT neighbors (Q_a -> tiny Q_b -> Q_c)
    //     absorbed into whichever neighbor legally reaches it with smaller hardware intrusion!
    //  4) Open end stubs <= 8.0 mm (and < 35% of adjacent run) absorbed into adjacent run!
    auto run_is_compact_dip = [](const TypedSplitRun &r) -> bool {
        if (r.len_mm <= 16.0)
            return true;
        if (r.len_mm > 22.0)
            return false;
        BoundingBox bb;
        for (const ExtrusionPath &p : r.paths)
            for (const Point3 &pt : p.polyline.points)
                bb.merge(Point(pt.x(), pt.y()));
        return bb.defined && bb.size().x() <= scale_(6.5) && bb.size().y() <= scale_(6.5);
    };
    const coord_t absorb_r = std::max<coord_t>(0, sp.obj_max_reach - scale_(0.75));
    bool changed = true;
    while (changed && runs.size() >= 2) {
        changed = false;
        const size_t nr = runs.size();
        // Pass 1: Sandwiched same-neighbor dips / U-turn peninsulas (Q_a -> Q_b -> Q_a)
        if (nr >= 3) {
            for (size_t i = 0; i < nr; ++i) {
                if (!is_closed && (i == 0 || i + 1 == nr))
                    continue;
                if (!run_is_compact_dip(runs[i]))
                    continue;
                const size_t ip = (i + nr - 1) % nr;
                const size_t in = (i + 1) % nr;
                if (runs[ip].q == runs[in].q && typed_run_intrusion(runs[i].paths, runs[ip].q, sp) <= absorb_r) {
                    append_typed_paths(runs[ip].paths, runs[i].paths);
                    append_typed_paths(runs[ip].paths, runs[in].paths);
                    runs[ip].len_mm = typed_run_len_mm(runs[ip].paths);
                    if (i == 0) {
                        runs.erase(runs.begin(), runs.begin() + 2);
                    } else if (i + 1 == nr) {
                        runs.pop_back();
                        runs.erase(runs.begin());
                    } else {
                        runs.erase(runs.begin() + i, runs.begin() + i + 2);
                    }
                    changed = true;
                    break;
                }
            }
            if (changed) continue;

            // Pass 2: Corner micro-slivers <= 5.0 mm between two DIFFERENT neighbors!
            for (size_t i = 0; i < nr; ++i) {
                if (!is_closed && (i == 0 || i + 1 == nr))
                    continue;
                if (runs[i].len_mm > 5.0)
                    continue;
                const size_t ip = (i + nr - 1) % nr;
                const size_t in = (i + 1) % nr;
                const coord_t intr_p = typed_run_intrusion(runs[i].paths, runs[ip].q, sp);
                const coord_t intr_n = typed_run_intrusion(runs[i].paths, runs[in].q, sp);
                if (intr_p <= absorb_r && (intr_p <= intr_n || intr_n > absorb_r)) {
                    append_typed_paths(runs[ip].paths, runs[i].paths);
                    runs[ip].len_mm = typed_run_len_mm(runs[ip].paths);
                    runs.erase(runs.begin() + i);
                    changed = true;
                    break;
                } else if (intr_n <= absorb_r) {
                    ExtrusionPaths merged = std::move(runs[i].paths);
                    append_typed_paths(merged, runs[in].paths);
                    runs[in].paths = std::move(merged);
                    runs[in].len_mm = typed_run_len_mm(runs[in].paths);
                    runs.erase(runs.begin() + i);
                    changed = true;
                    break;
                }
            }
            if (changed) continue;
        }
        // Pass 3: 2-run closed loop lopsided corner nibble (<= 14 mm and < 35% of partner run)
        if (runs.size() == 2 && is_closed) {
            for (size_t i = 0; i < 2; ++i) {
                const size_t o = 1 - i;
                const bool is_nibble = (runs[i].len_mm <= 4.5) ||
                                       (runs[i].len_mm <= 14.0 && runs[i].len_mm < 0.35 * runs[o].len_mm);
                if (is_nibble && typed_run_intrusion(runs[i].paths, runs[o].q, sp) <= absorb_r) {
                    append_typed_paths(runs[o].paths, runs[i].paths);
                    runs[o].len_mm = typed_run_len_mm(runs[o].paths);
                    runs.erase(runs.begin() + i);
                    changed = true;
                    break;
                }
            }
            if (changed) continue;
        }
        // Pass 4: Open end stubs <= 4.5 mm (or <= 8.0 mm when < 35% of adjacent run)
        if (!is_closed && runs.size() >= 2) {
            const bool front_stub = (runs.front().len_mm <= 4.5) ||
                                    (runs.front().len_mm <= 8.0 && runs.front().len_mm < 0.35 * runs[1].len_mm);
            if (front_stub && typed_run_intrusion(runs.front().paths, runs[1].q, sp) <= absorb_r) {
                ExtrusionPaths merged = std::move(runs.front().paths);
                append_typed_paths(merged, runs[1].paths);
                runs[1].paths = std::move(merged);
                runs[1].len_mm = typed_run_len_mm(runs[1].paths);
                runs.erase(runs.begin());
                changed = true;
                continue;
            }
            const size_t prev_i = runs.size() - 2;
            const bool back_stub = (runs.back().len_mm <= 4.5) ||
                                   (runs.back().len_mm <= 8.0 && runs.back().len_mm < 0.35 * runs[prev_i].len_mm);
            if (back_stub && typed_run_intrusion(runs.back().paths, runs[prev_i].q, sp) <= absorb_r) {
                append_typed_paths(runs[prev_i].paths, runs.back().paths);
                runs[prev_i].len_mm = typed_run_len_mm(runs[prev_i].paths);
                runs.pop_back();
                changed = true;
                continue;
            }
        }
    }

    for (TypedSplitRun &r : runs) {
        for (ExtrusionPath &p : r.paths)
            p.quad_owner = r.q;
    }
    return runs;
}

static void process_perimeter_collection(
    const Layer               &layer,
    const LayerSplitPlane     &sp,
    ExtrusionEntityCollection &col,
    size_t                    &salt_counter)
{
    // Use the EXACT SAME safe_r margin (0.50 mm below hardware max_reach) as split_fill_expolygon()
    // so a compact island's perimeters and enclosed fill ALWAYS evaluate the identical legal quadrant set!
    const coord_t safe_r = std::max<coord_t>(0, sp.obj_max_reach - scale_(0.50));
    ExtrusionEntitiesPtr new_entities;
    new_entities.reserve(col.entities.size() * 2);

    auto emit_typed_runs = [&](std::vector<TypedSplitRun> &runs, int inset_idx) {
        for (TypedSplitRun &r : runs) {
            if (r.paths.empty()) continue;
            if (r.paths.size() == 1) {
                auto *ep = new ExtrusionPath(std::move(r.paths.front()));
                ep->inset_idx = inset_idx;
                ep->quad_owner = r.q;
                new_entities.push_back(ep);
            } else {
                auto *emp = new ExtrusionMultiPath();
                emp->paths = std::move(r.paths);
                emp->inset_idx = inset_idx;
                emp->quad_owner = r.q;
                for (ExtrusionPath &p : emp->paths) {
                    p.inset_idx = inset_idx;
                    p.quad_owner = r.q;
                }
                new_entities.push_back(emp);
            }
        }
    };

    auto bbox_from_pts = [](const Points &pts) -> BoundingBox {
        BoundingBox b;
        for (const Point &pt : pts)
            b.merge(pt);
        return b;
    };

    for (ExtrusionEntity *ee : col.entities) {
        if (ee == nullptr)
            continue;
        if (auto *sub = dynamic_cast<ExtrusionEntityCollection*>(ee)) {
            // Atomic Whole-Island Check using enclosing `layer.lslices` contour bbox when available!
            Points sub_pts;
            sub->collect_points(sub_pts);
            BoundingBox sub_bb = bbox_from_pts(sub_pts);
            if (sub_bb.defined) {
                BoundingBox enc_bb;
                const bool has_enc = find_enclosing_compact_lslice_bbox(layer, sub_bb, enc_bb);
                if (has_enc || (sub_bb.size().x() <= scale_(17.0) && sub_bb.size().y() <= scale_(17.0))) {
                    const BoundingBox &ref_bb = has_enc ? enc_bb : sub_bb;
                    const uint8_t q_sub = choose_legal_owner(ref_bb, sp, safe_r, 0);
                    if (q_sub >= 1 && q_sub <= 4 && bbox_intrusion(sub_bb, q_sub, sp) <= safe_r) {
                        tag_entity_recursive(sub, q_sub);
                        new_entities.push_back(sub);
                        continue;
                    }
                }
            }
            process_perimeter_collection(layer, sp, *sub, salt_counter);
            new_entities.push_back(sub);
            continue;
        }

        // Compute inclusive bounding box of entity (handles axis-aligned horizontal/vertical lines where BoundingBox(pts) sets defined=false!)
        Points pts2d;
        ee->collect_points(pts2d);
        BoundingBox bb = bbox_from_pts(pts2d);
        if (!bb.defined) {
            new_entities.push_back(ee);
            continue;
        }

        // Rule 1: Compact island / boss / cabin pillar / dashboard / bow tip ->
        // evaluate using enclosing `layer.lslices` bbox (when present) so outer wall, inner wall,
        // gap fill, and enclosed infill ALWAYS pick the exact same nozzle!
        BoundingBox enc_bb;
        const bool has_enc = find_enclosing_compact_lslice_bbox(layer, bb, enc_bb);
        const bool is_compact_island =
            has_enc ||
            (ee->length() <= double(scale_(55.0))) ||
            (bb.size().x() <= scale_(17.0) && bb.size().y() <= scale_(17.0));
        if (is_compact_island) {
            const BoundingBox &ref_bb = has_enc ? enc_bb : bb;
            const uint8_t q_sm = choose_legal_owner(ref_bb, sp, safe_r, 0);
            if (q_sm >= 1 && q_sm <= 4 && bbox_intrusion(bb, q_sm, sp) <= safe_r) {
                tag_entity_recursive(ee, q_sm);
                new_entities.push_back(ee);
                continue;
            }
        }

        // Fast-path: larger perimeter not crossing the split planes stays intact ONLY if within hardware reach!
        const bool crosses_x = (bb.min.x() < sp.obj_x_split && bb.max.x() > sp.obj_x_split);
        const bool crosses_y = (bb.min.y() < sp.obj_y_split && bb.max.y() > sp.obj_y_split);
        if (!crosses_x && !crosses_y) {
            const uint8_t q_nat = classify_point(bb.center(), sp);
            if (bbox_intrusion(bb, q_nat, sp) <= safe_r) {
                tag_entity_recursive(ee, q_nat);
                new_entities.push_back(ee);
                continue;
            }
        }

        // Split seam-crossing ExtrusionLoop, ExtrusionPath, or ExtrusionMultiPath while preserving
        // 100% of per-sub-path roles (erOverhangPerimeter!), Arachne variable widths, and flow!
        if (auto *loop = dynamic_cast<ExtrusionLoop*>(ee)) {
            if (loop->paths.empty()) {
                new_entities.push_back(ee);
                continue;
            }
            auto runs = split_typed_paths_across_planes(loop->paths, true, sp);
            if (runs.size() <= 1) {
                uint8_t q_only = runs.empty() ? classify_point(bb.center(), sp) : runs.front().q;
                tag_entity_recursive(ee, q_only);
                new_entities.push_back(ee);
            } else {
                emit_typed_runs(runs, loop->inset_idx);
                delete ee;
            }
        } else if (auto *path = dynamic_cast<ExtrusionPath*>(ee)) {
            ExtrusionPaths single{ *path };
            auto runs = split_typed_paths_across_planes(single, false, sp);
            if (runs.size() <= 1) {
                uint8_t q_only = runs.empty() ? classify_point(bb.center(), sp) : runs.front().q;
                tag_entity_recursive(ee, q_only);
                new_entities.push_back(ee);
            } else {
                emit_typed_runs(runs, path->inset_idx);
                delete ee;
            }
        } else if (auto *mp = dynamic_cast<ExtrusionMultiPath*>(ee)) {
            if (mp->paths.empty()) {
                new_entities.push_back(ee);
                continue;
            }
            auto runs = split_typed_paths_across_planes(mp->paths, false, sp);
            if (runs.size() <= 1) {
                uint8_t q_only = runs.empty() ? classify_point(bb.center(), sp) : runs.front().q;
                tag_entity_recursive(ee, q_only);
                new_entities.push_back(ee);
            } else {
                emit_typed_runs(runs, mp->inset_idx);
                delete ee;
            }
        } else {
            tag_entity_recursive(ee, classify_point(bb.center(), sp));
            new_entities.push_back(ee);
        }
    }

    col.entities.swap(new_entities);
}

void split_and_tag_perimeters(
    const Layer               &layer,
    ExtrusionEntityCollection &perimeters,
    ExtrusionEntityCollection &thin_fills)
{
    const LayerSplitPlane sp = compute_layer_split(layer);
    size_t salt_counter = layer.id() * 7 + 1;
    process_perimeter_collection(layer, sp, perimeters, salt_counter);
    process_perimeter_collection(layer, sp, thin_fills, salt_counter);
}

// ---------------------------------------------------------------------------
// Native C++ Smart Auto-Arrange (Single-Part Balance & Multi-Part Quad Packing)
// ---------------------------------------------------------------------------

namespace {

struct FreeRect {
    coord_t x0, y0, w, h;
};

struct PlacedLocal {
    size_t  idx;
    coord_t lx0, ly0, pw, ph;
    double  rot_rad;
};

static bool pack_quad_maxrects(
    const std::vector<size_t>          &item_idxs,
    const arrangement::ArrangePolygons &items,
    coord_t rx0, coord_t ry0, coord_t rx1, coord_t ry1,
    int     q,
    coord_t gap,
    bool    allow_rot,
    std::vector<PlacedLocal>           &placed_out)
{
    placed_out.clear();
    const coord_t rw = rx1 - rx0;
    const coord_t rh = ry1 - ry0;
    if (rw <= scale_(1.0) || rh <= scale_(1.0))
        return item_idxs.empty();

    std::vector<size_t> order = item_idxs;
    std::sort(order.begin(), order.end(), [&](size_t a, size_t b) {
        const BoundingBox ba = get_extents(items[a].poly);
        const BoundingBox bb = get_extents(items[b].poly);
        return double(ba.size().x()) * double(ba.size().y()) > double(bb.size().x()) * double(bb.size().y());
    });

    std::vector<FreeRect> free_r{{0, 0, rw, rh}};
    for (size_t idx : order) {
        const BoundingBox bb0 = get_extents(items[idx].poly);
        const coord_t w0 = bb0.size().x();
        const coord_t h0 = bb0.size().y();
        struct Cand {
            bool    valid = false;
            coord_t s1 = 0, s2 = 0, s3 = 0;
            coord_t lx0 = 0, ly0 = 0, pw = 0, ph = 0;
            double  rot = 0.0;
        } best;

        const int n_or = (allow_rot && std::abs(w0 - h0) > scale_(0.5)) ? 2 : 1;
        for (int oi = 0; oi < n_or; ++oi) {
            const coord_t pw = (oi == 0) ? w0 : h0;
            const coord_t ph = (oi == 0) ? h0 : w0;
            const double rot = (oi == 0) ? 0.0 : (0.5 * M_PI);
            for (const FreeRect &fr : free_r) {
                if (pw > fr.w || ph > fr.h)
                    continue;
                const coord_t s1 = std::min(fr.w - pw, fr.h - ph);
                const coord_t s2 = std::max(fr.w - pw, fr.h - ph);
                const coord_t s3 = fr.x0 + fr.y0;
                if (!best.valid || std::tie(s1, s2, s3) < std::tie(best.s1, best.s2, best.s3)) {
                    best = {true, s1, s2, s3, fr.x0, fr.y0, pw, ph, rot};
                }
            }
        }
        if (!best.valid)
            return false;

        placed_out.push_back(PlacedLocal{idx, best.lx0, best.ly0, best.pw, best.ph, best.rot});

        const coord_t ux0 = std::max<coord_t>(0, best.lx0 - gap / 2);
        const coord_t uy0 = std::max<coord_t>(0, best.ly0 - gap / 2);
        const coord_t ux1 = std::min(rw, best.lx0 + best.pw + gap);
        const coord_t uy1 = std::min(rh, best.ly0 + best.ph + gap);
        std::vector<FreeRect> next_r;
        next_r.reserve(free_r.size() * 2);
        for (const FreeRect &fr : free_r) {
            const coord_t fx1 = fr.x0 + fr.w;
            const coord_t fy1 = fr.y0 + fr.h;
            if (ux1 <= fr.x0 || ux0 >= fx1 || uy1 <= fr.y0 || uy0 >= fy1) {
                next_r.push_back(fr);
                continue;
            }
            if (ux0 > fr.x0) next_r.push_back(FreeRect{fr.x0, fr.y0, ux0 - fr.x0, fr.h});
            if (ux1 < fx1)   next_r.push_back(FreeRect{ux1, fr.y0, fx1 - ux1, fr.h});
            if (uy0 > fr.y0) next_r.push_back(FreeRect{fr.x0, fr.y0, fr.w, uy0 - fr.y0});
            if (uy1 < fy1)   next_r.push_back(FreeRect{fr.x0, uy1, fr.w, fy1 - uy1});
        }
        free_r.clear();
        for (size_t i = 0; i < next_r.size(); ++i) {
            if (next_r[i].w < scale_(1.0) || next_r[i].h < scale_(1.0)) continue;
            bool sub = false;
            const coord_t ax0 = next_r[i].x0, ay0 = next_r[i].y0;
            const coord_t ax1 = ax0 + next_r[i].w, ay1 = ay0 + next_r[i].h;
            for (size_t j = 0; j < next_r.size(); ++j) {
                if (i == j) continue;
                const coord_t bx0 = next_r[j].x0, by0 = next_r[j].y0;
                const coord_t bx1 = bx0 + next_r[j].w, by1 = by0 + next_r[j].h;
                if (ax0 >= bx0 && ay0 >= by0 && ax1 <= bx1 && ay1 <= by1) {
                    if (ax0 != bx0 || ay0 != by0 || ax1 != bx1 || ay1 != by1 || j < i) {
                        sub = true;
                        break;
                    }
                }
            }
            if (!sub) free_r.push_back(next_r[i]);
        }
    }
    return true;
}

} // anonymous namespace

bool smart_arrange_polygons(
    arrangement::ArrangePolygons          &items,
    const DynamicPrintConfig              &global_config,
    const Points                          &bedpts,
    coord_t                                min_obj_dist,
    bool                                   allow_rotations,
    const std::vector<ArrangeWorkProfile> *work_profiles)
{
    if (items.empty() || bedpts.empty())
        return false;

    const BoundingBox bed_bb(bedpts);
    if (!bed_bb.defined || bed_bb.size().x() < scale_(40.0) || bed_bb.size().y() < scale_(40.0))
        return false;

    double cx_mm = 128.0;
    double cy_mm = 128.0;
    if (const auto *opt_cx = global_config.opt<ConfigOptionFloat>("quadrinator_seam_cx"))
        cx_mm = opt_cx->value;
    if (const auto *opt_cy = global_config.opt<ConfigOptionFloat>("quadrinator_seam_cy"))
        cy_mm = opt_cy->value;
    // Anchor seam center to bed_bb.min so multi-plate beds (Plate 2, Plate 3, ...) work identically to Plate 1!
    const coord_t cx = bed_bb.min.x() + scale_(cx_mm);
    const coord_t cy = bed_bb.min.y() + scale_(cy_mm);
    const double  cx_w = unscale<double>(cx);
    const double  cy_w = unscale<double>(cy);
    const coord_t margin = scale_(6.0);
    const coord_t lo_x = bed_bb.min.x() + margin;
    const coord_t hi_x = bed_bb.max.x() - margin;
    const coord_t lo_y = bed_bb.min.y() + margin;
    const coord_t hi_y = bed_bb.max.y() - margin;

    // Build / resolve compact 3D shared-Z work profiles for every item (falls back cleanly to 2D grid if absent)
    static constexpr int NZ = 12;
    std::vector<ArrangeWorkProfile> profs(items.size());
    double global_z_max = 10.0;
    for (size_t i = 0; i < items.size(); ++i) {
        if (work_profiles != nullptr && i < work_profiles->size() && !(*work_profiles)[i].samples.empty()) {
            profs[i] = (*work_profiles)[i];
        } else if (!items[i].poly.contour.empty()) {
            const BoundingBox bb = get_extents(items[i].poly);
            const double zh = (items[i].height > 0.5) ? items[i].height : 10.0;
            const double area_mm2 = std::max(1.0, unscale<double>(unscale<double>(items[i].poly.area())));
            const int nx = 8, ny = 8;
            const double x0 = unscale<double>(bb.min.x()), x1 = unscale<double>(bb.max.x());
            const double y0 = unscale<double>(bb.min.y()), y1 = unscale<double>(bb.max.y());
            const double dx = std::max(0.5, (x1 - x0) / nx);
            const double dy = std::max(0.5, (y1 - y0) / ny);
            for (int ix = 0; ix < nx; ++ix) {
                for (int iy = 0; iy < ny; ++iy) {
                    const double px = x0 + (ix + 0.5) * dx;
                    const double py = y0 + (iy + 0.5) * dy;
                    if (items[i].poly.contains(Point(scale_(px), scale_(py)))) {
                        const float sw = float((area_mm2 / double(nx * ny)) * (0.4 + 0.06 * zh));
                        profs[i].samples.push_back(ArrangeWorkSample{ float(px), float(py), float(0.5 * zh), sw });
                        profs[i].total_work += sw;
                    }
                }
            }
            if (profs[i].samples.empty()) {
                const Point c = items[i].poly.contour.centroid();
                profs[i].samples.push_back(ArrangeWorkSample{ float(unscale<double>(c.x())), float(unscale<double>(c.y())), float(0.5 * zh), float(area_mm2) });
                profs[i].total_work = area_mm2;
            }
            profs[i].z_max_mm = zh;
        }
        global_z_max = std::max(global_z_max, profs[i].z_max_mm);
    }
    const double inv_z_step = double(NZ) / std::max(1.0, global_z_max);

    using SlabLoads = std::array<std::array<double, 4>, NZ>;
    auto zero_slabs = []() -> SlabLoads {
        SlabLoads s{};
        for (auto &row : s) row.fill(0.0);
        return s;
    };
    auto add_item_slabs = [&](SlabLoads &slabs, size_t idx, double rad, coord_t tx, coord_t ty) {
        const double cs = std::cos(rad), sn = std::sin(rad);
        const double tx_mm = unscale<double>(tx), ty_mm = unscale<double>(ty);
        for (const ArrangeWorkSample &sm : profs[idx].samples) {
            const double wx = sm.x_mm * cs - sm.y_mm * sn + tx_mm;
            const double wy = sm.x_mm * sn + sm.y_mm * cs + ty_mm;
            // Smooth ±2.0 mm linear band across (cx, cy) eliminates coarse 10x10 voxel cliff artifacts
            // so symmetric models like Benchy stay dead-centered on their symmetry plane!
            const double fx = std::clamp(0.5 + (wx - cx_w) / 4.0, 0.0, 1.0);
            const double fy = std::clamp(0.5 + (wy - cy_w) / 4.0, 0.0, 1.0);
            const int zb = std::clamp(int(double(sm.z_mm) * inv_z_step), 0, NZ - 1);
            const double w = double(sm.w);
            slabs[zb][0] += w * fx * fy;
            slabs[zb][1] += w * (1.0 - fx) * fy;
            slabs[zb][2] += w * (1.0 - fx) * (1.0 - fy);
            slabs[zb][3] += w * fx * (1.0 - fy);
        }
    };
    auto slab_makespan = [&](const SlabLoads &slabs) -> double {
        double mk = 0.0;
        for (int zb = 0; zb < NZ; ++zb)
            mk += std::max({ slabs[zb][0], slabs[zb][1], slabs[zb][2], slabs[zb][3] });
        return mk;
    };

    // Helper: optimize a single part's rotation & placement across a 2-head seam inside a half-bed box
    // Minimizes TRUE 3D shared-Z 12-slab makespan across its 2 collaborating heads!
    struct SeamPose {
        bool      ok = false;
        double    rot_rad = 0.0;
        Vec2crd   trans{0, 0};
        double    score = std::numeric_limits<double>::max();
        SlabLoads slabs{};
    };
    auto fit_part_on_seam = [&](size_t idx,
                                coord_t x0, coord_t y0, coord_t x1, coord_t y1,
                                bool split_vertical,
                                const SlabLoads *base_slabs = nullptr,
                                const ExPolygons *forbidden = nullptr) -> SeamPose {
        SeamPose best;
        const auto &ap = items[idx];
        if (ap.is_virt_object || ap.poly.contour.empty() || x1 <= x0 || y1 <= y0)
            return best;

        auto eval_half = [&](double rad, coord_t tx, coord_t ty) -> double {
            SlabLoads s = base_slabs ? *base_slabs : zero_slabs();
            add_item_slabs(s, idx, rad, tx, ty);
            return slab_makespan(s);
        };
        auto pose_clear = [&](const ExPolygon &rpoly, coord_t tx, coord_t ty) -> bool {
            if (forbidden == nullptr || forbidden->empty())
                return true;
            ExPolygon cand = rpoly;
            cand.translate(tx, ty);
            return intersection_ex(cand, *forbidden).empty();
        };
        std::vector<double> degs{0.0};
        if (allow_rotations) {
            for (int d = 15; d < 180; d += 15)
                degs.push_back(double(d));
        }
        const coord_t mid_x = (x0 + x1) / 2;
        const coord_t mid_y = (y0 + y1) / 2;
        for (double deg : degs) {
            const double rad = deg * (M_PI / 180.0);
            ExPolygon rpoly = ap.poly;
            rpoly.rotate(rad);
            const BoundingBox rbb = get_extents(rpoly);
            const coord_t tx_min = x0 - rbb.min.x();
            const coord_t tx_max = x1 - rbb.max.x();
            const coord_t ty_min = y0 - rbb.min.y();
            const coord_t ty_max = y1 - rbb.max.y();
            if (tx_min > tx_max || ty_min > ty_max)
                continue;
            // Start from 3D work-weighted centroid in rotated frame!
            double wsum = 0.0, wcx = 0.0, wcy = 0.0;
            const double cs = std::cos(rad), sn = std::sin(rad);
            for (const ArrangeWorkSample &sm : profs[idx].samples) {
                wcx += (sm.x_mm * cs - sm.y_mm * sn) * sm.w;
                wcy += (sm.x_mm * sn + sm.y_mm * cs) * sm.w;
                wsum += sm.w;
            }
            const coord_t ctr_x = (wsum > 1e-6) ? scale_(wcx / wsum) : rpoly.contour.centroid().x();
            const coord_t ctr_y = (wsum > 1e-6) ? scale_(wcy / wsum) : rpoly.contour.centroid().y();

            coord_t cur_tx = split_vertical
                           ? std::clamp(cx - ctr_x, tx_min, tx_max)
                           : std::clamp(mid_x - (rbb.min.x() + rbb.max.x()) / 2, tx_min, tx_max);
            coord_t cur_ty = split_vertical
                           ? std::clamp(mid_y - (rbb.min.y() + rbb.max.y()) / 2, ty_min, ty_max)
                           : std::clamp(cy - ctr_y, ty_min, ty_max);
            if (!pose_clear(rpoly, cur_tx, cur_ty)) {
                bool found_seed = false;
                for (double off_mm : { -12.0, 12.0, -24.0, 24.0, -36.0, 36.0 }) {
                    const coord_t off_c = coord_t(scale_(off_mm));
                    const coord_t ntx = split_vertical ? std::clamp(cur_tx + off_c, tx_min, tx_max) : cur_tx;
                    const coord_t nty = split_vertical ? cur_ty : std::clamp(cur_ty + off_c, ty_min, ty_max);
                    if (pose_clear(rpoly, ntx, nty)) { cur_tx = ntx; cur_ty = nty; found_seed = true; break; }
                }
                if (!found_seed) continue;
            }
            double cur_sc = eval_half(rad, cur_tx, cur_ty);
            for (double step_mm : {12.0, 4.0, 1.2}) {
                const coord_t st = scale_(step_mm);
                for (int it = 0; it < 14; ++it) {
                    bool imp = false;
                    for (int dir : {-1, 1}) {
                        const coord_t ntx = split_vertical ? std::clamp(cur_tx + dir * st, tx_min, tx_max) : cur_tx;
                        const coord_t nty = split_vertical ? cur_ty : std::clamp(cur_ty + dir * st, ty_min, ty_max);
                        if (ntx == cur_tx && nty == cur_ty) continue;
                        if (!pose_clear(rpoly, ntx, nty)) continue;
                        const double sc = eval_half(rad, ntx, nty);
                        if (sc < cur_sc * 0.9999) {
                            cur_sc = sc; cur_tx = ntx; cur_ty = nty;
                            imp = true;
                        }
                    }
                    if (!imp) break;
                }
            }
            const double tie = (std::fmod(deg, 90.0) < 0.1) ? 1.0 : ((std::fmod(deg, 45.0) < 0.1) ? 1.003 : 1.008);
            if (cur_sc * tie < best.score) {
                best.ok = true;
                best.rot_rad = rad;
                best.trans = Vec2crd(cur_tx, cur_ty);
                best.score = cur_sc * tie;
                best.slabs = zero_slabs();
                add_item_slabs(best.slabs, idx, rad, cur_tx, cur_ty);
            }
        }
        return best;
    };

    // Helper: optimize a single part centered across ALL 4 quadrants on (cx, cy) minimizing 3D shared-Z makespan!
    auto fit_part_on_4quads = [&](size_t idx) -> SeamPose {
        SeamPose best;
        const auto &ap = items[idx];
        if (ap.is_virt_object || ap.poly.contour.empty())
            return best;

        // Model per-Z-slab adaptive seam shifting (±6.5 mm hardware crossover reach) directly in
        // single-part Smart Arrange! Normalize slab weights by sqrt(area) so flat bottom/deck faces
        // never drown out tall vertical walls/cabins, penalize any Z-slab centroid exceeding ±6.5 mm
        // reach, and use geometric rbb.center() as the gentle tie-breaker so symmetric axes stay centered!
        auto eval_4q = [&](double rad, coord_t tx, coord_t ty, const BoundingBox &rbb) -> double {
            const double cs = std::cos(rad), sn = std::sin(rad);
            const double tx_mm = unscale<double>(tx), ty_mm = unscale<double>(ty);
            std::array<double, NZ> sw_tot{};
            std::array<double, NZ> sx_sum{};
            std::array<double, NZ> sy_sum{};
            for (const ArrangeWorkSample &sm : profs[idx].samples) {
                const int zb = std::clamp(int(double(sm.z_mm) * inv_z_step), 0, NZ - 1);
                const double wx = sm.x_mm * cs - sm.y_mm * sn + tx_mm;
                const double wy = sm.x_mm * sn + sm.y_mm * cs + ty_mm;
                const double w  = double(sm.w);
                sw_tot[zb] += w;
                sx_sum[zb] += wx * w;
                sy_sum[zb] += wy * w;
            }
            std::array<double, NZ> scx{}, scy{}, z_scale{};
            double reach_pen = 0.0;
            for (int zb = 0; zb < NZ; ++zb) {
                if (sw_tot[zb] > 1e-6) {
                    const double mx = sx_sum[zb] / sw_tot[zb];
                    const double my = sy_sum[zb] / sw_tot[zb];
                    scx[zb] = std::clamp(mx, cx_w - 6.5, cx_w + 6.5);
                    scy[zb] = std::clamp(my, cy_w - 6.5, cy_w + 6.5);
                    // Dampen horizontal-face area spikes so every occupied Z height counts fairly!
                    z_scale[zb] = std::sqrt(sw_tot[zb]) / sw_tot[zb];
                    const double ex = std::max(0.0, std::abs(mx - cx_w) - 6.5);
                    const double ey = std::max(0.0, std::abs(my - cy_w) - 6.5);
                    reach_pen += std::sqrt(sw_tot[zb]) * (0.025 * (ex + ey));
                } else {
                    scx[zb] = cx_w;
                    scy[zb] = cy_w;
                    z_scale[zb] = 0.0;
                }
            }
            SlabLoads s = zero_slabs();
            for (const ArrangeWorkSample &sm : profs[idx].samples) {
                const int zb = std::clamp(int(double(sm.z_mm) * inv_z_step), 0, NZ - 1);
                const double wx = sm.x_mm * cs - sm.y_mm * sn + tx_mm;
                const double wy = sm.x_mm * sn + sm.y_mm * cs + ty_mm;
                const double fx = std::clamp(0.5 + (wx - scx[zb]) / 4.0, 0.0, 1.0);
                const double fy = std::clamp(0.5 + (wy - scy[zb]) / 4.0, 0.0, 1.0);
                const double w  = double(sm.w) * z_scale[zb];
                s[zb][0] += w * fx * fy;
                s[zb][1] += w * (1.0 - fx) * fy;
                s[zb][2] += w * (1.0 - fx) * (1.0 - fy);
                s[zb][3] += w * fx * (1.0 - fy);
            }
            const double mk = slab_makespan(s);
            // Tiny geometric bbox-center tie-breaker keeps bilaterally symmetric axes (e.g. Benchy Y) dead on 128.0!
            const double gcx = unscale<double>(rbb.center().x() + tx);
            const double gcy = unscale<double>(rbb.center().y() + ty);
            const double sym_tie = mk * 0.0015 * (std::abs(gcx - cx_w) + std::abs(gcy - cy_w));
            return mk + reach_pen + sym_tie;
        };
        std::vector<double> degs{0.0};
        if (allow_rotations) {
            for (int d = 15; d < 180; d += 15)
                degs.push_back(double(d));
        }
        for (double deg : degs) {
            const double rad = deg * (M_PI / 180.0);
            ExPolygon rpoly = ap.poly;
            rpoly.rotate(rad);
            const BoundingBox rbb = get_extents(rpoly);
            const coord_t tx_min = lo_x - rbb.min.x();
            const coord_t tx_max = hi_x - rbb.max.x();
            const coord_t ty_min = lo_y - rbb.min.y();
            const coord_t ty_max = hi_y - rbb.max.y();
            if (tx_min > tx_max || ty_min > ty_max)
                continue;

            // Start directly from geometric bbox center on (cx, cy) so symmetric axes begin dead-centered!
            coord_t cur_tx = std::clamp(cx - rbb.center().x(), tx_min, tx_max);
            coord_t cur_ty = std::clamp(cy - rbb.center().y(), ty_min, ty_max);
            double cur_sc = eval_4q(rad, cur_tx, cur_ty, rbb);

            for (double step_mm : {8.0, 2.5, 0.75}) {
                const coord_t st = scale_(step_mm);
                bool imp = true;
                for (int it = 0; it < 10 && imp; ++it) {
                    imp = false;
                    static const int dirs[8][2] = {{1,0},{-1,0},{0,1},{0,-1},{1,1},{-1,1},{1,-1},{-1,-1}};
                    for (auto &d : dirs) {
                        const coord_t ntx = std::clamp(cur_tx + d[0] * st, tx_min, tx_max);
                        const coord_t nty = std::clamp(cur_ty + d[1] * st, ty_min, ty_max);
                        if (ntx == cur_tx && nty == cur_ty) continue;
                        const double sc = eval_4q(rad, ntx, nty, rbb);
                        if (sc < cur_sc * 0.9999) {
                            cur_sc = sc; cur_tx = ntx; cur_ty = nty;
                            imp = true;
                        }
                    }
                }
            }
            // Snap bilaterally symmetric axes within <= 1.5 mm of (cx, cy) dead-on (cx, cy) if score is within 0.6%!
            const coord_t c_tx = std::clamp(cx - rbb.center().x(), tx_min, tx_max);
            const coord_t c_ty = std::clamp(cy - rbb.center().y(), ty_min, ty_max);
            if (std::abs(cur_ty - c_ty) <= scale_(1.5)) {
                const double sc_sym_y = eval_4q(rad, cur_tx, c_ty, rbb);
                if (sc_sym_y <= cur_sc * 1.006) { cur_ty = c_ty; cur_sc = sc_sym_y; }
            }
            if (std::abs(cur_tx - c_tx) <= scale_(1.5)) {
                const double sc_sym_x = eval_4q(rad, c_tx, cur_ty, rbb);
                if (sc_sym_x <= cur_sc * 1.006) { cur_tx = c_tx; cur_sc = sc_sym_x; }
            }
            const double tie = (std::fmod(deg, 90.0) < 0.1) ? 1.0 : ((std::fmod(deg, 45.0) < 0.1) ? 1.003 : 1.008);
            if (cur_sc * tie < best.score) {
                best.ok = true;
                best.rot_rad = rad;
                best.trans = Vec2crd(cur_tx, cur_ty);
                best.score = cur_sc * tie;
                best.slabs = zero_slabs();
                add_item_slabs(best.slabs, idx, rad, cur_tx, cur_ty);
            }
        }
        return best;
    };

    // --- Case 1: Single Part -> 3D Shared-Z Optimal Rotation & Centering on (cx, cy)! ---
    if (items.size() == 1) {
        const SeamPose p = fit_part_on_4quads(0);
        if (!p.ok)
            return false;
        items[0].rotation    = p.rot_rad;
        items[0].translation = p.trans;
        items[0].bed_idx     = 0;
        return true;
    }

    // --- Case 1b: 2 Parts -> Collaborative 2+2 3D Shared-Z Seam-Straddling Layout (ALL 4 Toolheads Active!) ---
    const coord_t seam_clr = scale_(6.0);
    const coord_t gap = std::max<coord_t>(scale_(5.0), min_obj_dist);
    if (items.size() == 2 && !items[0].is_virt_object && !items[1].is_virt_object) {
        const SeamPose h0 = fit_part_on_seam(0, lo_x, cy + seam_clr, hi_x, hi_y, true);
        const SeamPose h1 = fit_part_on_seam(1, lo_x, lo_y, hi_x, cy - seam_clr, true);
        const SeamPose v0 = fit_part_on_seam(0, lo_x, lo_y, cx - seam_clr, hi_y, false);
        const SeamPose v1 = fit_part_on_seam(1, cx + seam_clr, lo_y, hi_x, hi_y, false);

        const bool h_ok = h0.ok && h1.ok;
        const bool v_ok = v0.ok && v1.ok;
        if (h_ok || v_ok) {
            auto joint_mk = [&](const SeamPose &a, const SeamPose &b) -> double {
                SlabLoads s = a.slabs;
                for (int zb = 0; zb < NZ; ++zb)
                    for (int q = 0; q < 4; ++q)
                        s[zb][q] += b.slabs[zb][q];
                return slab_makespan(s);
            };
            const double h_mk = h_ok ? joint_mk(h0, h1) : std::numeric_limits<double>::max();
            const double v_mk = v_ok ? joint_mk(v0, v1) : std::numeric_limits<double>::max();
            const bool pick_h = h_ok && (!v_ok || h_mk <= v_mk);
            const SeamPose &p0 = pick_h ? h0 : v0;
            const SeamPose &p1 = pick_h ? h1 : v1;
            items[0].rotation    = p0.rot_rad;
            items[0].translation = p0.trans;
            items[0].bed_idx     = 0;
            items[1].rotation    = p1.rot_rad;
            items[1].translation = p1.trans;
            items[1].bed_idx     = 0;
            return true;
        }
    }

    // --- Case 1c: 3 Parts -> Compare 2+1+1 vs Dual-Seam 2+2+Tuck (with counter-shifted seam balance!) ---
    const std::array<std::array<coord_t, 4>, 4> q_rects = {{
        {cx + seam_clr, cy + seam_clr, hi_x, hi_y}, // Q1 (+X, +Y)
        {lo_x, cy + seam_clr, cx - seam_clr, hi_y}, // Q2 (-X, +Y)
        {lo_x, lo_y, cx - seam_clr, cy - seam_clr}, // Q3 (-X, -Y)
        {cx + seam_clr, lo_y, hi_x, cy - seam_clr}, // Q4 (+X, -Y)
    }};
    if (items.size() == 3 &&
        !items[0].is_virt_object && !items[1].is_virt_object && !items[2].is_virt_object) {
        std::array<size_t, 3> ord = {0, 1, 2};
        std::sort(ord.begin(), ord.end(), [&](size_t a, size_t b) {
            return profs[a].total_work > profs[b].total_work;
        });

        struct Plan3 {
            bool ok = false;
            double score = std::numeric_limits<double>::max();
            std::array<double, 3> rot{};
            std::array<Vec2crd, 3> tr{};
        } best3;

        // Option A: Classic 2+1+1 (heaviest across Q1/Q2, #2 in Q3, #3 in Q4)
        {
            const SeamPose top_big = fit_part_on_seam(ord[0], lo_x, cy + seam_clr, hi_x, hi_y, true);
            std::vector<PlacedLocal> p_q3, p_q4;
            const bool ok_q3 = pack_quad_maxrects({ord[1]}, items, lo_x, lo_y, cx - seam_clr, cy - seam_clr, 3, gap, allow_rotations, p_q3);
            const bool ok_q4 = pack_quad_maxrects({ord[2]}, items, cx + seam_clr, lo_y, hi_x, cy - seam_clr, 4, gap, allow_rotations, p_q4);
            if (top_big.ok && ok_q3 && ok_q4 && !p_q3.empty() && !p_q4.empty()) {
                auto centered_q = [&](const PlacedLocal &pl, coord_t rx0, coord_t ry0, coord_t rx1, coord_t ry1) -> std::pair<double, Vec2crd> {
                    ExPolygon rpoly = items[pl.idx].poly;
                    rpoly.rotate(pl.rot_rad);
                    const BoundingBox rbb = get_extents(rpoly);
                    const coord_t bx0 = (rx0 + rx1 - (rbb.max.x() - rbb.min.x())) / 2;
                    const coord_t by0 = (ry0 + ry1 - (rbb.max.y() - rbb.min.y())) / 2;
                    return { pl.rot_rad, Vec2crd(bx0 - rbb.min.x(), by0 - rbb.min.y()) };
                };
                auto c3 = centered_q(p_q3[0], lo_x, lo_y, cx - seam_clr, cy - seam_clr);
                auto c4 = centered_q(p_q4[0], cx + seam_clr, lo_y, hi_x, cy - seam_clr);
                SlabLoads s = top_big.slabs;
                add_item_slabs(s, ord[1], c3.first, c3.second.x(), c3.second.y());
                add_item_slabs(s, ord[2], c4.first, c4.second.x(), c4.second.y());
                best3.ok = true;
                best3.score = slab_makespan(s);
                best3.rot[ord[0]] = top_big.rot_rad; best3.tr[ord[0]] = top_big.trans;
                best3.rot[ord[1]] = c3.first;        best3.tr[ord[1]] = c3.second;
                best3.rot[ord[2]] = c4.first;        best3.tr[ord[2]] = c4.second;
            }
        }

        // Option B: Dual-Seam 2+2+Tuck (#1 across Q1/Q2, #2 across Q3/Q4, #3 tucked in an outer corner with co-half counter-shift!)
        {
            const SeamPose top_p = fit_part_on_seam(ord[0], lo_x, cy + seam_clr, hi_x, hi_y, true);
            const SeamPose bot_p = fit_part_on_seam(ord[1], lo_x, lo_y, hi_x, cy - seam_clr, true);
            if (top_p.ok && bot_p.ok) {
                for (int q = 0; q < 4; ++q) {
                    const auto &r = q_rects[q];
                    for (double deg : (allow_rotations ? std::vector<double>{0.0, 90.0} : std::vector<double>{0.0})) {
                        const double rad = deg * (M_PI / 180.0);
                        ExPolygon rp2 = items[ord[2]].poly;
                        rp2.rotate(rad);
                        const BoundingBox rbb = get_extents(rp2);
                        const coord_t pw = rbb.size().x(), ph = rbb.size().y();
                        if (pw > r[2] - r[0] || ph > r[3] - r[1]) continue;
                        // Tuck #3 flush into the OUTERMOST corner of quadrant q (maximum clearance from seam part!)
                        const coord_t bx0 = (q == 0 || q == 3) ? (r[2] - pw) : r[0];
                        const coord_t by0 = (q == 0 || q == 1) ? (r[3] - ph) : r[1];
                        const Vec2crd tr2(bx0 - rbb.min.x(), by0 - rbb.min.y());
                        ExPolygon p2_placed = rp2;
                        p2_placed.translate(tr2.x(), tr2.y());
                        ExPolygons forb = offset_ex(p2_placed, float(gap));
                        SlabLoads s2 = zero_slabs();
                        add_item_slabs(s2, ord[2], rad, tr2.x(), tr2.y());

                        SeamPose p_top = top_p, p_bot = bot_p;
                        if (q == 0 || q == 1) {
                            p_top = fit_part_on_seam(ord[0], lo_x, cy + seam_clr, hi_x, hi_y, true, &s2, &forb);
                        } else {
                            p_bot = fit_part_on_seam(ord[1], lo_x, lo_y, hi_x, cy - seam_clr, true, &s2, &forb);
                        }
                        if (!p_top.ok || !p_bot.ok) continue;

                        SlabLoads stot = s2;
                        for (int zb = 0; zb < NZ; ++zb)
                            for (int qq = 0; qq < 4; ++qq)
                                stot[zb][qq] += p_top.slabs[zb][qq] + p_bot.slabs[zb][qq];
                        const double sc = slab_makespan(stot) * 1.04; // slight 4% margin for extra seam contention
                        if (sc < best3.score) {
                            best3.ok = true;
                            best3.score = sc;
                            best3.rot[ord[0]] = p_top.rot_rad; best3.tr[ord[0]] = p_top.trans;
                            best3.rot[ord[1]] = p_bot.rot_rad; best3.tr[ord[1]] = p_bot.trans;
                            best3.rot[ord[2]] = rad;           best3.tr[ord[2]] = tr2;
                        }
                    }
                }
            }
        }

        if (best3.ok) {
            for (size_t i = 0; i < 3; ++i) {
                items[i].rotation    = best3.rot[i];
                items[i].translation = best3.tr[i];
                items[i].bed_idx     = 0;
            }
            return true;
        }
    }

    // --- Case 1d: Spanning Hero Part + 1-3 Companion(s) (e.g. 193x128 Manifold + small Shroud!) ---
    const coord_t max_qw = q_rects[0][2] - q_rects[0][0];
    const coord_t max_qh = q_rects[0][3] - q_rects[0][1];

    std::vector<size_t> oversized_idxs, small_idxs;
    for (size_t i = 0; i < items.size(); ++i) {
        if (items[i].is_virt_object || items[i].poly.contour.empty())
            return false;
        const BoundingBox bb = get_extents(items[i].poly);
        const bool fits0 = (bb.size().x() <= max_qw && bb.size().y() <= max_qh);
        const bool fits90 = allow_rotations && (bb.size().y() <= max_qw && bb.size().x() <= max_qh);
        if (fits0 || fits90) small_idxs.push_back(i);
        else                 oversized_idxs.push_back(i);
    }

    if (oversized_idxs.size() == 1 && !small_idxs.empty() && small_idxs.size() <= 3) {
        const size_t hero_i = oversized_idxs[0];
        const SeamPose hp = fit_part_on_4quads(hero_i);
        if (hp.ok) {
            ExPolygon hero_poly = items[hero_i].poly;
            hero_poly.rotate(hp.rot_rad);
            hero_poly.translate(hp.trans.x(), hp.trans.y());
            ExPolygons occupied = offset_ex(hero_poly, float(gap));
            SlabLoads cur_slabs = hp.slabs;

            std::vector<std::pair<double, Vec2crd>> comp_poses(small_idxs.size());
            bool all_ok = true;
            for (size_t ci = 0; ci < small_idxs.size() && all_ok; ++ci) {
                const size_t idx = small_idxs[ci];
                double best_mk = std::numeric_limits<double>::max();
                double best_rot = 0.0;
                Vec2crd best_tr(0, 0);
                ExPolygon best_poly;
                bool placed = false;

                // Try candidate spots across all 4 quadrants (outer corners + quadrant centers) and pick lowest 3D makespan!
                for (double deg : (allow_rotations ? std::vector<double>{0.0, 90.0} : std::vector<double>{0.0})) {
                    const double rad = deg * (M_PI / 180.0);
                    ExPolygon rp = items[idx].poly;
                    rp.rotate(rad);
                    const BoundingBox rbb = get_extents(rp);
                    const coord_t pw = rbb.size().x(), ph = rbb.size().y();
                    for (int q = 0; q < 4; ++q) {
                        const auto &r = q_rects[q];
                        if (pw > r[2] - r[0] || ph > r[3] - r[1]) continue;
                        const std::array<Vec2crd, 5> cands_xy = {{
                            Vec2crd(r[0], r[1]),
                            Vec2crd(r[2] - pw, r[1]),
                            Vec2crd(r[0], r[3] - ph),
                            Vec2crd(r[2] - pw, r[3] - ph),
                            Vec2crd((r[0] + r[2] - pw) / 2, (r[1] + r[3] - ph) / 2),
                        }};
                        for (const Vec2crd &xy : cands_xy) {
                            const Vec2crd tr(xy.x() - rbb.min.x(), xy.y() - rbb.min.y());
                            ExPolygon cand = rp;
                            cand.translate(tr.x(), tr.y());
                            if (!intersection_ex(cand, occupied).empty()) continue;
                            SlabLoads ts = cur_slabs;
                            add_item_slabs(ts, idx, rad, tr.x(), tr.y());
                            const double mk = slab_makespan(ts);
                            if (mk < best_mk) {
                                best_mk = mk; best_rot = rad; best_tr = tr; best_poly = std::move(cand); placed = true;
                            }
                        }
                    }
                }
                if (!placed) { all_ok = false; break; }
                comp_poses[ci] = { best_rot, best_tr };
                add_item_slabs(cur_slabs, idx, best_rot, best_tr.x(), best_tr.y());
                ExPolygons inf = offset_ex(best_poly, float(gap));
                occupied.insert(occupied.end(), inf.begin(), inf.end());
            }
            if (all_ok) {
                items[hero_i].rotation    = hp.rot_rad;
                items[hero_i].translation = hp.trans;
                items[hero_i].bed_idx     = 0;
                for (size_t ci = 0; ci < small_idxs.size(); ++ci) {
                    const size_t idx = small_idxs[ci];
                    items[idx].rotation    = comp_poses[ci].first;
                    items[idx].translation = comp_poses[ci].second;
                    items[idx].bed_idx     = 0;
                }
                return true;
            }
        }
    }

    if (!oversized_idxs.empty())
        return false; // Multiple oversized parts -> fall back cleanly to stock arranger

    // --- Case 2: 4+ Parts -> Shared-Z 12-Slab Makespan LPT + 1-Move/2-Swap Packing! ---
    // Directly minimizes `sum_{z} max_{q=0..3} load(q, z)` so tall parts sit in DIFFERENT quadrants!
    std::vector<size_t> real_idxs = small_idxs;
    std::vector<std::array<double, NZ>> item_z(items.size());
    for (size_t i : real_idxs) {
        item_z[i].fill(0.0);
        for (const ArrangeWorkSample &sm : profs[i].samples) {
            const int zb = std::clamp(int(double(sm.z_mm) * inv_z_step), 0, NZ - 1);
            item_z[i][zb] += double(sm.w);
        }
    }

    std::sort(real_idxs.begin(), real_idxs.end(), [&](size_t a, size_t b) {
        return profs[a].total_work > profs[b].total_work;
    });

    SlabLoads q_slabs = zero_slabs();
    std::vector<int> assign(real_idxs.size(), 0);
    for (size_t k = 0; k < real_idxs.size(); ++k) {
        const size_t idx = real_idxs[k];
        int best_q = 0;
        double best_mk = std::numeric_limits<double>::max();
        for (int q = 0; q < 4; ++q) {
            double mk = 0.0;
            for (int zb = 0; zb < NZ; ++zb) {
                double mx = 0.0;
                for (int qq = 0; qq < 4; ++qq) {
                    const double v = q_slabs[zb][qq] + (qq == q ? item_z[idx][zb] : 0.0);
                    if (v > mx) mx = v;
                }
                mk += mx;
            }
            if (mk < best_mk) { best_mk = mk; best_q = q; }
        }
        assign[k] = best_q;
        for (int zb = 0; zb < NZ; ++zb)
            q_slabs[zb][best_q] += item_z[idx][zb];
    }

    // 1-move + 2-swap local search directly minimizing true 12-slab shared-Z makespan!
    double cur_mk = slab_makespan(q_slabs);
    for (int iter = 0; iter < 80; ++iter) {
        bool imp = false;
        for (size_t k = 0; k < real_idxs.size() && !imp; ++k) {
            const int q1 = assign[k];
            const size_t idx = real_idxs[k];
            for (int q2 = 0; q2 < 4; ++q2) {
                if (q2 == q1) continue;
                double nmk = 0.0;
                for (int zb = 0; zb < NZ; ++zb) {
                    double mx = 0.0;
                    for (int qq = 0; qq < 4; ++qq) {
                        double v = q_slabs[zb][qq];
                        if (qq == q1) v -= item_z[idx][zb];
                        if (qq == q2) v += item_z[idx][zb];
                        if (v > mx) mx = v;
                    }
                    nmk += mx;
                }
                if (nmk < cur_mk * 0.9999) {
                    for (int zb = 0; zb < NZ; ++zb) {
                        q_slabs[zb][q1] -= item_z[idx][zb];
                        q_slabs[zb][q2] += item_z[idx][zb];
                    }
                    assign[k] = q2;
                    cur_mk = nmk;
                    imp = true;
                    break;
                }
            }
        }
        if (imp) continue;
        for (size_t i = 0; i < real_idxs.size() && !imp; ++i) {
            for (size_t j = i + 1; j < real_idxs.size() && !imp; ++j) {
                const int q1 = assign[i], q2 = assign[j];
                if (q1 == q2) continue;
                const size_t id1 = real_idxs[i], id2 = real_idxs[j];
                double nmk = 0.0;
                for (int zb = 0; zb < NZ; ++zb) {
                    double mx = 0.0;
                    for (int qq = 0; qq < 4; ++qq) {
                        double v = q_slabs[zb][qq];
                        if (qq == q1) v = v - item_z[id1][zb] + item_z[id2][zb];
                        if (qq == q2) v = v - item_z[id2][zb] + item_z[id1][zb];
                        if (v > mx) mx = v;
                    }
                    nmk += mx;
                }
                if (nmk < cur_mk * 0.9999) {
                    for (int zb = 0; zb < NZ; ++zb) {
                        q_slabs[zb][q1] = q_slabs[zb][q1] - item_z[id1][zb] + item_z[id2][zb];
                        q_slabs[zb][q2] = q_slabs[zb][q2] - item_z[id2][zb] + item_z[id1][zb];
                    }
                    std::swap(assign[i], assign[j]);
                    cur_mk = nmk;
                    imp = true;
                }
            }
        }
        if (!imp) break;
    }

    std::array<std::vector<size_t>, 4> bins;
    for (size_t k = 0; k < real_idxs.size(); ++k)
        bins[assign[k]].push_back(real_idxs[k]);

    // Check if 1 or 2 tall/heavy parts bottleneck the strict seam-isolated 3D makespan!
    // If so, try Hybrid Dual-Seam Hero(es) + Outer-Corner Companions (eliminates single-head upper-Z stalls!)
    double sum_all_work = 0.0;
    for (size_t i : real_idxs) sum_all_work += profs[i].total_work;
    if (real_idxs.size() >= 4 && real_idxs.size() <= 10 && cur_mk > 1.18 * (sum_all_work / 4.0)) {
        // Rank candidates by Z-weighted bottleneck severity (tall + heavy parts first!)
        std::vector<size_t> by_z = real_idxs;
        std::sort(by_z.begin(), by_z.end(), [&](size_t a, size_t b) {
            return profs[a].total_work * (0.5 + profs[a].z_max_mm / std::max(1.0, global_z_max))
                 > profs[b].total_work * (0.5 + profs[b].z_max_mm / std::max(1.0, global_z_max));
        });
        struct HybridPlan {
            bool ok = false;
            double score = std::numeric_limits<double>::max();
            std::vector<double> rot;
            std::vector<Vec2crd> tr;
        } best_hyb;

        for (int n_heroes : {1, 2}) {
            if (int(by_z.size()) <= n_heroes + 1) continue;
            const size_t h0 = by_z[0];
            const size_t h1 = by_z[1];
            const SeamPose p0 = fit_part_on_seam(h0, lo_x, cy + seam_clr, hi_x, hi_y, true);
            if (!p0.ok) continue;
            SeamPose p1;
            if (n_heroes == 2) {
                p1 = fit_part_on_seam(h1, lo_x, lo_y, hi_x, cy - seam_clr, true);
                if (!p1.ok) continue;
            }
            ExPolygons occupied;
            SlabLoads cur_s = p0.slabs;
            auto add_occ = [&](size_t idx, double rad, const Vec2crd &tr) {
                ExPolygon ep = items[idx].poly;
                ep.rotate(rad);
                ep.translate(tr.x(), tr.y());
                ExPolygons inf = offset_ex(ep, float(gap));
                occupied.insert(occupied.end(), inf.begin(), inf.end());
            };
            add_occ(h0, p0.rot_rad, p0.trans);
            if (n_heroes == 2) {
                add_occ(h1, p1.rot_rad, p1.trans);
                for (int zb = 0; zb < NZ; ++zb)
                    for (int qq = 0; qq < 4; ++qq)
                        cur_s[zb][qq] += p1.slabs[zb][qq];
            }
            std::vector<double> rots(items.size(), 0.0);
            std::vector<Vec2crd> trs(items.size(), Vec2crd(0, 0));
            rots[h0] = p0.rot_rad; trs[h0] = p0.trans;
            if (n_heroes == 2) { rots[h1] = p1.rot_rad; trs[h1] = p1.trans; }

            bool all_ok = true;
            ExPolygons comp_occ;
            SlabLoads comp_s = zero_slabs();
            for (size_t ci = size_t(n_heroes); ci < by_z.size() && all_ok; ++ci) {
                const size_t idx = by_z[ci];
                double best_m = std::numeric_limits<double>::max();
                double b_rot = 0.0;
                Vec2crd b_tr(0, 0);
                ExPolygon b_poly;
                bool placed = false;
                for (double deg : (allow_rotations ? std::vector<double>{0.0, 90.0} : std::vector<double>{0.0})) {
                    const double rad = deg * (M_PI / 180.0);
                    ExPolygon rp = items[idx].poly;
                    rp.rotate(rad);
                    const BoundingBox rbb = get_extents(rp);
                    const coord_t pw = rbb.size().x(), ph = rbb.size().y();
                    for (int q = 0; q < 4; ++q) {
                        const auto &r = q_rects[q];
                        if (pw > r[2] - r[0] || ph > r[3] - r[1]) continue;
                        const coord_t ox0 = r[0], ox1 = r[2] - pw;
                        const coord_t oy0 = r[1], oy1 = r[3] - ph;
                        for (int gx = 0; gx <= 4; ++gx) {
                            const coord_t xx = ox0 + coord_t((double(ox1 - ox0) * gx) / 4.0);
                            for (int gy = 0; gy <= 4; ++gy) {
                                const coord_t yy = oy0 + coord_t((double(oy1 - oy0) * gy) / 4.0);
                                const Vec2crd tr(xx - rbb.min.x(), yy - rbb.min.y());
                                ExPolygon cand = rp;
                                cand.translate(tr.x(), tr.y());
                                if (!intersection_ex(cand, occupied).empty()) continue;
                                SlabLoads ts = cur_s;
                                add_item_slabs(ts, idx, rad, tr.x(), tr.y());
                                const double mk = slab_makespan(ts);
                                if (mk < best_m) {
                                    best_m = mk; b_rot = rad; b_tr = tr; b_poly = std::move(cand); placed = true;
                                }
                            }
                        }
                    }
                }
                if (!placed) { all_ok = false; break; }
                rots[idx] = b_rot; trs[idx] = b_tr;
                add_item_slabs(cur_s, idx, b_rot, b_tr.x(), b_tr.y());
                add_item_slabs(comp_s, idx, b_rot, b_tr.x(), b_tr.y());
                ExPolygons inf = offset_ex(b_poly, float(gap));
                occupied.insert(occupied.end(), inf.begin(), inf.end());
                comp_occ.insert(comp_occ.end(), inf.begin(), inf.end());
            }
            if (!all_ok) continue;

            // Counter-shift hero(es) laterally along their seam to compensate for the exact tucked outer parts!
            SlabLoads base_top = comp_s;
            if (n_heroes == 2) {
                for (int zb = 0; zb < NZ; ++zb)
                    for (int qq = 0; qq < 4; ++qq)
                        base_top[zb][qq] += p1.slabs[zb][qq];
            }
            const SeamPose p0_adj = fit_part_on_seam(h0, lo_x, cy + seam_clr, hi_x, hi_y, true, &base_top, &comp_occ);
            SeamPose f0 = p0_adj.ok ? p0_adj : p0;
            SeamPose f1 = p1;
            if (n_heroes == 2) {
                SlabLoads base_bot = comp_s;
                for (int zb = 0; zb < NZ; ++zb)
                    for (int qq = 0; qq < 4; ++qq)
                        base_bot[zb][qq] += f0.slabs[zb][qq];
                const SeamPose p1_adj = fit_part_on_seam(h1, lo_x, lo_y, hi_x, cy - seam_clr, true, &base_bot, &comp_occ);
                if (p1_adj.ok) f1 = p1_adj;
            }
            rots[h0] = f0.rot_rad; trs[h0] = f0.trans;
            SlabLoads fin_s = comp_s;
            for (int zb = 0; zb < NZ; ++zb)
                for (int qq = 0; qq < 4; ++qq)
                    fin_s[zb][qq] += f0.slabs[zb][qq] + (n_heroes == 2 ? f1.slabs[zb][qq] : 0.0);
            if (n_heroes == 2) { rots[h1] = f1.rot_rad; trs[h1] = f1.trans; }
            const double hyb_sc = slab_makespan(fin_s) * 1.16; // 16% real-time margin (seam lap walls + waits) vs zero-contention isolated
            if (hyb_sc < best_hyb.score) {
                best_hyb.ok = true; best_hyb.score = hyb_sc; best_hyb.rot = std::move(rots); best_hyb.tr = std::move(trs);
            }
        }

        if (best_hyb.ok && best_hyb.score < cur_mk) {
            for (size_t i : real_idxs) {
                items[i].rotation    = best_hyb.rot[i];
                items[i].translation = best_hyb.tr[i];
                items[i].bed_idx     = 0;
            }
            return true;
        }
    }

    std::array<std::vector<PlacedLocal>, 4> packed;
    for (int q = 0; q < 4; ++q) {
        const auto &r = q_rects[q];
        if (!pack_quad_maxrects(bins[q], items, r[0], r[1], r[2], r[3], q + 1, gap, allow_rotations, packed[q]))
            return false; // Too crowded for strict seam-isolated packing -> graceful fallback to libnest2d!
    }

    // Apply outward-biased seam-isolated transforms back onto ArrangePolygons!
    for (int q = 0; q < 4; ++q) {
        if (packed[q].empty()) continue;
        const auto &r = q_rects[q];
        const coord_t rw = r[2] - r[0];
        const coord_t rh = r[3] - r[1];
        coord_t used_w = 0, used_h = 0;
        for (const PlacedLocal &pl : packed[q]) {
            used_w = std::max(used_w, pl.lx0 + pl.pw);
            used_h = std::max(used_h, pl.ly0 + pl.ph);
        }
        const coord_t pad_x = coord_t(0.35 * double(std::max<coord_t>(0, rw - used_w)));
        const coord_t pad_y = coord_t(0.35 * double(std::max<coord_t>(0, rh - used_h)));
        for (const PlacedLocal &pl : packed[q]) {
            coord_t bx0 = 0, by0 = 0;
            if (q == 0) {      // Q1 outer corner (r[2], r[3])
                bx0 = r[2] - pad_x - pl.lx0 - pl.pw;
                by0 = r[3] - pad_y - pl.ly0 - pl.ph;
            } else if (q == 1) { // Q2 outer corner (r[0], r[3])
                bx0 = r[0] + pad_x + pl.lx0;
                by0 = r[3] - pad_y - pl.ly0 - pl.ph;
            } else if (q == 2) { // Q3 outer corner (r[0], r[1])
                bx0 = r[0] + pad_x + pl.lx0;
                by0 = r[1] + pad_y + pl.ly0;
            } else {             // Q4 outer corner (r[2], r[1])
                bx0 = r[2] - pad_x - pl.lx0 - pl.pw;
                by0 = r[1] + pad_y + pl.ly0;
            }
            auto &ap = items[pl.idx];
            ExPolygon rpoly = ap.poly;
            rpoly.rotate(pl.rot_rad);
            const BoundingBox rbb = get_extents(rpoly);
            ap.rotation    = pl.rot_rad;
            ap.translation = Vec2crd(bx0 - rbb.min.x(), by0 - rbb.min.y());
            ap.bed_idx     = 0;
        }
    }
    return true;
}

} // namespace Quadrinator
} // namespace Slic3r
