#include "Quadrinator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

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

LayerSplitPlane compute_layer_split(const Layer &layer)
{
    LayerSplitPlane sp;
    sp.layer_id = layer.id();

    const PrintObject *obj = layer.object();
    if (obj == nullptr)
        return sp;

    const PrintObjectConfig &cfg = obj->config();
    sp.bed_cx_mm = cfg.quadrinator_seam_cx.value;
    sp.bed_cy_mm = cfg.quadrinator_seam_cy.value;
    const double delta = std::max(0.0, double(cfg.quadrinator_stagger_delta.value));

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
    // GCode::point_to_gcode computes `unscale(pt) + unscale(shift) - extruder_offset`,
    // so `obj_pt = scale_(bed_mm) - shift + scale_(extruder_offset)`.
    Point shift(0, 0);
    if (!obj->instances().empty())
        shift = obj->instances().front().shift;
    Vec2d ext_off(0.0, 0.0);
    if (obj->print() != nullptr && !obj->print()->config().extruder_offset.values.empty())
        ext_off = obj->print()->config().extruder_offset.values.front();
    const Point eff_shift(shift.x() - scale_(ext_off.x()), shift.y() - scale_(ext_off.y()));

    sp.obj_cx            = scale_(sp.bed_cx_mm) - eff_shift.x();
    sp.obj_cy            = scale_(sp.bed_cy_mm) - eff_shift.y();
    sp.obj_x_split       = scale_(sp.bed_x_split_mm) - eff_shift.x();
    sp.obj_y_split       = scale_(sp.bed_y_split_mm) - eff_shift.y();
    sp.obj_max_reach     = scale_(std::max(1.0, double(cfg.quadrinator_max_reach.value)));
    sp.obj_overlap       = scale_(std::max(0.0, double(cfg.quadrinator_seam_overlap.value)));
    sp.obj_infill_keepout = scale_(std::max(0.0, double(cfg.quadrinator_infill_seam_keepout.value)));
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

    // If `salt > 0`, alternate cleanly among legal owners (ideal for bridges!).
    if (salt > 0)
        return cands[salt % n_cands];

    // Otherwise prefer the quadrant containing the bbox centroid (or minimum intrusion -> sticky chimney owner!).
    const Point ctr = bbox.center();
    const uint8_t q_ctr = classify_point(ctr, sp);
    for (size_t i = 0; i < n_cands; ++i) {
        if (cands[i] == q_ctr)
            return q_ctr;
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

    // Hard hardware reach clamp: leave 0.50 mm margin for infill wall anchoring & perimeter offset!
    const coord_t hard_r = std::max<coord_t>(0, sp.obj_max_reach - scale_(0.50));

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
    const coord_t tiny_r    = std::max<coord_t>(0, sp.obj_max_reach - scale_(0.80));
    const coord_t tiny_span = std::max<coord_t>(scale_(14.0), coord_t(1.9 * double(sp.obj_max_reach)));
    const double  min_area  = double(scale_(0.35)) * double(scale_(0.35));

    // Optional Layer L-1 support geometry to protect seam-crossing bridge spans from mid-air cuts!
    const ExPolygons *prev_lslices = (layer.lower_layer != nullptr && !layer.lower_layer->lslices.empty())
                                   ? &layer.lower_layer->lslices
                                   : nullptr;

    size_t bridge_salt = layer.id();
    for (const Surface &surf : slices.surfaces) {
        const BoundingBox bb = get_extents(surf.expolygon);
        if (!bb.defined)
            continue;

        // Rule 1: Small island (e.g. Benchy chimney, cabin pillar, thin boss) — keep 100% INTACT!
        const coord_t span = std::max(bb.size().x(), bb.size().y());
        if (span <= tiny_span) {
            const uint8_t q_whole = choose_legal_owner(bb, sp, tiny_r, 0);
            if (q_whole >= 1 && q_whole <= 4) {
                out[q_whole - 1].surfaces.emplace_back(surf);
                continue;
            }
        }

        // Fast-path: Check if the surface lies completely inside ONE quadrant's native half-planes!
        const bool crosses_x = (bb.min.x() < sp.obj_x_split && bb.max.x() > sp.obj_x_split);
        const bool crosses_y = (bb.min.y() < sp.obj_y_split && bb.max.y() > sp.obj_y_split);
        if (!crosses_x && !crosses_y) {
            const uint8_t q_nat = classify_point(bb.center(), sp);
            out[q_nat - 1].surfaces.emplace_back(surf);
            continue;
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
    // Reserve 1.50 mm margin for OrcaSlicer's infill-to-wall anchoring / bridge overlap!
    const coord_t safe_r = std::max<coord_t>(0, sp.obj_max_reach - scale_(1.50));
    const double min_area = double(scale_(0.25)) * double(scale_(0.25));

    // 1) Bridge / Internal Bridge protection: keep 100% WHOLE whenever a quadrant can reach it!
    if (surface_meta.is_bridge()) {
        const uint8_t q_br = choose_legal_owner(bb, sp, safe_r, layer.id() + idx_salt + 1);
        if (q_br >= 1 && q_br <= 4) {
            result.emplace_back(q_br, expoly);
            return result;
        }
    }

    // 2) Fast-path: non-crossing fill island belongs 100% to its native quadrant.
    const bool crosses_x = (bb.min.x() < sp.obj_x_split && bb.max.x() > sp.obj_x_split);
    const bool crosses_y = (bb.min.y() < sp.obj_y_split && bb.max.y() > sp.obj_y_split);
    if (!crosses_x && !crosses_y) {
        result.emplace_back(classify_point(bb.center(), sp), expoly);
        return result;
    }

    // 3) Small infill/surface patch (fits inside max_reach and <= 150 mm^2) -> keep unbroken to avoid extra travels!
    const double small_patch_area = double(scale_(12.0)) * double(scale_(12.0));
    if (expoly.area() <= small_patch_area) {
        const uint8_t q_sm = choose_legal_owner(bb, sp, safe_r, 0);
        if (q_sm >= 1 && q_sm <= 4) {
            result.emplace_back(q_sm, expoly);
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

static std::vector<SplitRun> split_points3_across_planes(
    const Points3         &src_pts,
    bool                   is_closed,
    const LayerSplitPlane &sp)
{
    std::vector<SplitRun> runs;
    if (src_pts.size() < 2)
        return runs;

    // Collect elementary sub-segments cut exactly at obj_x_split and obj_y_split.
    struct SegPiece {
        Point3  a, b;
        uint8_t q;
    };
    std::vector<SegPiece> segs;
    segs.reserve(src_pts.size() + 8);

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
            segs.push_back(SegPiece{a, b, classify_point(mid, sp)});
        }
    }
    if (segs.empty())
        return runs;

    // Group consecutive segments sharing the same quadrant.
    for (const SegPiece &s : segs) {
        if (!runs.empty() && runs.back().q == s.q) {
            runs.back().pts.push_back(s.b);
        } else {
            SplitRun r;
            r.q = s.q;
            r.pts.push_back(s.a);
            r.pts.push_back(s.b);
            runs.push_back(std::move(r));
        }
    }

    // Wrap-merge closed loop if first and last runs belong to the same quadrant!
    if (is_closed && runs.size() >= 2 && runs.front().q == runs.back().q) {
        auto &back = runs.back().pts;
        const auto &front = runs.front().pts;
        back.insert(back.end(), front.begin() + 1, front.end());
        runs.erase(runs.begin());
    }

    for (SplitRun &r : runs)
        r.len_mm = poly3_len_mm(r.pts);

    // Sliver excursion absorption: absorb <= 7.5 mm sandwiched dips & <= 4.5 mm open stubs within hardware reach!
    const coord_t absorb_r = std::max<coord_t>(0, sp.obj_max_reach - scale_(1.0));
    bool changed = true;
    while (changed && runs.size() >= 2) {
        changed = false;
        const size_t nr = runs.size();
        if (nr >= 3) {
            for (size_t i = 0; i < nr; ++i) {
                if (!is_closed && (i == 0 || i + 1 == nr))
                    continue;
                if (runs[i].len_mm > 7.5)
                    continue;
                const size_t ip = (i + nr - 1) % nr;
                const size_t in = (i + 1) % nr;
                if (runs[ip].q == runs[in].q && run_fits_quad(runs[i].pts, runs[ip].q, sp, absorb_r)) {
                    auto &dst = runs[ip].pts;
                    dst.insert(dst.end(), runs[i].pts.begin() + 1, runs[i].pts.end());
                    dst.insert(dst.end(), runs[in].pts.begin() + 1, runs[in].pts.end());
                    runs[ip].len_mm = poly3_len_mm(dst);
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
            if (changed)
                continue;
        }
        if (!is_closed && runs.size() >= 2) {
            if (runs.front().len_mm <= 4.5 && run_fits_quad(runs.front().pts, runs[1].q, sp, absorb_r)) {
                Points3 merged = std::move(runs.front().pts);
                merged.insert(merged.end(), runs[1].pts.begin() + 1, runs[1].pts.end());
                runs[1].pts = std::move(merged);
                runs[1].len_mm = poly3_len_mm(runs[1].pts);
                runs.erase(runs.begin());
                changed = true;
                continue;
            }
            if (runs.back().len_mm <= 4.5 && run_fits_quad(runs.back().pts, runs[runs.size() - 2].q, sp, absorb_r)) {
                auto &dst = runs[runs.size() - 2].pts;
                dst.insert(dst.end(), runs.back().pts.begin() + 1, runs.back().pts.end());
                runs[runs.size() - 2].len_mm = poly3_len_mm(dst);
                runs.pop_back();
                changed = true;
                continue;
            }
        }
    }

    return runs;
}

static void process_perimeter_collection(
    const LayerSplitPlane     &sp,
    ExtrusionEntityCollection &col)
{
    const coord_t safe_r = std::max<coord_t>(0, sp.obj_max_reach - scale_(0.50));
    ExtrusionEntitiesPtr new_entities;
    new_entities.reserve(col.entities.size() * 2);

    for (ExtrusionEntity *ee : col.entities) {
        if (ee == nullptr)
            continue;
        if (auto *sub = dynamic_cast<ExtrusionEntityCollection*>(ee)) {
            process_perimeter_collection(sp, *sub);
            new_entities.push_back(sub);
            continue;
        }

        // Compute bounding box of entity
        Points pts2d;
        ee->collect_points(pts2d);
        BoundingBox bb(pts2d);
        if (!bb.defined) {
            new_entities.push_back(ee);
            continue;
        }

        // Fast-path: doesn't cross split planes OR small loop fitting within max_reach -> keep 100% intact!
        const bool crosses_x = (bb.min.x() < sp.obj_x_split && bb.max.x() > sp.obj_x_split);
        const bool crosses_y = (bb.min.y() < sp.obj_y_split && bb.max.y() > sp.obj_y_split);
        if (!crosses_x && !crosses_y) {
            tag_entity_recursive(ee, classify_point(bb.center(), sp));
            new_entities.push_back(ee);
            continue;
        }
        if (ee->length() <= double(scale_(55.0))) {
            const uint8_t q_sm = choose_legal_owner(bb, sp, safe_r, 0);
            if (q_sm >= 1 && q_sm <= 4) {
                tag_entity_recursive(ee, q_sm);
                new_entities.push_back(ee);
                continue;
            }
        }

        // Split seam-crossing ExtrusionLoop or ExtrusionPath into cleanly tagged open ExtrusionPaths!
        if (auto *loop = dynamic_cast<ExtrusionLoop*>(ee)) {
            // Flatten closed loop paths into one contiguous polyline (preserving primary role/width/height/flow)
            if (loop->paths.empty()) {
                new_entities.push_back(ee);
                continue;
            }
            const ExtrusionPath &tmpl = loop->paths.front();
            Points3 flat;
            for (const ExtrusionPath &lp : loop->paths) {
                if (lp.polyline.points.empty()) continue;
                if (flat.empty())
                    flat.insert(flat.end(), lp.polyline.points.begin(), lp.polyline.points.end());
                else
                    flat.insert(flat.end(), lp.polyline.points.begin() + 1, lp.polyline.points.end());
            }
            auto runs = split_points3_across_planes(flat, true, sp);
            if (runs.size() <= 1) {
                uint8_t q_only = runs.empty() ? classify_point(bb.center(), sp) : runs.front().q;
                tag_entity_recursive(ee, q_only);
                new_entities.push_back(ee);
            } else {
                for (SplitRun &r : runs) {
                    auto *ep = new ExtrusionPath(tmpl.role(), tmpl.mm3_per_mm, tmpl.width, tmpl.height);
                    ep->polyline.points = std::move(r.pts);
                    ep->inset_idx = loop->inset_idx;
                    ep->quad_owner = r.q;
                    new_entities.push_back(ep);
                }
                delete ee;
            }
        } else if (auto *path = dynamic_cast<ExtrusionPath*>(ee)) {
            auto runs = split_points3_across_planes(path->polyline.points, false, sp);
            if (runs.size() <= 1) {
                uint8_t q_only = runs.empty() ? classify_point(bb.center(), sp) : runs.front().q;
                tag_entity_recursive(ee, q_only);
                new_entities.push_back(ee);
            } else {
                for (SplitRun &r : runs) {
                    auto *ep = new ExtrusionPath(*path);
                    ep->polyline.points = std::move(r.pts);
                    ep->quad_owner = r.q;
                    new_entities.push_back(ep);
                }
                delete ee;
            }
        } else if (auto *mp = dynamic_cast<ExtrusionMultiPath*>(ee)) {
            if (mp->paths.empty()) {
                new_entities.push_back(ee);
                continue;
            }
            const ExtrusionPath &tmpl = mp->paths.front();
            Points3 flat;
            for (const ExtrusionPath &sp_p : mp->paths) {
                if (sp_p.polyline.points.empty()) continue;
                if (flat.empty())
                    flat.insert(flat.end(), sp_p.polyline.points.begin(), sp_p.polyline.points.end());
                else
                    flat.insert(flat.end(), sp_p.polyline.points.begin() + 1, sp_p.polyline.points.end());
            }
            auto runs = split_points3_across_planes(flat, false, sp);
            if (runs.size() <= 1) {
                uint8_t q_only = runs.empty() ? classify_point(bb.center(), sp) : runs.front().q;
                tag_entity_recursive(ee, q_only);
                new_entities.push_back(ee);
            } else {
                for (SplitRun &r : runs) {
                    auto *ep = new ExtrusionPath(tmpl.role(), tmpl.mm3_per_mm, tmpl.width, tmpl.height);
                    ep->polyline.points = std::move(r.pts);
                    ep->inset_idx = mp->inset_idx;
                    ep->quad_owner = r.q;
                    new_entities.push_back(ep);
                }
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
    process_perimeter_collection(sp, perimeters);
    process_perimeter_collection(sp, thin_fills);
}

} // namespace Quadrinator
} // namespace Slic3r
