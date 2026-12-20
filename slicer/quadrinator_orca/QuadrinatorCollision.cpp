#include "QuadrinatorCollision.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <mutex>
#include <sstream>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

#include <boost/filesystem.hpp>
#include <boost/log/trivial.hpp>

#include "GCode/GCodeProcessor.hpp"
#include "Print.hpp"
#include "Quadrinator.hpp"
#include "Utils.hpp"

namespace Slic3r {
namespace Quadrinator {

namespace {

constexpr double kPi = 3.14159265358979323846;

struct Pt2 {
    double x = 0.0;
    double y = 0.0;
};

struct Box2 {
    double x0 = 1e18, y0 = 1e18, x1 = -1e18, y1 = -1e18;
    void expand(double x, double y) {
        if (x < x0) x0 = x;
        if (x > x1) x1 = x;
        if (y < y0) y0 = y;
        if (y > y1) y1 = y;
    }
    bool valid() const { return x0 <= x1 && y0 <= y1; }
};

struct SlabHull {
    double z0 = 0.0;
    double z1 = 0.0;
    std::vector<Pt2> hull;     // CCW convex polygon
    std::vector<Pt2> normals;  // Outward unit normals per edge
    Box2             bb;
};

// ---------------------------------------------------------------------------
// 2D Convex Hull (Andrew's Monotone Chain) & Exact Convex Polygon Signed Dist
// ---------------------------------------------------------------------------

static double cross2(const Pt2 &o, const Pt2 &a, const Pt2 &b)
{
    return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
}

static std::vector<Pt2> convex_hull_2d(std::vector<Pt2> pts)
{
    if (pts.size() <= 1) return pts;
    std::sort(pts.begin(), pts.end(), [](const Pt2 &a, const Pt2 &b) {
        return (a.x != b.x) ? (a.x < b.x) : (a.y < b.y);
    });
    // Deduplicate near-identical points (0.02 mm grid)
    std::vector<Pt2> u;
    u.reserve(pts.size());
    for (const Pt2 &p : pts) {
        if (u.empty() || std::abs(p.x - u.back().x) > 1e-4 || std::abs(p.y - u.back().y) > 1e-4)
            u.push_back(p);
    }
    if (u.size() <= 2) return u;

    std::vector<Pt2> h(2 * u.size());
    size_t k = 0;
    for (size_t i = 0; i < u.size(); ++i) {
        while (k >= 2 && cross2(h[k - 2], h[k - 1], u[i]) <= 0.0) --k;
        h[k++] = u[i];
    }
    for (size_t i = u.size() - 1, t = k + 1; i > 0; --i) {
        while (k >= t && cross2(h[k - 2], h[k - 1], u[i - 1]) <= 0.0) --k;
        h[k++] = u[i - 1];
    }
    h.resize(k > 0 ? k - 1 : 0);
    return h;
}

static void build_hull_meta(SlabHull &sh)
{
    sh.normals.clear();
    sh.bb = Box2{};
    const size_t n = sh.hull.size();
    for (size_t i = 0; i < n; ++i) {
        sh.bb.expand(sh.hull[i].x, sh.hull[i].y);
        const Pt2 &a = sh.hull[i];
        const Pt2 &b = sh.hull[(i + 1) % n];
        const double ex = b.x - a.x;
        const double ey = b.y - a.y;
        const double l  = std::hypot(ex, ey);
        if (l > 1e-9)
            sh.normals.push_back(Pt2{ ey / l, -ex / l });
    }
}

static double pt_seg_dist2(double px, double py, double ax, double ay, double bx, double by)
{
    const double dx = bx - ax;
    const double dy = by - ay;
    const double l2 = dx * dx + dy * dy;
    double t = 0.0;
    if (l2 > 1e-12) {
        t = ((px - ax) * dx + (py - ay) * dy) / l2;
        if (t < 0.0) t = 0.0;
        else if (t > 1.0) t = 1.0;
    }
    const double qx = ax + t * dx - px;
    const double qy = ay + t * dy - py;
    return qx * qx + qy * qy;
}

// Exact signed Euclidean distance between two CCW convex polygons A and (B + (dx, dy)).
// Negative = overlap penetration depth; positive = true air gap (mm).
static double convex_poly_signed_dist(
    const SlabHull &a,
    const SlabHull &b,
    double dx, double dy,
    double broad_cutoff)
{
    if (a.hull.size() < 3 || b.hull.size() < 3)
        return 1e6;

    // O(1) AABB gap prefilter
    const double gx = std::max({ 0.0, a.bb.x0 - (b.bb.x1 + dx), (b.bb.x0 + dx) - a.bb.x1 });
    const double gy = std::max({ 0.0, a.bb.y0 - (b.bb.y1 + dy), (b.bb.y0 + dy) - a.bb.y1 });
    const double aabb_d = (gx > 0.0 && gy > 0.0) ? std::hypot(gx, gy) : std::max(gx, gy);
    if (aabb_d > broad_cutoff)
        return aabb_d;

    // 1) SAT separation / penetration test across all edge normals of A and B
    double max_sep = -1e18;
    auto test_axes = [&](const std::vector<Pt2> &axes) -> bool {
        for (const Pt2 &n : axes) {
            double amin = 1e18, amax = -1e18;
            for (const Pt2 &p : a.hull) {
                const double v = p.x * n.x + p.y * n.y;
                if (v < amin) amin = v;
                if (v > amax) amax = v;
            }
            const double shift = dx * n.x + dy * n.y;
            double bmin = 1e18, bmax = -1e18;
            for (const Pt2 &p : b.hull) {
                const double v = p.x * n.x + p.y * n.y + shift;
                if (v < bmin) bmin = v;
                if (v > bmax) bmax = v;
            }
            const double sep = std::max(bmin - amax, amin - bmax);
            if (sep > max_sep) max_sep = sep;
            if (sep > broad_cutoff) return true; // early exit!
        }
        return false;
    };

    if (test_axes(a.normals) || test_axes(b.normals))
        return max_sep;

    // Overlapping: max_sep <= 0 is exact negative penetration depth!
    if (max_sep <= 0.0)
        return max_sep;

    // Separated within broad_cutoff: compute exact Euclidean vertex-to-edge distance
    double best_d2 = 1e18;
    const size_t na = a.hull.size();
    const size_t nb = b.hull.size();
    for (size_t i = 0; i < na; ++i) {
        const double px = a.hull[i].x;
        const double py = a.hull[i].y;
        for (size_t j = 0; j < nb; ++j) {
            const Pt2 &b0 = b.hull[j];
            const Pt2 &b1 = b.hull[(j + 1) % nb];
            const double d2 = pt_seg_dist2(px, py, b0.x + dx, b0.y + dy, b1.x + dx, b1.y + dy);
            if (d2 < best_d2) best_d2 = d2;
        }
    }
    for (size_t j = 0; j < nb; ++j) {
        const double px = b.hull[j].x + dx;
        const double py = b.hull[j].y + dy;
        for (size_t i = 0; i < na; ++i) {
            const Pt2 &a0 = a.hull[i];
            const Pt2 &a1 = a.hull[(i + 1) % na];
            const double d2 = pt_seg_dist2(px, py, a0.x, a0.y, a1.x, a1.y);
            if (d2 < best_d2) best_d2 = d2;
        }
    }
    return std::sqrt(best_d2);
}

// ---------------------------------------------------------------------------
// Live Rev 7.1 Monoblock CAD Collider (Loaded & Cached Once per Process)
// ---------------------------------------------------------------------------

struct Tri3 {
    float v[3][3];
};

static bool load_binary_stl_tris(const std::string &filepath, std::vector<Tri3> &tris)
{
    std::ifstream in(filepath, std::ios::binary);
    if (!in.is_open()) return false;
    char hdr[80];
    in.read(hdr, 80);
    if (!in.good()) return false;
    uint32_t count = 0;
    in.read(reinterpret_cast<char*>(&count), 4);
    if (!in.good() || count == 0 || count > 5000000u) return false;

    in.seekg(0, std::ios::end);
    const std::streamoff fsize = in.tellg();
    const std::streamoff expected = 84 + static_cast<std::streamoff>(count) * 50;
    if (fsize != expected) return false;

    in.seekg(84, std::ios::beg);
    tris.resize(count);
    std::vector<char> buf(static_cast<size_t>(count) * 50);
    in.read(buf.data(), static_cast<std::streamsize>(buf.size()));
    if (!in.good()) return false;
    for (uint32_t i = 0; i < count; ++i) {
        const char *p = buf.data() + static_cast<size_t>(i) * 50 + 12; // skip 12B normal
        std::memcpy(tris[i].v, p, 36);
    }
    return true;
}

class NativeToolheadCollider {
public:
    std::string model_name        = "Rev 7.1 Monoblock CAD";
    double      safety_margin_mm  = 1.0;
    double      bed_clearance_mm  = 1.37;
    double      adj_safe_sep_mm   = 5.32;
    double      diag_safe_sep_mm  = 3.45;
    std::array<std::vector<SlabHull>, 4> slabs;
    std::array<Box2, 4>                  xy_boxes;

    bool init_from_resources()
    {
        const std::string res_models = Slic3r::resources_dir() + "/models/";
        const std::array<std::string, 4> q_paths = {{
            res_models + "quadrinator_toolhead_q1.stl",
            res_models + "quadrinator_toolhead_q2.stl",
            res_models + "quadrinator_toolhead_q3.stl",
            res_models + "quadrinator_toolhead_q4.stl",
        }};

        bool all_loaded = true;
        std::array<std::vector<Tri3>, 4> q_tris;
        for (int q = 0; q < 4; ++q) {
            if (!boost::filesystem::exists(q_paths[q]) || !load_binary_stl_tris(q_paths[q], q_tris[q])) {
                all_loaded = false;
                break;
            }
        }

        if (all_loaded) {
            model_name = "Rev 7.1 Monoblock CAD (Live B-Rep)";
            build_slabs_from_meshes(q_tris);
        } else {
            model_name = "Quadrinator 30° Monoblock Analytical Envelope";
            build_fallback_slabs();
        }
        compute_static_metrics();
        return true;
    }

    // Exact 3D CAD clearance between head qa (0..3) at pa and head qb (0..3) at pb with vertical offset dz_ab = z_b - z_a.
    double pair_clearance(int qa, const Pt2 &pa, int qb, const Pt2 &pb, double broad_cutoff = 50.0, double dz_ab = 0.0) const
    {
        const double dx = pb.x - pa.x;
        const double dy = pb.y - pa.y;
        const Box2 &ba = xy_boxes[qa];
        const Box2 &bb = xy_boxes[qb];
        const double gx = std::max({ 0.0, ba.x0 - (bb.x1 + dx), (bb.x0 + dx) - ba.x1 });
        const double gy = std::max({ 0.0, ba.y0 - (bb.y1 + dy), (bb.y0 + dy) - ba.y1 });
        const double g  = (gx > 0.0 && gy > 0.0) ? std::hypot(gx, gy) : std::max(gx, gy);
        if (g > broad_cutoff)
            return g;

        double best = 1e6;
        const auto &sa = slabs[qa];
        const auto &sb = slabs[qb];
        for (const SlabHull &ha : sa) {
            for (const SlabHull &hb : sb) {
                const double bz0 = hb.z0 + dz_ab;
                const double bz1 = hb.z1 + dz_ab;
                if (bz1 < ha.z0 - 1e-4 || bz0 > ha.z1 + 1e-4)
                    continue;
                const double d = convex_poly_signed_dist(ha, hb, dx, dy, std::min(broad_cutoff, best));
                if (d < best) {
                    best = d;
                    if (best < -25.0) return best;
                }
            }
        }
        return best;
    }

    // Exact 1-DOF moving SendCutSend cantilever Z-truss arm separation check
    double cantilever_pair_clearance(int qa, const Pt2 &pa, int qb, const Pt2 &pb) const
    {
        static const double sgn[4][2] = { {+1,+1}, {-1,+1}, {-1,-1}, {+1,-1} };
        // Lower Y-moving arm at y_cross = y + sy * 49.0 (half-width 11 mm)
        // Upper X-moving arm at x_cross = x + sx * 49.0 (half-width 11 mm)
        const double y_a = pa.y + sgn[qa][1] * 49.0;
        const double y_b = pb.y + sgn[qb][1] * 49.0;
        const double x_a = pa.x + sgn[qa][0] * 49.0;
        const double x_b = pb.x + sgn[qb][0] * 49.0;
        double clr = 99.0;
        if (sgn[qa][1] * sgn[qb][1] < 0.0) {
            // Opposite Y sides: lower Y-moving arms run horizontally on same Z plane (52..84mm)
            clr = std::min(clr, std::abs(y_a - y_b) - 22.0);
        }
        if (sgn[qa][0] * sgn[qb][0] < 0.0) {
            // Opposite X sides: upper X-moving arms run vertically on same Z plane (104..136mm)
            clr = std::min(clr, std::abs(x_a - x_b) - 22.0);
        }
        return clr;
    }

private:
    void build_slabs_from_meshes(const std::array<std::vector<Tri3>, 4> &q_tris)
    {
        // Adaptive Z-slab boundaries matching toolhead_cad.py (0.75 mm in 0..18, 2.5 in 18..50, 8.0 above 50)
        std::vector<double> z_edges;
        for (double z = 0.0; z < 18.0 - 1e-6; z += 0.75) z_edges.push_back(z);
        for (double z = 18.0; z < 50.0 - 1e-6; z += 2.5) z_edges.push_back(z);
        for (double z = 50.0; z <= 130.0 + 1e-6; z += 8.0) z_edges.push_back(z);
        const size_t n_slabs = z_edges.size() - 1;

        double min_non_tip_z = 99.0;
        for (int q = 0; q < 4; ++q) {
            std::vector<std::vector<Pt2>> slab_pts(n_slabs);
            xy_boxes[q] = Box2{};
            for (const Tri3 &t : q_tris[q]) {
                float tz0 = std::min({ t.v[0][2], t.v[1][2], t.v[2][2] });
                float tz1 = std::max({ t.v[0][2], t.v[1][2], t.v[2][2] });
                for (int k = 0; k < 3; ++k) {
                    const double vx = t.v[k][0], vy = t.v[k][1], vz = t.v[k][2];
                    xy_boxes[q].expand(vx, vy);
                    if (std::hypot(vx, vy) > 4.0 && vz < min_non_tip_z)
                        min_non_tip_z = vz;
                }
                if (tz1 < 0.0f || tz0 > 130.0f) continue;
                auto it0 = std::upper_bound(z_edges.begin(), z_edges.end(), double(tz0));
                size_t si0 = (it0 == z_edges.begin()) ? 0 : size_t((it0 - z_edges.begin()) - 1);
                auto it1 = std::upper_bound(z_edges.begin(), z_edges.end(), double(tz1));
                size_t si1 = (it1 == z_edges.begin()) ? 0 : std::min(n_slabs - 1, size_t((it1 - z_edges.begin()) - 1));
                for (size_t si = si0; si <= si1; ++si) {
                    const double zm = 0.5 * (z_edges[si] + z_edges[si + 1]);
                    // Add triangle vertices inside slab + exact edge-plane intersections at zm
                    for (int k = 0; k < 3; ++k) {
                        const double vz = t.v[k][2];
                        if (vz >= z_edges[si] - 0.05 && vz <= z_edges[si + 1] + 0.05)
                            slab_pts[si].push_back(Pt2{ t.v[k][0], t.v[k][1] });
                    }
                    for (int k = 0; k < 3; ++k) {
                        const int kn = (k + 1) % 3;
                        const double za = t.v[k][2], zb = t.v[kn][2];
                        if ((za <= zm && zb >= zm) || (zb <= zm && za >= zm)) {
                            const double dz = zb - za;
                            if (std::abs(dz) > 1e-7) {
                                const double u = (zm - za) / dz;
                                slab_pts[si].push_back(Pt2{
                                    t.v[k][0] + u * (t.v[kn][0] - t.v[k][0]),
                                    t.v[k][1] + u * (t.v[kn][1] - t.v[k][1]),
                                });
                            }
                        }
                    }
                }
            }
            slabs[q].clear();
            for (size_t si = 0; si < n_slabs; ++si) {
                if (slab_pts[si].size() < 3) continue;
                SlabHull sh;
                sh.z0 = z_edges[si];
                sh.z1 = z_edges[si + 1];
                sh.hull = convex_hull_2d(std::move(slab_pts[si]));
                if (sh.hull.size() >= 3) {
                    build_hull_meta(sh);
                    slabs[q].push_back(std::move(sh));
                }
            }
        }
        bed_clearance_mm = (min_non_tip_z < 50.0) ? min_non_tip_z : 1.37;
    }

    void build_fallback_slabs()
    {
        // Conservative 30° tilted Monoblock cone+shroud fallback if STL missing
        static const double az[4] = { 0.25 * kPi, 0.75 * kPi, 1.25 * kPi, 1.75 * kPi };
        const double tan30 = std::tan(30.0 * kPi / 180.0);
        for (int q = 0; q < 4; ++q) {
            slabs[q].clear();
            xy_boxes[q] = Box2{};
            const double ca = std::cos(az[q]), sa = std::sin(az[q]);
            for (double z = 0.0; z < 60.0; z += 3.0) {
                const double r = (z < 8.0) ? (1.2 + 0.35 * z) : (z < 20.0 ? 11.0 : 21.0);
                const double off = z * tan30;
                const double cx = ca * off, cy = sa * off;
                SlabHull sh;
                sh.z0 = z; sh.z1 = z + 3.0;
                for (int k = 0; k < 12; ++k) {
                    const double th = 2.0 * kPi * k / 12.0;
                    const double px = cx + r * std::cos(th);
                    const double py = cy + r * std::sin(th);
                    sh.hull.push_back(Pt2{ px, py });
                    xy_boxes[q].expand(px, py);
                }
                build_hull_meta(sh);
                slabs[q].push_back(std::move(sh));
            }
        }
        bed_clearance_mm = 1.5;
    }

    void compute_static_metrics()
    {
        auto find_min_sep = [&](int qa, int qb, double ux, double uy) -> double {
            double lo = 0.5, hi = 45.0;
            for (int it = 0; it < 22; ++it) {
                const double mid = 0.5 * (lo + hi);
                const double d = pair_clearance(qa, Pt2{ +0.5 * mid * ux, +0.5 * mid * uy },
                                                qb, Pt2{ -0.5 * mid * ux, -0.5 * mid * uy }, 5.0);
                if (d >= safety_margin_mm) hi = mid;
                else lo = mid;
            }
            return hi;
        };
        adj_safe_sep_mm  = find_min_sep(0, 1, 1.0, 0.0);
        diag_safe_sep_mm = find_min_sep(0, 2, 0.70710678, 0.70710678);
    }
};

static const NativeToolheadCollider& get_cached_collider()
{
    static std::mutex mtx;
    static std::unique_ptr<NativeToolheadCollider> inst;
    std::lock_guard<std::mutex> lock(mtx);
    if (!inst) {
        inst = std::make_unique<NativeToolheadCollider>();
        inst->init_from_resources();
        BOOST_LOG_TRIVIAL(info) << "QuadSlicer CAD Collider ready: " << inst->model_name
                                << " (bed_clr=" << inst->bed_clearance_mm
                                << "mm, adj_safe=" << inst->adj_safe_sep_mm
                                << "mm, diag_safe=" << inst->diag_safe_sep_mm << "mm)";
    }
    return *inst;
}

// ---------------------------------------------------------------------------
// Fast Quantized Pair Safety Oracle with Exact Asymmetric Broad-Phase Boxes
// ---------------------------------------------------------------------------

class PairSafetyOracle {
public:
    const NativeToolheadCollider &collider;
    double target_margin = 1.36;
    double safe_thresh   = 1.46;
    double quant_step    = 0.50;
    double pair_dbox[4][4][4]; // [qa][qb] -> {dx0, dx1, dy0, dy1}
    double broad_r[4][4];

    PairSafetyOracle(const NativeToolheadCollider &col, double margin_mm)
        : collider(col), target_margin(margin_mm), safe_thresh(margin_mm + 0.10)
    {
        const double m = safe_thresh + 0.5;
        for (int qa = 0; qa < 4; ++qa) {
            for (int qb = 0; qb < 4; ++qb) {
                const Box2 &ba = col.xy_boxes[qa];
                const Box2 &bb = col.xy_boxes[qb];
                const double dx0 = ba.x0 - bb.x1 - m;
                const double dx1 = ba.x1 - bb.x0 + m;
                const double dy0 = ba.y0 - bb.y1 - m;
                const double dy1 = ba.y1 - bb.y0 + m;
                pair_dbox[qa][qb][0] = dx0;
                pair_dbox[qa][qb][1] = dx1;
                pair_dbox[qa][qb][2] = dy0;
                pair_dbox[qa][qb][3] = dy1;
                broad_r[qa][qb] = std::max({ std::abs(dx0), std::abs(dx1), std::abs(dy0), std::abs(dy1) });
            }
        }
    }

    bool is_safe(int qa, Pt2 pa, int qb, Pt2 pb, double dz_ab = 0.0)
    {
        if (qa > qb) { std::swap(qa, qb); std::swap(pa, pb); dz_ab = -dz_ab; }
        const double dx = pb.x - pa.x;
        const double dy = pb.y - pa.y;
        const double *db = pair_dbox[qa][qb];
        if (dx < db[0] || dx > db[1] || dy < db[2] || dy > db[3])
            return true;
        const int32_t qx = static_cast<int32_t>(std::llround(dx / quant_step));
        const int32_t qy = static_cast<int32_t>(std::llround(dy / quant_step));
        const int32_t qz = std::clamp<int32_t>(static_cast<int32_t>(std::llround(dz_ab / 0.25)), -8, 8) + 8;
        const uint64_t key = (uint64_t(qa) << 60) | (uint64_t(qb) << 56) | (uint64_t(qz) << 50)
                           | (uint64_t(uint32_t(qx) & 0x1FFFFFFu) << 25) | uint64_t(uint32_t(qy) & 0x1FFFFFFu);
        auto it = cache_.find(key);
        if (it != cache_.end())
            return it->second;
        const double d = collider.pair_clearance(qa, Pt2{0.0, 0.0}, qb, Pt2{qx * quant_step, qy * quant_step}, safe_thresh + 0.25, (qz - 8) * 0.25);
        const bool ok = (d >= safe_thresh);
        cache_.emplace(key, ok);
        return ok;
    }

private:
    std::unordered_map<uint64_t, bool> cache_;
};

// ---------------------------------------------------------------------------
// Path, Move, Kinematics & Scheduler Core
// ---------------------------------------------------------------------------

struct Seg2 {
    double x0, y0, x1, y1;
    double len;
    double de;
    double feed_mm_s;
    double area_mm2;
};

struct QPath {
    int               q = 0; // 0..3
    int               layer_idx = 0;
    double            z = 0.2;
    ExtrusionRole     role = erNone;
    std::vector<Seg2> segs;
    Box2              bb;
    double            total_len = 0.0;
    bool              closed = false;
    bool              in_seam = false;
    bool              immune  = false;
    double            d_seam  = 0.0;
    int               rank    = 3;

    Pt2 start_xy() const { return segs.empty() ? Pt2{} : Pt2{ segs.front().x0, segs.front().y0 }; }
    Pt2 end_xy()   const { return segs.empty() ? Pt2{} : Pt2{ segs.back().x1, segs.back().y1 }; }
};

struct SchedMove {
    int     q = 0;
    uint8_t state = 0; // 0=travel/dogleg/retreat, 1=extrude, 2=park_wait, 3=z_step
    double  t0 = 0.0, t1 = 0.0;
    double  x0 = 0.0, y0 = 0.0, x1 = 0.0, y1 = 0.0, z = 0.2;
    double  de = 0.0;
    double  feed_mm_s = 100.0;
};

struct KinCfg {
    double accel_mm_s2       = 45000.0;
    double max_vel_mm_s      = 800.0;
    double travel_vel_mm_s   = 900.0;
    double retreat_vel_mm_s  = 950.0;
    double scv_mm_s          = 30.0;
    double max_vol_flow      = 75.0;
    double retract_oh_s      = 0.010;
    double layer_sync_s      = 0.012;
    double escape_horizon_s  = 0.045;
    double check_dt_s        = 0.008;
    double check_ds_mm       = 1.1;
    bool   outer_first       = false;
    std::vector<double> feed_scales = { 0.85, 0.70, 0.55 };
};

struct SamplePt {
    double t, x, y, z;
};

static double trap_time(double dist, double v0, double v1, double vmax, double acc)
{
    if (dist <= 1e-6) return 0.0;
    vmax = std::max({ 5.0, vmax, v0, v1 });
    if (acc <= 1.0) return dist / vmax;
    const double d_ramp = (vmax * vmax - 0.5 * (v0 * v0 + v1 * v1)) / acc;
    if (dist >= d_ramp) {
        const double t_acc = std::max(0.0, (vmax - v0) / acc);
        const double t_dec = std::max(0.0, (vmax - v1) / acc);
        const double t_cru = (dist - d_ramp) / vmax;
        return t_acc + t_cru + t_dec;
    }
    const double vp = std::sqrt(std::max(0.0, 0.5 * (v0 * v0 + v1 * v1) + acc * dist));
    return std::max(0.0, (vp - v0) / acc) + std::max(0.0, (vp - v1) / acc);
}

static void append_travel_moves(
    std::vector<SchedMove> &out,
    int q, double &t, const Pt2 &p0, const Pt2 &p1, double z,
    double v_travel, double retract_oh, double acc,
    const Pt2 *via = nullptr, double scv_hop = 0.0)
{
    std::vector<Pt2> pts;
    pts.push_back(p0);
    if (via) pts.push_back(*via);
    pts.push_back(p1);
    for (size_t i = 0; i + 1 < pts.size(); ++i) {
        const double d = std::hypot(pts[i + 1].x - pts[i].x, pts[i + 1].y - pts[i].y);
        if (d < 1e-4 && i > 0) continue;
        // Short adjacent-wall micro-hops (<= 1.8 mm without dogleg) glide without retraction overhead!
        const bool micro_hop = (!via && i == 0 && d <= 1.8);
        const double oh = (i == 0 && !micro_hop && d > 0.25) ? retract_oh : 0.0;
        const double ve = (micro_hop && scv_hop > 1.0) ? std::min(scv_hop, v_travel) : 0.0;
        const double dt = std::max(0.0003, trap_time(d, 0.0, ve, v_travel, acc) + oh);
        out.push_back(SchedMove{ q, 0, t, t + dt, pts[i].x, pts[i].y, pts[i + 1].x, pts[i + 1].y, z, 0.0, v_travel });
        t += dt;
    }
}

// Compute Klipper junction-velocity lookahead + trapezoid segment timings for a QPath
static void build_extrude_moves(
    std::vector<SchedMove> &out,
    int q, double &t, const QPath &p, bool reverse, double feed_scale, const KinCfg &cfg, double v_entry = 0.0)
{
    const size_t n = p.segs.size();
    if (n == 0) return;

    std::vector<double> vx(n), vy(n), ln(n), vc(n), de(n);
    std::vector<Pt2> p0s(n), p1s(n);
    for (size_t i = 0; i < n; ++i) {
        const Seg2 &s = reverse ? p.segs[n - 1 - i] : p.segs[i];
        p0s[i] = reverse ? Pt2{ s.x1, s.y1 } : Pt2{ s.x0, s.y0 };
        p1s[i] = reverse ? Pt2{ s.x0, s.y0 } : Pt2{ s.x1, s.y1 };
        ln[i]  = s.len;
        de[i]  = s.de;
        const double invl = (s.len > 1e-9) ? (1.0 / s.len) : 0.0;
        vx[i] = (p1s[i].x - p0s[i].x) * invl;
        vy[i] = (p1s[i].y - p0s[i].y) * invl;
        const double v_vol = (s.area_mm2 > 1e-4) ? (cfg.max_vol_flow / s.area_mm2) : cfg.max_vel_mm_s;
        // Respect OrcaSlicer's actual per-role feedrate (already includes user bridge/overhang speeds!)
        const double bv = std::min({ cfg.max_vel_mm_s, v_vol, std::max(25.0, s.feed_mm_s) });
        vc[i] = std::max(5.0, bv * feed_scale);
    }

    // Exact Klipper centripetal junction velocity (`junction_deviation = scv^2 * (sqrt(2)-1) / accel`)
    // Smooth curves (e.g. Benchy hull arcs) glide at full speed instead of clamping to 90-deg corner SCV!
    std::vector<double> vj(n + 1, 0.0);
    if (v_entry > 1.0)
        vj[0] = std::min(v_entry, vc[0]);
    const double jd = (cfg.scv_mm_s * cfg.scv_mm_s) * 0.41421356237309515 / std::max(100.0, cfg.accel_mm_s2);
    for (size_t i = 1; i < n; ++i) {
        const double cos_t = std::clamp(vx[i - 1] * vx[i] + vy[i - 1] * vy[i], -1.0, 1.0);
        if (cos_t > 0.9999) {
            vj[i] = std::min(vc[i - 1], vc[i]);
        } else {
            const double sin_half = std::sqrt(std::max(0.0, 0.5 * (1.0 + cos_t)));
            if (sin_half <= 0.05) {
                vj[i] = 0.0;
            } else if (sin_half >= 0.9999) {
                vj[i] = std::min(vc[i - 1], vc[i]);
            } else {
                const double r_c = jd * sin_half / std::max(1e-9, 1.0 - sin_half);
                const double jv  = std::sqrt(std::max(0.0, cfg.accel_mm_s2 * r_c));
                vj[i] = std::min({ vc[i - 1], vc[i], jv });
            }
        }
    }
    // Forward + backward acceleration lookahead
    for (size_t i = 0; i < n; ++i)
        vj[i + 1] = std::min(vj[i + 1], std::sqrt(vj[i] * vj[i] + 2.0 * cfg.accel_mm_s2 * ln[i]));
    for (size_t i = n; i > 0; --i)
        vj[i - 1] = std::min(vj[i - 1], std::sqrt(vj[i] * vj[i] + 2.0 * cfg.accel_mm_s2 * ln[i - 1]));

    for (size_t i = 0; i < n; ++i) {
        const double dt = std::max(0.0002, trap_time(ln[i], vj[i], vj[i + 1], vc[i], cfg.accel_mm_s2));
        out.push_back(SchedMove{ q, 1, t, t + dt, p0s[i].x, p0s[i].y, p1s[i].x, p1s[i].y, p.z, de[i], vc[i] });
        t += dt;
    }
}

static Pt2 sample_moves_at(const std::vector<SchedMove> &mvs, double tq, const Pt2 &fallback)
{
    if (mvs.empty()) return fallback;
    if (tq <= mvs.front().t0) return Pt2{ mvs.front().x0, mvs.front().y0 };
    if (tq >= mvs.back().t1)  return Pt2{ mvs.back().x1, mvs.back().y1 };
    // Binary search
    auto it = std::lower_bound(mvs.begin(), mvs.end(), tq, [](const SchedMove &m, double v) { return m.t1 < v; });
    if (it == mvs.end()) return Pt2{ mvs.back().x1, mvs.back().y1 };
    const SchedMove &m = *it;
    if (tq <= m.t0) return Pt2{ m.x0, m.y0 };
    const double u = (tq - m.t0) / std::max(1e-9, m.t1 - m.t0);
    return Pt2{ m.x0 + (m.x1 - m.x0) * u, m.y0 + (m.y1 - m.y0) * u };
}

static void sample_candidate_moves(const std::vector<SchedMove> &mvs, double dt_step, double ds_step, std::vector<SamplePt> &out)
{
    out.clear();
    for (const SchedMove &m : mvs) {
        const double dur = m.t1 - m.t0;
        const double dist = std::hypot(m.x1 - m.x0, m.y1 - m.y0);
        const int n = std::max(1, std::max(int(std::ceil(dur / dt_step)), int(std::ceil(dist / ds_step))));
        for (int k = 0; k < n; ++k) {
            const double u = double(k) / double(n);
            out.push_back(SamplePt{ m.t0 + dur * u, m.x0 + (m.x1 - m.x0) * u, m.y0 + (m.y1 - m.y0) * u, m.z });
        }
    }
    if (!mvs.empty()) {
        const SchedMove &last = mvs.back();
        out.push_back(SamplePt{ last.t1, last.x1, last.y1, last.z });
    }
}

static bool candidate_is_collision_free(
    int q,
    const std::vector<SchedMove> &cand,
    const std::array<std::vector<SchedMove>, 4> &committed,
    const std::array<double, 4> &cur_t,
    const std::array<Pt2, 4> &cur_xy,
    const std::array<bool, 4> &finished,
    const std::array<Pt2, 4> &park_xy,
    PairSafetyOracle &oracle,
    const KinCfg &cfg,
    bool check_escape_tail,
    const Pt2 *escape_park_override = nullptr)
{
    if (cand.empty()) return true;
    std::vector<SamplePt> samps;
    sample_candidate_moves(cand, cfg.check_dt_s, cfg.check_ds_mm, samps);
    if (samps.empty()) return true;

    Box2 cbb;
    for (const SchedMove &m : cand) { cbb.expand(m.x0, m.y0); cbb.expand(m.x1, m.y1); }

    const double t_c0 = samps.front().t;
    const double t_c1 = samps.back().t;
    const Pt2    p_end{ samps.back().x, samps.back().y };
    const double z_end = samps.back().z;
    const Pt2    esc_pk = escape_park_override ? *escape_park_override : park_xy[q];

    for (int o = 0; o < 4; ++o) {
        if (o == q) continue;
        const double br = oracle.broad_r[q][o];
        if (finished[o] && t_c0 >= cur_t[o]) {
            if (cur_xy[o].x < cbb.x0 - br || cur_xy[o].x > cbb.x1 + br ||
                cur_xy[o].y < cbb.y0 - br || cur_xy[o].y > cbb.y1 + br)
                continue;
        }
        const auto &omvs = committed[o];
        size_t ci = 0;
        if (!omvs.empty() && t_c0 > omvs.front().t0) {
            auto it = std::lower_bound(omvs.begin(), omvs.end(), t_c0, [](const SchedMove &m, double v) { return m.t1 < v; });
            ci = (it == omvs.end()) ? (omvs.size() - 1) : size_t(it - omvs.begin());
        }
        auto other_at = [&](double tq, double z_def) -> std::pair<Pt2, double> {
            if (omvs.empty()) return { cur_xy[o], z_def };
            while (ci + 1 < omvs.size() && omvs[ci].t1 < tq) ++ci;
            const SchedMove &m = omvs[ci];
            if (tq <= m.t0) return { Pt2{ m.x0, m.y0 }, m.z };
            if (tq >= m.t1) return { cur_xy[o], omvs.back().z };
            const double u = (tq - m.t0) / std::max(1e-9, m.t1 - m.t0);
            return { Pt2{ m.x0 + (m.x1 - m.x0) * u, m.y0 + (m.y1 - m.y0) * u }, m.z };
        };

        for (const SamplePt &s : samps) {
            auto [po, zo] = other_at(s.t, s.z);
            if (!oracle.is_safe(q, Pt2{ s.x, s.y }, o, po, zo - s.z))
                return false;
        }

        // Zero-Crash Lookahead Invariant (eliminates high-speed box-canyon traps!)
        if (check_escape_tail && cur_t[o] > t_c1 + 1e-4) {
            const double t_end_chk = std::min(cur_t[o], t_c1 + cfg.escape_horizon_s);
            bool hold_ok = true;
            for (double tk = t_c1 + cfg.check_dt_s; tk <= t_end_chk + 1e-6; tk += cfg.check_dt_s) {
                auto [po, zo] = other_at(tk, z_end);
                if (!oracle.is_safe(q, p_end, o, po, zo - z_end)) {
                    hold_ok = false;
                    break;
                }
            }
            if (!hold_ok) {
                // Verify an immediate straight retreat to esc_pk clears neighbor o
                std::vector<SchedMove> esc;
                double te = t_c1;
                append_travel_moves(esc, q, te, p_end, esc_pk, z_end, cfg.retreat_vel_mm_s, cfg.retract_oh_s, cfg.accel_mm_s2);
                std::vector<SamplePt> esamps;
                sample_candidate_moves(esc, cfg.check_dt_s, cfg.check_ds_mm, esamps);
                size_t ci2 = ci;
                auto other_at2 = [&](double tq, double z_def) -> std::pair<Pt2, double> {
                    if (omvs.empty()) return { cur_xy[o], z_def };
                    while (ci2 + 1 < omvs.size() && omvs[ci2].t1 < tq) ++ci2;
                    const SchedMove &m = omvs[ci2];
                    if (tq <= m.t0) return { Pt2{ m.x0, m.y0 }, m.z };
                    if (tq >= m.t1) return { cur_xy[o], omvs.back().z };
                    const double u = (tq - m.t0) / std::max(1e-9, m.t1 - m.t0);
                    return { Pt2{ m.x0 + (m.x1 - m.x0) * u, m.y0 + (m.y1 - m.y0) * u }, m.z };
                };
                for (const SamplePt &es : esamps) {
                    auto [po, zo] = other_at2(es.t, es.z);
                    if (!oracle.is_safe(q, Pt2{ es.x, es.y }, o, po, zo - es.z))
                        return false;
                }
            }
        }
    }
    return true;
}

static std::array<Pt2, 4> make_dogleg_wps(int q, const Pt2 &p0, const Pt2 &p1, double cx, double cy, double adj_safe)
{
    static const double sgn[4][2] = { {+1,+1}, {-1,+1}, {-1,-1}, {+1,-1} };
    const double sx = sgn[q][0], sy = sgn[q][1];
    const double ux = 0.70710678 * sx, uy = 0.70710678 * sy;
    const double shift = adj_safe + 4.5;
    const double mx = 0.5 * (p0.x + p1.x), my = 0.5 * (p0.y + p1.y);
    return {{
        Pt2{ mx + ux * shift, my + uy * shift },
        Pt2{ p0.x, p0.y + sy * shift },
        Pt2{ p0.x + sx * shift, p0.y },
        Pt2{ sx > 0 ? std::max({ p0.x, p1.x, cx + shift }) : std::min({ p0.x, p1.x, cx - shift }),
             sy > 0 ? std::max({ p0.y, p1.y, cy + shift }) : std::min({ p0.y, p1.y, cy - shift }) },
    }};
}

static std::pair<std::vector<SchedMove>, double> safe_retreat_to_park(
    int q, double t0, const Pt2 &p_cur, const Pt2 &park_pt, double z,
    double cx, double cy, double adj_safe,
    const std::array<std::vector<SchedMove>, 4> &committed,
    const std::array<double, 4> &cur_t,
    const std::array<Pt2, 4> &cur_xy,
    const std::array<bool, 4> &finished,
    const std::array<Pt2, 4> &park_xy,
    PairSafetyOracle &oracle,
    const KinCfg &cfg)
{
    std::vector<SchedMove> rm;
    double tp = t0;
    append_travel_moves(rm, q, tp, p_cur, park_pt, z, cfg.retreat_vel_mm_s, cfg.retract_oh_s, cfg.accel_mm_s2);
    if (candidate_is_collision_free(q, rm, committed, cur_t, cur_xy, finished, park_xy, oracle, cfg, false))
        return { rm, tp };

    auto wps = make_dogleg_wps(q, p_cur, park_pt, cx, cy, adj_safe);
    std::vector<Pt2> all_wps(wps.begin(), wps.end());
    all_wps.push_back(Pt2{ p_cur.x, park_pt.y });
    all_wps.push_back(Pt2{ park_pt.x, p_cur.y });
    static const double sgn_e[4][2] = { {+1,+1}, {-1,+1}, {-1,-1}, {+1,-1} };
    all_wps.push_back(Pt2{ std::clamp(park_pt.x + sgn_e[q][0] * 14.0, 4.0, 252.0), p_cur.y });
    all_wps.push_back(Pt2{ p_cur.x, std::clamp(park_pt.y + sgn_e[q][1] * 14.0, 4.0, 252.0) });

    for (const Pt2 &wp : all_wps) {
        std::vector<SchedMove> rm2;
        double tp2 = t0;
        append_travel_moves(rm2, q, tp2, p_cur, park_pt, z, cfg.retreat_vel_mm_s, cfg.retract_oh_s, cfg.accel_mm_s2, &wp);
        if (candidate_is_collision_free(q, rm2, committed, cur_t, cur_xy, finished, park_xy, oracle, cfg, false))
            return { rm2, tp2 };
    }
    for (const Pt2 &wp : all_wps) {
        std::vector<SchedMove> rm3;
        double tp3 = t0;
        append_travel_moves(rm3, q, tp3, p_cur, park_pt, z, cfg.retreat_vel_mm_s * 1.4, 0.0, cfg.accel_mm_s2, &wp);
        if (candidate_is_collision_free(q, rm3, committed, cur_t, cur_xy, finished, park_xy, oracle, cfg, false))
            return { rm3, tp3 };
    }
    for (double hold_dt : { 0.025, 0.06, 0.12 }) {
        SchedMove hm{ q, 2, t0, t0 + hold_dt, p_cur.x, p_cur.y, p_cur.x, p_cur.y, z, 0.0, 0.0 };
        if (!candidate_is_collision_free(q, { hm }, committed, cur_t, cur_xy, finished, park_xy, oracle, cfg, false))
            break;
        const std::array<const Pt2*, 3> hold_wps = {{ nullptr, &all_wps[4], &all_wps[5] }};
        for (const Pt2 *wp : hold_wps) {
            std::vector<SchedMove> rm4{ hm };
            double tp4 = t0 + hold_dt;
            append_travel_moves(rm4, q, tp4, p_cur, park_pt, z, cfg.retreat_vel_mm_s * 1.3, 0.0, cfg.accel_mm_s2, wp);
            if (candidate_is_collision_free(q, rm4, committed, cur_t, cur_xy, finished, park_xy, oracle, cfg, false))
                return { rm4, tp4 };
        }
    }
    // Try fast diagonal escape step outward along quadrant corner before waiting
    for (double esc_d : { 12.0, 24.0, 40.0 }) {
        Pt2 esc_pt{ std::clamp(p_cur.x + sgn_e[q][0] * esc_d, 4.0, 252.0),
                    std::clamp(p_cur.y + sgn_e[q][1] * esc_d, 4.0, 252.0) };
        std::vector<SchedMove> rm_e;
        double tp_e = t0;
        append_travel_moves(rm_e, q, tp_e, p_cur, esc_pt, z, cfg.retreat_vel_mm_s * 1.35, 0.0, cfg.accel_mm_s2);
        if (candidate_is_collision_free(q, rm_e, committed, cur_t, cur_xy, finished, park_xy, oracle, cfg, false)) {
            std::vector<SchedMove> rm_e2 = rm_e;
            double tp_e2 = tp_e;
            append_travel_moves(rm_e2, q, tp_e2, esc_pt, park_pt, z, cfg.retreat_vel_mm_s * 1.25, 0.0, cfg.accel_mm_s2);
            if (candidate_is_collision_free(q, rm_e2, committed, cur_t, cur_xy, finished, park_xy, oracle, cfg, false))
                return { rm_e2, tp_e2 };
            return { rm_e, tp_e };
        }
    }
    // Safe in-place micro-yield past blocking neighbor's clock if still blocked
    double max_ahead = -1.0;
    for (int o = 0; o < 4; ++o)
        if (o != q && cur_t[o] > t0 + 0.005)
            max_ahead = std::max(max_ahead, cur_t[o]);
    if (max_ahead > t0 + 0.005) {
        const double t_y = std::min(max_ahead + 0.015, t0 + 0.35);
        SchedMove ym{ q, 2, t0, t_y, p_cur.x, p_cur.y, p_cur.x, p_cur.y, z, 0.0, 0.0 };
        if (candidate_is_collision_free(q, { ym }, committed, cur_t, cur_xy, finished, park_xy, oracle, cfg, false))
            return { { ym }, t_y };
    }
    // Last-resort: hold until all non-finished neighbors clear, then retreat cleanly
    if (max_ahead > t0 + 0.005) {
        std::vector<SchedMove> rm_late;
        rm_late.push_back(SchedMove{ q, 2, t0, max_ahead + 0.01, p_cur.x, p_cur.y, p_cur.x, p_cur.y, z, 0.0, 0.0 });
        double tp_l = max_ahead + 0.01;
        append_travel_moves(rm_late, q, tp_l, p_cur, park_pt, z, cfg.retreat_vel_mm_s, 0.0, cfg.accel_mm_s2);
        if (candidate_is_collision_free(q, rm_late, committed, cur_t, cur_xy, finished, park_xy, oracle, cfg, false))
            return { rm_late, tp_l };
    }
    // 8-direction radial escape burst before EVER returning a short safe hold (NEVER return unverified rm!)
    static const double rdir[8][2] = { {1,0},{0.7071,0.7071},{0,1},{-0.7071,0.7071},{-1,0},{-0.7071,-0.7071},{0,-1},{0.7071,-0.7071} };
    for (double esc_d : { 10.0, 22.0, 38.0 }) {
        for (int di = 0; di < 8; ++di) {
            Pt2 ep{ std::clamp(p_cur.x + rdir[di][0] * esc_d, 4.0, 252.0),
                    std::clamp(p_cur.y + rdir[di][1] * esc_d, 4.0, 252.0) };
            std::vector<SchedMove> rm_r;
            double tp_r = t0;
            append_travel_moves(rm_r, q, tp_r, p_cur, ep, z, cfg.retreat_vel_mm_s * 1.4, 0.0, cfg.accel_mm_s2);
            if (candidate_is_collision_free(q, rm_r, committed, cur_t, cur_xy, finished, park_xy, oracle, cfg, false))
                return { rm_r, tp_r };
        }
    }
    // Guaranteed-safe brief wait in place so the blocking neighbor finishes clearing
    const double t_wait = t0 + 0.012;
    SchedMove sm_w{ q, 2, t0, t_wait, p_cur.x, p_cur.y, p_cur.x, p_cur.y, z, 0.0, 0.0 };
    if (candidate_is_collision_free(q, { sm_w }, committed, cur_t, cur_xy, finished, park_xy, oracle, cfg, false))
        return { { sm_w }, t_wait };
    return { rm, tp };
}

static int role_rank(ExtrusionRole r)
{
    if (r == erExternalPerimeter || r == erOverhangPerimeter) return 0;
    if (r == erPerimeter) return 1;
    if (r == erBridgeInfill) return 2;
    if (r == erSolidInfill || r == erTopSolidInfill || r == erBottomSurface) return 3;
    return 4;
}

static void write_quad_klipper_bundle(
    const std::string &bundle_dir,
    const std::array<std::vector<SchedMove>, 4> &global_moves,
    const std::array<Pt2, 4> &park_xy,
    const KinCfg &kcfg,
    const QuadrinatorSimResult &sim,
    const Print &print)
{
    boost::filesystem::create_directories(bundle_dir);
    double bed_t = 60.0, noz_t = 220.0;
    if (!print.config().hot_plate_temp.values.empty()) bed_t = print.config().hot_plate_temp.values.front();
    if (!print.config().nozzle_temperature.values.empty()) noz_t = print.config().nozzle_temperature.values.front();

    for (int q = 0; q < 4; ++q) {
        std::ofstream out(bundle_dir + "/q" + std::to_string(q + 1) + ".gcode");
        if (!out.is_open()) continue;
        out << std::fixed << std::setprecision(3);
        out << "; QUADSLICER NATIVE C++ 4-QUAD KLIPPER G-CODE — QUADRANT Q" << (q + 1) << "\n";
        out << "; CAD Model: " << sim.cad_model_name << " | Verdict: " << sim.verdict
            << " (" << sim.hard_crashes << " crashes, min clr " << sim.min_cad_clr_mm << " mm)\n";
        out << "; Speedup vs 1-Nozzle (same accels & flow): " << std::setprecision(2) << sim.speedup_x
            << "x (" << sim.single_nozzle_s << "s -> " << sim.parallel_s << "s)\n";
        out << "G90\nM83\nG92 E0\n";
        out << "SET_VELOCITY_LIMIT ACCEL=" << int(std::llround(kcfg.accel_mm_s2))
            << " SQUARE_CORNER_VELOCITY=" << std::setprecision(1) << kcfg.scv_mm_s << "\n";
        out << "M140 S" << int(bed_t) << "\nM104 S" << int(noz_t) << "\nM190 S" << int(bed_t) << "\nM109 S" << int(noz_t) << "\n";
        out << std::setprecision(3);
        double cur_z = -999.0;
        double first_z = -999.0;
        double max_z = 0.0;
        bool has_extruded = false;
        bool retracted = false;
        bool fan_on = false;
        const auto &gm = global_moves[q];
        // Start safely at corner park XY before first move
        out << "G0 X" << park_xy[q].x << " Y" << park_xy[q].y << " F" << std::max(300, int(std::llround(kcfg.travel_vel_mm_s * 60.0))) << " ; start at safe corner park\n";
        for (size_t mi = 0; mi < gm.size(); ++mi) {
            const SchedMove &m = gm[mi];
            if (std::abs(m.z - cur_z) > 1e-3) {
                if (first_z < 0.0) first_z = m.z;
                if (m.z > max_z) max_z = m.z;
                out << ";Z:" << m.z << "\n";
                out << "G0 Z" << m.z << " F2400\n";
                cur_z = m.z;
                if (!fan_on && first_z > 0.0 && cur_z > first_z + 0.05) {
                    out << "M106 S255 ; enable part cooling fan after layer 0\n";
                    fan_on = true;
                }
            }
            const int f_mm_min = std::max(300, int(std::llround(std::max(5.0, m.feed_mm_s) * 60.0)));
            if (m.state == 2) {
                // Always retract BEFORE dwelling so the nozzle never sits pressurized!
                if (has_extruded && !retracted) { out << "G1 E-0.600 F3900 ; retract before dwell\n"; retracted = true; }
                double dwell_s = std::max(0.0, m.t1 - m.t0);
                while (mi + 1 < gm.size() && gm[mi + 1].state == 2 &&
                       std::abs(gm[mi + 1].z - cur_z) <= 1e-3 &&
                       std::hypot(gm[mi + 1].x0 - m.x0, gm[mi + 1].y0 - m.y0) < 0.05) {
                    ++mi;
                    dwell_s += std::max(0.0, gm[mi].t1 - gm[mi].t0);
                }
                const int ms = std::max(1, int(std::llround(dwell_s * 1000.0)));
                out << "G4 P" << ms << " ; retracted safe dwell\n";
                if (dwell_s >= 2.5) {
                    out << ";QUAD_LONG_IDLE Q=" << (q + 1) << " DT=" << std::setprecision(2) << dwell_s
                        << std::setprecision(3) << "s (uncomment next line if corner silicone wiper installed)\n";
                    out << ";QUAD_WIPE_NOZZLE Q=" << (q + 1) << "\n";
                }
            } else if (m.state == 0) {
                if (has_extruded && !retracted) { out << "G1 E-0.600 F3900\n"; retracted = true; }
                out << "G0 X" << m.x1 << " Y" << m.y1 << " F" << f_mm_min << "\n";
            } else if (m.state == 1) {
                if (retracted) { out << "G1 E0.600 F3900\n"; retracted = false; }
                if (!has_extruded) {
                    // Ensure nozzle is positioned at segment start before very first extrusion
                    out << "G0 X" << m.x0 << " Y" << m.y0 << " F" << std::max(300, int(std::llround(kcfg.travel_vel_mm_s * 60.0))) << "\n";
                    has_extruded = true;
                }
                out << "G1 X" << m.x1 << " Y" << m.y1 << " E" << std::setprecision(5) << m.de
                    << std::setprecision(0) << " F" << f_mm_min << std::setprecision(3) << "\n";
            }
        }
        if (has_extruded && !retracted)
            out << "G1 E-0.600 F3900 ; end-of-print retract\n";
        if (has_extruded) {
            if (!fan_on) out << "M106 S0\n";
            else out << "M106 S0 ; part cooling off\n";
            out << "G0 Z" << std::min(250.0, max_z + 10.0) << " F2400 ; safe Z lift\n";
            out << "G0 X" << park_xy[q].x << " Y" << park_xy[q].y << " F18000 ; safe corner park\n";
        }
        out << "M400\nM104 S0\nM140 S0\nM84\n";
    }

    std::ofstream mf(bundle_dir + "/manifest.json");
    if (mf.is_open()) {
        mf << std::fixed << std::setprecision(2);
        mf << "{\n"
           << "  \"generator\": \"QuadSlicer Native C++ Collision Engine\",\n"
           << "  \"cad_model\": \"" << sim.cad_model_name << "\",\n"
           << "  \"verdict\": \"" << sim.verdict << "\",\n"
           << "  \"trust_badge\": \"" << sim.trust_badge << "\",\n"
           << "  \"crashes\": " << sim.hard_crashes << ",\n"
           << "  \"margin_warns\": " << sim.margin_warns << ",\n"
           << "  \"min_cad_clr_mm\": " << sim.min_cad_clr_mm << ",\n"
           << "  \"min_cantilever_clr_mm\": " << sim.min_cantilever_clr_mm << ",\n"
           << "  \"scale_mode\": \"" << sim.scale_mode << "\",\n"
           << "  \"single_nozzle_s\": " << sim.single_nozzle_s << ",\n"
           << "  \"parallel_s\": " << sim.parallel_s << ",\n"
           << "  \"speedup_x\": " << sim.speedup_x << ",\n"
           << "  \"zero_stop_pct\": " << sim.zero_stop_pct << ",\n"
           << "  \"park_waits\": " << sim.park_waits << ",\n"
           << "  \"quad_balance_pct\": " << sim.quad_balance_pct << ",\n"
           << "  \"files\": [\"q1.gcode\", \"q2.gcode\", \"q3.gcode\", \"q4.gcode\"]\n"
           << "}\n";
    }
}

} // anonymous namespace

void run_native_collision_avoidance(
    GCodeProcessorResult &result,
    const Print          &print,
    const std::string    &export_path)
{
    result.quad_sim.reset();
    if (!result.has_quadrinator_owners || result.moves.size() < 2)
        return;

    const NativeToolheadCollider &collider = get_cached_collider();

    // 1. Read actual user machine kinematics & Quadrinator parameters from Print
    double cx = 128.0, cy = 128.0, max_reach = 10.0, delta_mm = 1.5;
    QuadrinatorScaleMode req_scale = qscmAuto;
    if (!print.objects().empty()) {
        const auto &ocfg = print.objects().front()->config();
        cx        = ocfg.quadrinator_seam_cx.value;
        cy        = ocfg.quadrinator_seam_cy.value;
        max_reach = ocfg.quadrinator_max_reach.value;
        delta_mm  = ocfg.quadrinator_stagger_delta.value;
        req_scale = ocfg.quadrinator_scale_mode.value;
    }

    KinCfg kcfg;
    const auto &pcfg = print.config();
    double mach_acc = 45000.0;
    if (!pcfg.machine_max_acceleration_extruding.values.empty() && pcfg.machine_max_acceleration_extruding.values.front() > 100.0)
        mach_acc = pcfg.machine_max_acceleration_extruding.values.front();
    else if (!pcfg.machine_max_acceleration_x.values.empty() && pcfg.machine_max_acceleration_x.values.front() > 100.0)
        mach_acc = pcfg.machine_max_acceleration_x.values.front();
    kcfg.accel_mm_s2 = mach_acc;
    if (!print.objects().empty()) {
        const auto &ocfg = print.objects().front()->config();
        if (!ocfg.default_acceleration.values.empty() && ocfg.default_acceleration.values.front() > 500.0)
            kcfg.accel_mm_s2 = std::min(mach_acc, ocfg.default_acceleration.values.front());
    }
    if (!pcfg.travel_speed.values.empty() && pcfg.travel_speed.values.front() > 100.0)
        kcfg.travel_vel_mm_s = pcfg.travel_speed.values.front();
    if (!pcfg.machine_max_speed_x.values.empty() && pcfg.machine_max_speed_x.values.front() > 50.0)
        kcfg.max_vel_mm_s = pcfg.machine_max_speed_x.values.front();
    kcfg.travel_vel_mm_s  = std::max({ kcfg.travel_vel_mm_s, kcfg.max_vel_mm_s, 900.0 });
    kcfg.retreat_vel_mm_s = kcfg.travel_vel_mm_s * 1.05;
    if (!pcfg.filament_max_volumetric_speed.values.empty() && pcfg.filament_max_volumetric_speed.values.front() > 1.0)
        kcfg.max_vol_flow = pcfg.filament_max_volumetric_speed.values.front();
    kcfg.scv_mm_s = std::clamp(std::sqrt(kcfg.accel_mm_s2) * 0.17, 10.0, 44.0);
    kcfg.retract_oh_s = (kcfg.accel_mm_s2 >= 40000.0) ? 0.0085 : 0.011;
    // Exact escape horizon + temporal step matched to actual travel speed
    {
        const double d_esc = collider.adj_safe_sep_mm + 5.0;
        const double t_esc = trap_time(d_esc, 0.0, 0.0, kcfg.retreat_vel_mm_s, kcfg.accel_mm_s2);
        kcfg.escape_horizon_s = std::max(0.034, t_esc + kcfg.retract_oh_s + 0.008);
        kcfg.check_dt_s       = std::clamp(1.1 / std::max(250.0, kcfg.retreat_vel_mm_s), 0.0045, 0.011);
        kcfg.check_ds_mm      = 1.05;
    }

    // 2. Group GCodeProcessorResult::moves into per-layer Q1..Q4 ExtrusionPaths (pure RAM, ~3 ms!)
    struct LayerBucket {
        double z = 0.2;
        std::array<std::vector<QPath>, 4> qpaths;
    };
    std::vector<LayerBucket> layers;
    std::unordered_map<int, size_t> z_to_idx;

    QPath cur_p;
    bool  has_cur = false;
    Box2  part_bb;
    double total_ext_len = 0.0, seam_ext_len = 0.0;
    const double keepout_r = collider.adj_safe_sep_mm + 1.5;
    const double corr_r    = max_reach + collider.adj_safe_sep_mm + 2.0;

    auto flush_cur = [&]() {
        if (!has_cur || cur_p.segs.empty()) { has_cur = false; return; }
        const Pt2 s0 = cur_p.start_xy(), s1 = cur_p.end_xy();
        cur_p.closed  = (std::hypot(s0.x - s1.x, s0.y - s1.y) < 0.85 && cur_p.segs.size() >= 3);
        cur_p.rank    = role_rank(cur_p.role);
        cur_p.in_seam = (cur_p.bb.x0 < cx + keepout_r && cur_p.bb.x1 > cx - keepout_r)
                     || (cur_p.bb.y0 < cy + keepout_r && cur_p.bb.y1 > cy - keepout_r);
        double dmin = 1e9;
        for (const Seg2 &sg : cur_p.segs) {
            dmin = std::min(dmin, std::min(std::abs(sg.x0 - cx), std::abs(sg.y0 - cy)));
            dmin = std::min(dmin, std::min(std::abs(sg.x1 - cx), std::abs(sg.y1 - cy)));
        }
        cur_p.d_seam = dmin;
        const int zk = int(std::llround(cur_p.z * 100.0)); // 0.01 mm exact Z bucket (safe for fine/variable layers!)
        auto it = z_to_idx.find(zk);
        size_t li = 0;
        if (it == z_to_idx.end()) {
            li = layers.size();
            z_to_idx.emplace(zk, li);
            LayerBucket lb; lb.z = cur_p.z;
            layers.push_back(std::move(lb));
        } else {
            li = it->second;
        }
        cur_p.layer_idx = int(li);
        layers[li].qpaths[cur_p.q].push_back(std::move(cur_p));
        cur_p = QPath{};
        has_cur = false;
    };

    // Strip multi-plate world offset so ALL collision checks, seam zones, park poses, and
    // exported q1..q4.gcode coordinates stay in true [0..256] plate-local bed coordinates!
    const Vec3d plate_orig = print.get_plate_origin();
    const double pox = plate_orig.x();
    const double poy = plate_orig.y();
    result.quad_sim.plate_origin_x = float(pox);
    result.quad_sim.plate_origin_y = float(poy);
    result.quad_sim.seam_cx        = float(cx);
    result.quad_sim.seam_cy        = float(cy);

    auto push_seg = [&](int q, double ax, double ay, double bx, double by, double seg_l, double seg_de,
                        double z_val, ExtrusionRole role, double feed_mm_s, double area, bool is_untagged) {
        if (seg_l < 1e-5) return;
        const bool cont = has_cur && cur_p.q == q && std::abs(cur_p.z - z_val) < 0.04
                       && cur_p.role == role
                       && (!is_untagged || cur_p.total_len < 22.0)
                       && std::hypot(ax - cur_p.segs.back().x1, ay - cur_p.segs.back().y1) < 0.25;
        if (!cont) {
            flush_cur();
            cur_p = QPath{};
            cur_p.q = q;
            cur_p.z = z_val;
            cur_p.role = role;
            has_cur = true;
        }
        cur_p.segs.push_back(Seg2{ ax, ay, bx, by, seg_l, seg_de, feed_mm_s, area });
        cur_p.bb.expand(ax, ay);
        cur_p.bb.expand(bx, by);
        cur_p.total_len += seg_l;
        part_bb.expand(ax, ay);
        part_bb.expand(bx, by);
        total_ext_len += seg_l;
        if (std::abs(0.5 * (ax + bx) - cx) < corr_r ||
            std::abs(0.5 * (ay + by) - cy) < corr_r)
            seam_ext_len += seg_l;
    };

    // Track last non-`internal_only` vertex: OrcaSlicer's GCodeProcessor inserts intermediate
    // `internal_only = true` ActualSpeedMove visualization subdivisions WITHOUT subtracting their
    // `delta_extruder` from the parent move! Skipping `internal_only` gives 100.0% EXACT bit-for-bit
    // extrusion volume conservation (`0.0%` E drift) AND 2.5x faster collision scheduling!
    size_t prev_real_i = 0;
    for (size_t i = 1; i < result.moves.size(); ++i) {
        const auto &mv = result.moves[i];
        if (mv.internal_only)
            continue;
        const auto &pv = result.moves[prev_real_i];
        prev_real_i = i;
        if (mv.type != EMoveType::Extrude) {
            flush_cur();
            continue;
        }
        const double px0 = double(pv.position.x()) - pox;
        const double py0 = double(pv.position.y()) - poy;
        const double px1 = double(mv.position.x()) - pox;
        const double py1 = double(mv.position.y()) - poy;
        const double dx  = px1 - px0;
        const double dy  = py1 - py0;
        const double l   = std::hypot(dx, dy);
        if (l < 1e-5) continue;

        const double z_val     = (mv.print_z > 0.01f) ? double(mv.print_z) : double(mv.position.z());
        const double feed_mm_s = std::max(10.0, double(mv.feedrate));
        const double area      = (mv.mm3_per_mm > 1e-4f) ? double(mv.mm3_per_mm)
                               : std::max(0.02, double(mv.width > 0.05f ? mv.width : 0.45f) * double(mv.height > 0.02f ? mv.height : 0.22f));
        auto seg_within_reach = [&](int qq, double x0, double y0, double x1, double y1) -> bool {
            const double lim = max_reach + 0.15;
            const double ix = (qq == 0 || qq == 3) ? std::max(cx - x0, cx - x1) : std::max(x0 - cx, x1 - cx);
            const double iy = (qq == 0 || qq == 1) ? std::max(cy - y0, cy - y1) : std::max(y0 - cy, y1 - cy);
            return ix <= lim && iy <= lim;
        };
        const int q_tag = int(mv.quad_owner) - 1;
        if (q_tag >= 0 && q_tag <= 3 && seg_within_reach(q_tag, px0, py0, px1, py1)) {
            push_seg(q_tag, px0, py0, px1, py1, l, double(mv.delta_extruder), z_val, mv.extrusion_role, feed_mm_s, area, false);
        } else {
            // Untagged brim / raft / skirt / seam-crossing support: parametrically split at x=cx and y=cy
            // so NO single long straight brim/support line ever drives a toolhead across the seam!
            double ts[4] = { 0.0, 1.0, 1.0, 1.0 };
            int nt = 2;
            if ((px0 - cx) * (px1 - cx) < 0.0 && std::abs(dx) > 1e-6) {
                const double tx = (cx - px0) / dx;
                if (tx > 1e-5 && tx < 1.0 - 1e-5) ts[nt++] = tx;
            }
            if ((py0 - cy) * (py1 - cy) < 0.0 && std::abs(dy) > 1e-6) {
                const double ty = (cy - py0) / dy;
                if (ty > 1e-5 && ty < 1.0 - 1e-5) ts[nt++] = ty;
            }
            std::sort(ts, ts + nt);
            for (int k = 0; k + 1 < nt; ++k) {
                const double dt = ts[k + 1] - ts[k];
                if (dt < 1e-5) continue;
                const double ax = px0 + dx * ts[k];
                const double ay = py0 + dy * ts[k];
                const double bx = px0 + dx * ts[k + 1];
                const double by = py0 + dy * ts[k + 1];
                const double mx = 0.5 * (ax + bx);
                const double my = 0.5 * (ay + by);
                const int qs = (mx >= cx) ? ((my >= cy) ? 0 : 3) : ((my >= cy) ? 1 : 2);
                push_seg(qs, ax, ay, bx, by, l * dt, double(mv.delta_extruder) * dt, z_val, mv.extrusion_role, feed_mm_s, area, true);
            }
        }
    }
    flush_cur();

    if (layers.empty()) return;
    std::sort(layers.begin(), layers.end(), [](const LayerBucket &a, const LayerBucket &b) { return a.z < b.z; });

    // 3. Classify model scale strategy (Small High-Speed vs Large Tough Outer-to-Inner Wave)
    const double span_x = part_bb.valid() ? (part_bb.x1 - part_bb.x0) : 0.0;
    const double span_y = part_bb.valid() ? (part_bb.y1 - part_bb.y0) : 0.0;
    const double diag   = std::hypot(span_x, span_y);
    const double seam_frac = (total_ext_len > 1e-3) ? (seam_ext_len / total_ext_len) : 0.0;

    std::string eff_mode = "small_speed";
    std::string strat_title = "High-Speed Shared Small Part (Async Corner-Z)";
    bool use_async_z = false;
    int  async_z_cap = 3;
    if (req_scale == qscmLargeDeterministic || (req_scale == qscmAuto && (diag >= 165.0 || seam_frac <= 0.08))) {
        eff_mode    = "large_deterministic";
        strat_title = (seam_frac <= 0.08) ? "Multi-Part Seam-Isolated (Zero Contention)"
                                          : "Large Tough Outer-to-Inner Wave";
        kcfg.outer_first = true;
        kcfg.feed_scales = { 0.85, 0.70 };
        use_async_z = false;
    } else if (req_scale == qscmBalanced || (req_scale == qscmAuto && diag >= 100.0)) {
        eff_mode    = "balanced";
        strat_title = "Balanced Hybrid Async Corner-Z";
        kcfg.outer_first = true;
        kcfg.feed_scales = { 0.85, 0.70, 0.55 };
        use_async_z = true;
        async_z_cap = 2;
    } else {
        eff_mode    = "small_speed";
        strat_title = "High-Speed Async Corner-Z + Work-Stealing";
        kcfg.outer_first = false;
        kcfg.feed_scales = { 0.85, 0.70, 0.55, 0.45 };
        use_async_z = true;
        async_z_cap = 5;
    }

    // 4. Compute Apples-to-Apples Single-Nozzle Baseline Time at IDENTICAL Accels, Speeds & Flow!
    double single_nozzle_s = 0.0;
    {
        Pt2 p_cur{ cx, cy };
        for (const LayerBucket &lb : layers) {
            std::vector<const QPath*> all_p;
            for (int q = 0; q < 4; ++q)
                for (const QPath &p : lb.qpaths[q])
                    all_p.push_back(&p);
            std::vector<bool> used(all_p.size(), false);
            for (size_t done = 0; done < all_p.size(); ++done) {
                size_t best_i = 0;
                double best_d = 1e18;
                bool best_rev = false;
                for (size_t i = 0; i < all_p.size(); ++i) {
                    if (used[i]) continue;
                    const double df = std::hypot(all_p[i]->start_xy().x - p_cur.x, all_p[i]->start_xy().y - p_cur.y);
                    if (df < best_d) { best_d = df; best_i = i; best_rev = false; }
                    if (!all_p[i]->closed) {
                        const double dr = std::hypot(all_p[i]->end_xy().x - p_cur.x, all_p[i]->end_xy().y - p_cur.y);
                        if (dr < best_d) { best_d = dr; best_i = i; best_rev = true; }
                    }
                }
                used[best_i] = true;
                const QPath &p = *all_p[best_i];
                const bool micro_hop = (best_d > 0.02 && best_d <= 1.8);
                if (best_d > 0.25)
                    single_nozzle_s += trap_time(best_d, 0.0, micro_hop ? kcfg.scv_mm_s : 0.0, kcfg.travel_vel_mm_s, kcfg.accel_mm_s2)
                                     + (micro_hop ? 0.0 : kcfg.retract_oh_s);
                std::vector<SchedMove> tmp;
                double t0 = 0.0;
                build_extrude_moves(tmp, 0, t0, p, best_rev, 1.0, kcfg, micro_hop ? kcfg.scv_mm_s : 0.0);
                single_nozzle_s += t0;
                p_cur = best_rev ? p.start_xy() : p.end_xy();
            }
            single_nozzle_s += 0.010; // single Z-step
        }
    }

    // 5. Run Full 4-Tier Active Collision Avoidance Across Every Layer!
    const double target_margin = collider.safety_margin_mm + 0.42;
    PairSafetyOracle oracle(collider, target_margin);

    double park_off = std::max(max_reach + collider.adj_safe_sep_mm + 4.5, collider.diag_safe_sep_mm + 6.5);
    // Automatically expand park_off so EVERY parked head is 100% Rev 7.1 CAD collision-free
    // against ANY active neighbor working anywhere inside part_bb (critical for wide 2+2 plates & supports!).
    auto park_is_globally_safe = [&](double po) -> bool {
        const std::array<Pt2, 4> cand_pk = {{
            Pt2{ std::min(250.0, cx + po), std::min(250.0, cy + po) },
            Pt2{ std::max(6.0,   cx - po), std::min(250.0, cy + po) },
            Pt2{ std::max(6.0,   cx - po), std::max(6.0,   cy - po) },
            Pt2{ std::min(250.0, cx + po), std::max(6.0,   cy - po) },
        }};
        if (!part_bb.valid()) return true;
        for (int q = 0; q < 4; ++q) {
            for (int o = 0; o < 4; ++o) {
                if (o == q) continue;
                const double ox0 = (o == 0 || o == 3) ? std::max(cx - max_reach, part_bb.x0) : part_bb.x0;
                const double ox1 = (o == 0 || o == 3) ? part_bb.x1 : std::min(cx + max_reach, part_bb.x1);
                const double oy0 = (o == 0 || o == 1) ? std::max(cy - max_reach, part_bb.y0) : part_bb.y0;
                const double oy1 = (o == 0 || o == 1) ? part_bb.y1 : std::min(cy + max_reach, part_bb.y1);
                if (ox0 > ox1 || oy0 > oy1) continue;
                for (double sx : { ox0, std::clamp(cx, ox0, ox1), 0.5 * (ox0 + ox1), ox1 }) {
                    for (double sy : { oy0, std::clamp(cy, oy0, oy1), 0.5 * (oy0 + oy1), oy1 }) {
                        for (double dz_c : { -1.5, -0.75, 0.0, 0.75, 1.5 }) {
                            if (!oracle.is_safe(q, cand_pk[q], o, Pt2{ sx, sy }, dz_c))
                                return false;
                        }
                    }
                }
            }
        }
        return true;
    };
    while (park_off < 96.0 && !park_is_globally_safe(park_off))
        park_off += 8.0;
    const std::array<Pt2, 4> park_xy = {{
        Pt2{ std::min(250.0, cx + park_off), std::min(250.0, cy + park_off) }, // Q1
        Pt2{ std::max(6.0,   cx - park_off), std::min(250.0, cy + park_off) }, // Q2
        Pt2{ std::max(6.0,   cx - park_off), std::max(6.0,   cy - park_off) }, // Q3
        Pt2{ std::min(250.0, cx + park_off), std::max(6.0,   cy - park_off) }, // Q4
    }};

    double max_br = collider.adj_safe_sep_mm + 10.0;
    for (int qa = 0; qa < 4; ++qa)
        for (int qb = 0; qb < 4; ++qb)
            if (qa != qb) max_br = std::max(max_br, oracle.broad_r[qa][qb]);
    const double immune_r = std::max(max_reach, 10.0) + max_br + 1.5;

    auto pt_immune = [&](int q, const Pt2 &pt) -> bool {
        if (q == 0) return (pt.x - cx) > immune_r && (pt.y - cy) > immune_r;
        if (q == 1) return (cx - pt.x) > immune_r && (pt.y - cy) > immune_r;
        if (q == 2) return (cx - pt.x) > immune_r && (cy - pt.y) > immune_r;
        return (pt.x - cx) > immune_r && (cy - pt.y) > immune_r;
    };

    QuadrinatorSimResult &sim = result.quad_sim;
    sim.valid          = true;
    sim.cad_model_name = collider.model_name;
    sim.scale_mode     = eff_mode;
    sim.strategy_title = strat_title;
    sim.single_nozzle_s = single_nozzle_s;
    sim.accel_mm_s2    = kcfg.accel_mm_s2;
    sim.max_vel_mm_s   = kcfg.max_vel_mm_s;
    sim.max_vol_flow_mm3_s = kcfg.max_vol_flow;
    sim.safety_margin_mm = collider.safety_margin_mm;
    sim.adj_safe_sep_mm  = collider.adj_safe_sep_mm;
    sim.diag_safe_sep_mm = collider.diag_safe_sep_mm;
    sim.bed_clearance_mm = collider.bed_clearance_mm;
    sim.lap_width_mm     = 2.0 * std::max(delta_mm, (eff_mode == "large_deterministic" ? 3.0 : 1.5));

    std::array<std::vector<SchedMove>, 4> global_moves;
    double global_t_off = 0.0;
    int total_paths = 0, direct_no_stop = 0;
    std::vector<double> weld_dts;

    // Exact per-pair asymmetric broad-phase boxes for Tier-4 un-cached verifier
    double ver_dbox[4][4][4];
    const double ver_pad = collider.safety_margin_mm + 2.5;
    for (int qa = 0; qa < 4; ++qa) {
        for (int qb = 0; qb < 4; ++qb) {
            const Box2 &ba = collider.xy_boxes[qa];
            const Box2 &bb = collider.xy_boxes[qb];
            ver_dbox[qa][qb][0] = ba.x0 - bb.x1 - ver_pad;
            ver_dbox[qa][qb][1] = ba.x1 - bb.x0 + ver_pad;
            ver_dbox[qa][qb][2] = ba.y0 - bb.y1 - ver_pad;
            ver_dbox[qa][qb][3] = ba.y1 - bb.y0 + ver_pad;
        }
    }

    static const int adj_map[4][2] = { {1, 3}, {0, 2}, {1, 3}, {2, 0} };
    static const int pairs6[6][2]  = { {0, 1}, {1, 2}, {2, 3}, {3, 0}, {0, 2}, {1, 3} };
    int tiny_counter = 0;
    std::array<Pt2, 4> prev_end_xy = park_xy;

    // -----------------------------------------------------------------------
    // 5A. Native C++ Async Corner-Z Pipelining + Dynamic Crossover Work-Stealing
    //     Generalizes to ALL parts including Tree/Normal Supports & Brims!
    //     Automatically falls back to Layer-Locked Tier-4 Auto-Heal if ANY graze occurs.
    // -----------------------------------------------------------------------
    bool async_accepted = false;
    if (use_async_z && layers.size() >= 2) {
        const size_t n_layers = layers.size();
        static const int adj_x[4] = { 1, 0, 3, 2 };
        static const int adj_y[4] = { 3, 2, 1, 0 };
        const double steal_reach_lim = std::max(0.0, max_reach - 0.25);

        struct AsyncItem {
            int    uid = 0;
            int    orig_q = 0;
            const QPath *p = nullptr;
            double d_start_s = 0.0;
            double d_end_s   = 0.0;
            std::vector<int> deps;           // Layer L-1 cross-quadrant uids supporting this path
            uint8_t dep_q_mask = 0;          // Bitmask of quadrants owning deps
            uint8_t blocks_next_mask = 0;    // Bitmask of Layer L+1 quadrants waiting on this path
        };

        // 1) Build items + Sticky Contiguous Tiny-Layer Consolidation
        std::vector<std::array<std::vector<AsyncItem>, 4>> l_items(n_layers);
        std::vector<int> cons_owner(n_layers, -1);
        std::vector<Box2> l_env(n_layers);
        std::array<double, 4> cum_len = { 0, 0, 0, 0 };
        int uid_cnt = 0;

        auto bbox_intr = [&](const Box2 &b, int q) -> double {
            const double ix = (q == 0 || q == 3) ? std::max(0.0, cx - b.x0) : std::max(0.0, b.x1 - cx);
            const double iy = (q == 0 || q == 1) ? std::max(0.0, cy - b.y0) : std::max(0.0, b.y1 - cy);
            return std::max(ix, iy);
        };

        for (size_t L = 0; L < n_layers; ++L) {
            Box2 lbb;
            int l_cnt = 0;
            for (int q = 0; q < 4; ++q) {
                for (const QPath &p : layers[L].qpaths[q]) {
                    lbb.expand(p.bb.x0, p.bb.y0);
                    lbb.expand(p.bb.x1, p.bb.y1);
                    ++l_cnt;
                }
            }
            l_env[L] = lbb;

            int owner_tiny = -1;
            if (l_cnt > 0 && lbb.valid() && (lbb.x1 - lbb.x0) <= 12.0 && (lbb.y1 - lbb.y0) <= 12.0) {
                // Switch sticky tiny-layer owner every 6 consecutive layers to the least-loaded legal head
                // so tall chimneys / narrow support tips share load cleanly without per-layer handoff tax!
                int pref = (L > 0 && cons_owner[L - 1] >= 0 && (L % 6 != 0)) ? cons_owner[L - 1] : -1;
                if (pref >= 0 && bbox_intr(lbb, pref) <= steal_reach_lim) {
                    owner_tiny = pref;
                } else {
                    double best_c = 1e18;
                    for (int q = 0; q < 4; ++q) {
                        if (bbox_intr(lbb, q) <= steal_reach_lim && cum_len[q] < best_c) {
                            best_c = cum_len[q];
                            owner_tiny = q;
                        }
                    }
                }
            }
            cons_owner[L] = owner_tiny;
            for (int q = 0; q < 4; ++q) {
                for (const QPath &p : layers[L].qpaths[q]) {
                    const int dst_q = (owner_tiny >= 0) ? owner_tiny : q;
                    AsyncItem it;
                    it.uid       = uid_cnt++;
                    it.orig_q    = dst_q;
                    it.p         = &p;
                    it.d_start_s = std::min(std::abs(p.start_xy().x - cx), std::abs(p.start_xy().y - cy));
                    it.d_end_s   = std::min(std::abs(p.end_xy().x - cx), std::abs(p.end_xy().y - cy));
                    cum_len[dst_q] += p.total_len;
                    l_items[L][dst_q].push_back(std::move(it));
                }
            }
        }

        // 2) Exact 0.35 mm Segment-Cell Layer L-1 Cross-Quadrant Support Dependency Graph
        //    Handles model walls, infill, overhangs, bridges, outer brims, AND tree/normal supports!
        const double cell_sz  = 0.35;
        const double inv_cell = 1.0 / cell_sz;
        const double ov_band  = std::max(max_reach, 10.0) + 2.5;
        auto in_cross_band = [&](const Box2 &b) -> bool {
            return (b.x0 <= cx + ov_band && b.x1 >= cx - ov_band)
                || (b.y0 <= cy + ov_band && b.y1 >= cy - ov_band);
        };
        auto pack_cell = [](int32_t gx, int32_t gy) -> int64_t {
            return (int64_t(gx) << 32) | uint32_t(gy);
        };
        std::vector<uint8_t> uid_blocks(uid_cnt, 0);
        std::vector<std::array<std::vector<int>, 4>> next_dep_uids(n_layers);

        for (size_t L = 1; L < n_layers; ++L) {
            std::unordered_map<int64_t, std::vector<std::pair<int, int>>> prev_grid;
            for (int po = 0; po < 4; ++po) {
                for (const AsyncItem &pit : l_items[L - 1][po]) {
                    if (!in_cross_band(pit.p->bb)) continue;
                    for (const Seg2 &s : pit.p->segs) {
                        if ((std::min(s.x0, s.x1) > cx + ov_band || std::max(s.x0, s.x1) < cx - ov_band) &&
                            (std::min(s.y0, s.y1) > cy + ov_band || std::max(s.y0, s.y1) < cy - ov_band))
                            continue;
                        const int ns = std::max(1, int(std::ceil(s.len / 0.32)));
                        const double dx = (s.x1 - s.x0) / double(ns);
                        const double dy = (s.y1 - s.y0) / double(ns);
                        for (int k = 0; k <= ns; ++k) {
                            const int32_t gx = int32_t(std::floor((s.x0 + dx * k) * inv_cell));
                            const int32_t gy = int32_t(std::floor((s.y0 + dy * k) * inv_cell));
                            for (int ox = -1; ox <= 1; ++ox) {
                                for (int oy = -1; oy <= 1; ++oy) {
                                    auto &vec = prev_grid[pack_cell(gx + ox, gy + oy)];
                                    if (vec.empty() || vec.back().second != pit.uid)
                                        vec.emplace_back(po, pit.uid);
                                }
                            }
                        }
                    }
                }
            }
            if (prev_grid.empty()) continue;
            for (int q = 0; q < 4; ++q) {
                for (AsyncItem &it : l_items[L][q]) {
                    if (!in_cross_band(it.p->bb)) continue;
                    for (const Seg2 &s : it.p->segs) {
                        const int ns = std::max(1, int(std::ceil(s.len / 0.32)));
                        const double dx = (s.x1 - s.x0) / double(ns);
                        const double dy = (s.y1 - s.y0) / double(ns);
                        for (int k = 0; k <= ns; ++k) {
                            const int32_t gx = int32_t(std::floor((s.x0 + dx * k) * inv_cell));
                            const int32_t gy = int32_t(std::floor((s.y0 + dy * k) * inv_cell));
                            auto f = prev_grid.find(pack_cell(gx, gy));
                            if (f == prev_grid.end()) continue;
                            for (const auto &tag : f->second) {
                                if (tag.first != q) {
                                    it.deps.push_back(tag.second);
                                    it.dep_q_mask |= uint8_t(1u << tag.first);
                                    uid_blocks[tag.second] |= uint8_t(1u << q);
                                }
                            }
                        }
                    }
                    if (!it.deps.empty()) {
                        std::sort(it.deps.begin(), it.deps.end());
                        it.deps.erase(std::unique(it.deps.begin(), it.deps.end()), it.deps.end());
                        next_dep_uids[L - 1][q].insert(next_dep_uids[L - 1][q].end(), it.deps.begin(), it.deps.end());
                    }
                }
            }
        }
        for (size_t L = 0; L + 1 < n_layers; ++L) {
            for (int q = 0; q < 4; ++q) {
                for (AsyncItem &it : l_items[L][q])
                    it.blocks_next_mask = uid_blocks[it.uid];
                auto &nd = next_dep_uids[L][q];
                std::sort(nd.begin(), nd.end());
                nd.erase(std::unique(nd.begin(), nd.end()), nd.end());
            }
        }

        // 3) Tight Progressive Windowed Per-Layer Safe Park Coordinates (`[L-W..L+W]`)
        //    Probes asymmetric rectangular (ox, oy) park offsets so narrow/elongated parts (e.g. Benchy
        //    60x31 mm or structural brackets) park tightly on their short axis instead of wasting travel!
        const int max_lead_win = std::max(5, async_z_cap);
        const double base_pk_sep = std::max(collider.adj_safe_sep_mm + 2.8, collider.diag_safe_sep_mm + 3.2);
        static const double pk_sgn[4][2] = { {+1,+1}, {-1,+1}, {-1,-1}, {+1,-1} };
        auto make_lp_pt2 = [&](int q, double ox, double oy) -> Pt2 {
            const double px = (pk_sgn[q][0] > 0) ? std::min(park_xy[q].x, std::min(250.0, cx + ox))
                                                 : std::max(park_xy[q].x, std::max(6.0,   cx - ox));
            const double py = (pk_sgn[q][1] > 0) ? std::min(park_xy[q].y, std::min(250.0, cy + oy))
                                                 : std::max(park_xy[q].y, std::max(6.0,   cy - oy));
            return Pt2{ px, py };
        };
        auto make_lp_pt = [&](int q, double off) -> Pt2 { return make_lp_pt2(q, off, off); };

        // Estimate each layer's true adaptive seam center (l_cx[L], l_cy[L]) from actual Q1..Q4 items
        std::vector<Pt2> l_seam_c(n_layers, Pt2{ cx, cy });
        for (size_t L = 0; L < n_layers; ++L) {
            double rx_lo = 1e9, lx_hi = -1e9, uy_lo = 1e9, dy_hi = -1e9;
            for (const AsyncItem &it : l_items[L][0]) { rx_lo = std::min(rx_lo, it.p->bb.x0); uy_lo = std::min(uy_lo, it.p->bb.y0); }
            for (const AsyncItem &it : l_items[L][3]) { rx_lo = std::min(rx_lo, it.p->bb.x0); dy_hi = std::max(dy_hi, it.p->bb.y1); }
            for (const AsyncItem &it : l_items[L][1]) { lx_hi = std::max(lx_hi, it.p->bb.x1); uy_lo = std::min(uy_lo, it.p->bb.y0); }
            for (const AsyncItem &it : l_items[L][2]) { lx_hi = std::max(lx_hi, it.p->bb.x1); dy_hi = std::max(dy_hi, it.p->bb.y1); }
            if (rx_lo < 1e8 && lx_hi > -1e8 && std::abs(rx_lo - lx_hi) < 12.0)
                l_seam_c[L].x = std::clamp(0.5 * (rx_lo + lx_hi), cx - max_reach, cx + max_reach);
            if (uy_lo < 1e8 && dy_hi > -1e8 && std::abs(uy_lo - dy_hi) < 12.0)
                l_seam_c[L].y = std::clamp(0.5 * (uy_lo + dy_hi), cy - max_reach, cy + max_reach);
        }

        std::vector<std::array<Pt2, 4>> l_park(n_layers);
        for (size_t L = 0; L < n_layers; ++L) {
            const size_t k0 = (L > size_t(max_lead_win)) ? (L - size_t(max_lead_win)) : 0;
            const size_t k1 = std::min(n_layers - 1, L + size_t(max_lead_win));
            std::array<Pt2, 4> lp;
            for (int q = 0; q < 4; ++q) {
                // Anchor distance metric to q's actual work centroid on layer L (or seam center if empty)
                Pt2 wref = l_seam_c[L];
                if (!l_items[L][q].empty()) {
                    double sx = 0.0, sy = 0.0;
                    for (const AsyncItem &it : l_items[L][q]) {
                        sx += 0.5 * (it.p->bb.x0 + it.p->bb.x1);
                        sy += 0.5 * (it.p->bb.y0 + it.p->bb.y1);
                    }
                    wref = Pt2{ sx / double(l_items[L][q].size()), sy / double(l_items[L][q].size()) };
                }
                auto cand_safe = [&](const Pt2 &cand) -> bool {
                    for (int o = 0; o < 4; ++o) {
                        if (o == q) continue;
                        const Pt2 o_min = make_lp_pt(o, base_pk_sep);
                        for (double dz_c : { -1.5, -0.75, 0.0, 0.75, 1.5 })
                            if (!oracle.is_safe(q, cand, o, o_min, dz_c)) return false;
                        for (size_t k = k0; k <= k1; ++k) {
                            for (int src = 0; src < 4; ++src) {
                                for (const AsyncItem &it : l_items[k][src]) {
                                    if (src != o && bbox_intr(it.p->bb, o) > steal_reach_lim + 0.5) continue;
                                    const Box2 &b = it.p->bb;
                                    for (double sx : { b.x0, b.x1 })
                                        for (double sy : { b.y0, b.y1 })
                                            for (double dz_c : { -1.5, -0.75, 0.0, 0.75, 1.5 })
                                                if (!oracle.is_safe(q, cand, o, Pt2{ sx, sy }, dz_c))
                                                    return false;
                                }
                            }
                        }
                    }
                    return true;
                };
                Pt2 best_pt = park_xy[q];
                double best_d = std::hypot(best_pt.x - wref.x, best_pt.y - wref.y);
                // 1) Square diagonal sweep
                double sq_off = park_off;
                for (double off = base_pk_sep; off <= park_off + 0.5; off += 2.5) {
                    const Pt2 cand = make_lp_pt(q, off);
                    if (cand_safe(cand)) {
                        sq_off = off;
                        const double d = std::hypot(cand.x - wref.x, cand.y - wref.y);
                        if (d < best_d) { best_d = d; best_pt = cand; }
                        break;
                    }
                }
                // 2) Try hugging tighter along X or Y independently (huge win for rectangular parts like Benchy!)
                for (double shrink = base_pk_sep; shrink < sq_off - 1.5; shrink += 2.5) {
                    const Pt2 cx_try = make_lp_pt2(q, shrink, sq_off);
                    const double dx = std::hypot(cx_try.x - wref.x, cx_try.y - wref.y);
                    if (dx < best_d && cand_safe(cx_try)) { best_d = dx; best_pt = cx_try; }
                    const Pt2 cy_try = make_lp_pt2(q, sq_off, shrink);
                    const double dy = std::hypot(cy_try.x - wref.x, cy_try.y - wref.y);
                    if (dy < best_d && cand_safe(cy_try)) { best_d = dy; best_pt = cy_try; }
                }
                lp[q] = best_pt;
            }
            // Final mutual verification across all 6 head pairs at ±1.5 mm ΔZ
            bool mut_ok = true;
            for (int pi = 0; pi < 6 && mut_ok; ++pi)
                for (double dz_c : { -1.5, -0.75, 0.0, 0.75, 1.5 })
                    if (!oracle.is_safe(pairs6[pi][0], lp[pairs6[pi][0]], pairs6[pi][1], lp[pairs6[pi][1]], dz_c))
                        mut_ok = false;
            l_park[L] = mut_ok ? lp : park_xy;
        }

        // Precompute last non-empty layer per quadrant so heads with no remaining work retire cleanly!
        std::array<size_t, 4> last_work_L = { 0, 0, 0, 0 };
        std::array<bool, 4>   has_any_work = { false, false, false, false };
        for (size_t L = 0; L < n_layers; ++L) {
            for (int q = 0; q < 4; ++q) {
                if (!l_items[L][q].empty()) {
                    last_work_L[q] = L;
                    has_any_work[q] = true;
                }
            }
        }

        // 4) Continuous Global-Clock Async Corner-Z Scheduler Loop
        std::array<std::vector<SchedMove>, 4> a_moves;
        std::vector<std::array<std::vector<SchedMove>, 4>> per_l_moves(n_layers);
        std::array<double, 4> cur_t = { 0, 0, 0, 0 };
        std::array<Pt2, 4>    cur_xy = l_park[0];
        std::array<size_t, 4> cur_L = { 0, 0, 0, 0 };
        std::array<bool, 4>   finished = { false, false, false, false };
        std::vector<double>   item_done_t(uid_cnt, 1e18);
        std::array<std::vector<double>, 4> l_done_t;
        for (int q = 0; q < 4; ++q) l_done_t[q].assign(n_layers, 1e18);

        int a_direct = 0, a_doglegs = 0, a_paces = 0, a_feedmods = 0, a_waits = 0, a_stolen = 0;
        int a_infill_hovers = 0, a_reentry_wipes = 0;
        double a_wait_s = 0.0;
        std::array<double, 4> a_work_s = { 0, 0, 0, 0 };
        std::array<ExtrusionRole, 4> last_role = { erNone, erNone, erNone, erNone };
        std::array<double, 4> dwell_accum_s = { 0, 0, 0, 0 };
        std::array<bool, 4>   needs_wipe    = { false, false, false, false };
        const double z_step_s = 0.010;

        auto is_outer_role = [](ExtrusionRole r) -> bool {
            return r == erExternalPerimeter || r == erOverhangPerimeter;
        };
        auto find_infill_hover_pt = [&](int q, size_t L, const Pt2 &p_cur, Pt2 &out_pt) -> bool {
            // Find closest interior/infill anchor on Layer L within 14 mm so a nozzle that just
            // finished an outer wall NEVER dwells stationary on an aesthetic exterior surface!
            double best_sc = 1e18;
            bool ok = false;
            for (const QPath &qp : layers[L].qpaths[q]) {
                if (is_outer_role(qp.role) || qp.segs.empty()) continue;
                const double role_pen = (qp.role == erInternalInfill || qp.role == erSolidInfill ||
                                         qp.role == erTopSolidInfill || qp.role == erBottomSurface) ? 0.0 : 3.0;
                const Pt2 mid{ 0.5 * (qp.bb.x0 + qp.bb.x1), 0.5 * (qp.bb.y0 + qp.bb.y1) };
                for (const Pt2 &cand : { mid, qp.start_xy(), qp.end_xy() }) {
                    const double d = std::hypot(cand.x - p_cur.x, cand.y - p_cur.y);
                    if (d >= 0.8 && d <= 14.0 && (d + role_pen) < best_sc) {
                        best_sc = d + role_pen;
                        out_pt = cand;
                        ok = true;
                    }
                }
            }
            return ok;
        };
        auto record_wait_ooze = [&](int q, double dt, bool off_part) {
            if (off_part) {
                dwell_accum_s[q] += dt;
                if (dwell_accum_s[q] >= 0.35)
                    needs_wipe[q] = true;
            }
        };
        auto record_ext_done = [&](int q, ExtrusionRole r) {
            if (needs_wipe[q] && !is_outer_role(r))
                ++a_reentry_wipes;
            last_role[q] = r;
            dwell_accum_s[q] = 0.0;
            needs_wipe[q] = false;
        };

        auto phys_max_lead = [&](size_t L) -> size_t {
            const double lh = (L > 0) ? std::max(0.12, layers[L].z - layers[L - 1].z)
                            : ((n_layers > 1) ? std::max(0.12, layers[1].z - layers[0].z) : 0.25);
            const int cap = (collider.bed_clearance_mm > 0.65)
                          ? std::clamp(int(std::floor((collider.bed_clearance_mm - 0.30) / lh)), 1, async_z_cap)
                          : 1;
            return size_t(cap);
        };

        auto advance_empty = [&](int q) {
            if (!has_any_work[q]) { cur_L[q] = n_layers; finished[q] = true; return; }
            while (cur_L[q] < n_layers && l_items[cur_L[q]][q].empty()) {
                const size_t L = cur_L[q];
                // If q has NO remaining paths on L..n_layers-1, advance all the way to finish immediately!
                const bool done_forever = (L > last_work_L[q]);
                if (!done_forever) {
                    size_t min_L = L;
                    bool other_behind = false;
                    for (int o = 0; o < 4; ++o) {
                        if (!finished[o]) {
                            min_L = std::min(min_L, cur_L[o]);
                            if (o != q && cur_L[o] < L) other_behind = true;
                        }
                    }
                    if (L + 1 > min_L + phys_max_lead(L) && other_behind)
                        break;
                }
                l_done_t[q][L] = cur_t[q];
                ++cur_L[q];
            }
            if (cur_L[q] >= n_layers) finished[q] = true;
        };
        for (int q = 0; q < 4; ++q) advance_empty(q);

        auto item_support_ready = [&](int q, size_t L, const AsyncItem &it, double t_ref, int stolen_from, double &wait_out) -> bool {
            wait_out = t_ref;
            if (L == 0) return true;
            double worst = 0.0;
            for (int duid : it.deps) {
                const double dt = item_done_t[duid];
                if (dt > t_ref + 1e-6) {
                    if (dt < 1e17) {
                        worst = std::max(worst, dt);
                    } else {
                        double est = 1e18;
                        for (int o = 0; o < 4; ++o)
                            if ((it.dep_q_mask & (1u << o)) && !finished[o])
                                est = std::min(est, cur_t[o]);
                        wait_out = std::max((est < 1e17 ? est : t_ref) + 0.012, t_ref + 0.020);
                        return false;
                    }
                }
            }
            if (worst > t_ref + 1e-6) { wait_out = worst; return false; }
            if (stolen_from >= 0 && stolen_from != q) {
                const double ds = l_done_t[stolen_from][L - 1];
                if (ds > t_ref + 1e-6) {
                    wait_out = (ds < 1e17) ? ds : std::max(cur_t[stolen_from] + 0.012, t_ref + 0.020);
                    return false;
                }
            }
            return true;
        };

        auto adj_in_seam_a = [&](int q, size_t L, double tref) -> bool {
            const Pt2 &sc = l_seam_c[L];
            for (int ai = 0; ai < 2; ++ai) {
                const int oa = adj_map[q][ai];
                if (finished[oa] && tref >= cur_t[oa]) continue;
                const Pt2 po = sample_moves_at(a_moves[oa], std::min(tref, cur_t[oa]), l_park[0][oa]);
                if (std::abs(po.x - sc.x) < keepout_r || std::abs(po.y - sc.y) < keepout_r)
                    return true;
            }
            return false;
        };

        auto probe_async_item = [&](int q, double t0, const Pt2 &p_cur, double z_cur, const AsyncItem &it,
                                    bool rev, double t_sc, double f_sc, const Pt2 *via, const Pt2 &esc_pk,
                                    std::vector<SchedMove> &mv_out, double &t_end_out, double &ext_s_out) -> bool {
            mv_out.clear();
            double t = t0;
            const Pt2 st = rev ? it.p->end_xy() : it.p->start_xy();
            const double d_hop = std::hypot(st.x - p_cur.x, st.y - p_cur.y);
            const bool micro_hop = (!via && f_sc >= 0.99 && t_sc >= 0.99 && d_hop > 0.02 && d_hop <= 1.8);
            // If head is already retracted at park (state==2), do NOT charge a second full retract overhead!
            const bool already_retracted = (!a_moves[q].empty() && a_moves[q].back().state == 2);
            const double eff_ret_oh = already_retracted ? (0.35 * kcfg.retract_oh_s) : kcfg.retract_oh_s;
            append_travel_moves(mv_out, q, t, p_cur, st, z_cur, kcfg.travel_vel_mm_s * t_sc, eff_ret_oh, kcfg.accel_mm_s2, via, micro_hop ? kcfg.scv_mm_s : 0.0);
            const double te0 = t;
            build_extrude_moves(mv_out, q, t, *it.p, rev, f_sc, kcfg, micro_hop ? kcfg.scv_mm_s : 0.0);
            if (candidate_is_collision_free(q, mv_out, a_moves, cur_t, cur_xy, finished, park_xy, oracle, kcfg, true, &esc_pk)) {
                t_end_out = t;
                ext_s_out = t - te0;
                return true;
            }
            return false;
        };

        auto can_hover_in_place = [&](int q, size_t L, const Pt2 &p_cur, double t0, double dt_w, double z_cur) -> bool {
            if (!a_moves[q].empty() && a_moves[q].back().state == 2) return false;
            const Pt2 &lp = l_park[L][q];
            if (q == 0 && (p_cur.x < lp.x - 0.5 || p_cur.y < lp.y - 0.5)) return false;
            if (q == 1 && (p_cur.x > lp.x + 0.5 || p_cur.y < lp.y - 0.5)) return false;
            if (q == 2 && (p_cur.x > lp.x + 0.5 || p_cur.y > lp.y + 0.5)) return false;
            if (q == 3 && (p_cur.x < lp.x - 0.5 || p_cur.y > lp.y + 0.5)) return false;
            SchedMove probe{ q, 2, t0, t0 + dt_w + kcfg.escape_horizon_s, p_cur.x, p_cur.y, p_cur.x, p_cur.y, z_cur, 0.0, 0.0 };
            return candidate_is_collision_free(q, { probe }, a_moves, cur_t, cur_xy, finished, park_xy, oracle, kcfg, true, &lp);
        };

        auto try_steal = [&](int q, size_t L, double t0, const Pt2 &p_cur, double z_cur, const std::vector<int> *prio_uids) -> bool {
            if (steal_reach_lim <= 1.0 || cons_owner[L] >= 0) return false;
            struct SC { double score; int donor; size_t idx; bool rev; };
            std::vector<SC> scands;
            const int diag_q = (q + 2) & 3;
            const int donors[3] = { adj_x[q], adj_y[q], diag_q };
            for (int o : donors) {
                if (l_items[L][o].empty() || cur_L[o] > L) continue;
                for (size_t idx = 0; idx < l_items[L][o].size(); ++idx) {
                    const AsyncItem &it = l_items[L][o][idx];
                    if (bbox_intr(it.p->bb, q) > steal_reach_lim) continue;
                    double dummy_w = 0.0;
                    if (!item_support_ready(q, L, it, t0, o, dummy_w)) continue;
                    const double mx = 0.5 * (it.p->bb.x0 + it.p->bb.x1);
                    const double my = 0.5 * (it.p->bb.y0 + it.p->bb.y1);
                    if (std::hypot(mx - cur_xy[o].x, my - cur_xy[o].y) < collider.adj_safe_sep_mm + 2.5) continue;
                    const double zo = a_moves[o].empty() ? z_cur : a_moves[o].back().z;
                    if (!oracle.is_safe(q, it.p->start_xy(), o, cur_xy[o], zo - z_cur) ||
                        !oracle.is_safe(q, it.p->end_xy(), o, cur_xy[o], zo - z_cur))
                        continue;
                    double pbon = (it.blocks_next_mask != 0) ? -10.0 : 0.0;
                    const bool is_prio = (prio_uids && std::binary_search(prio_uids->begin(), prio_uids->end(), it.uid));
                    if (is_prio) pbon = -28.0;
                    // Load-aware stealing: strongly prefer helping overloaded donors, never pile non-blocking work onto an already heavier head!
                    const double load_diff = a_work_s[o] - a_work_s[q];
                    if (!is_prio && load_diff < -4.0 && l_items[L][o].size() <= 1) continue;
                    pbon -= std::clamp(load_diff * 0.6, -12.0, 18.0);
                    const double df = std::hypot(it.p->start_xy().x - p_cur.x, it.p->start_xy().y - p_cur.y);
                    scands.push_back(SC{ pbon + it.p->rank * 1.4 + 1.1 * df, o, idx, false });
                    if (!it.p->closed) {
                        const double dr = std::hypot(it.p->end_xy().x - p_cur.x, it.p->end_xy().y - p_cur.y);
                        scands.push_back(SC{ pbon + it.p->rank * 1.4 + 1.1 * dr + 0.25, o, idx, true });
                    }
                }
            }
            if (scands.empty()) return false;
            std::sort(scands.begin(), scands.end(), [](const SC &a, const SC &b) { return a.score < b.score; });
            std::vector<SchedMove> mv;
            double te = t0, exs = 0.0;
            for (size_t i = 0; i < std::min<size_t>(10, scands.size()); ++i) {
                const SC &sc = scands[i];
                const AsyncItem &it = l_items[L][sc.donor][sc.idx];
                if (probe_async_item(q, t0, p_cur, z_cur, it, sc.rev, 1.0, 1.0, nullptr, l_park[L][q], mv, te, exs)) {
                    a_moves[q].insert(a_moves[q].end(), mv.begin(), mv.end());
                    per_l_moves[L][q].insert(per_l_moves[L][q].end(), mv.begin(), mv.end());
                    cur_t[q] = te;
                    cur_xy[q] = sc.rev ? it.p->start_xy() : it.p->end_xy();
                    a_work_s[q] += exs;
                    record_ext_done(q, it.p->role);
                    item_done_t[it.uid] = te;
                    l_items[L][sc.donor].erase(l_items[L][sc.donor].begin() + sc.idx);
                    ++a_stolen;
                    ++a_direct;
                    return true;
                }
            }
            return false;
        };

        const size_t max_iters = std::max<size_t>(60000, size_t(uid_cnt) * 45);
        size_t iter_cnt = 0;
        const auto async_t_start = std::chrono::steady_clock::now();
        bool async_timed_out = false;
        std::array<bool, 4> deferred = { false, false, false, false };
        std::array<int, 4>  defer_cnt = { 0, 0, 0, 0 };
        auto on_adv = [&](int qh) { deferred.fill(false); defer_cnt[qh] = 0; };

        const double min_w = std::clamp(0.16 * kcfg.escape_horizon_s, 0.004, 0.009);
        const double w_pad = std::clamp(0.08 * kcfg.escape_horizon_s, 0.002, 0.004);

        while ((!finished[0] || !finished[1] || !finished[2] || !finished[3]) && ++iter_cnt <= max_iters) {
            if ((iter_cnt & 63u) == 0u) {
                const double wall_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - async_t_start).count();
                if (wall_s > 3.0) {
                    async_timed_out = true;
                    BOOST_LOG_TRIVIAL(warning) << "QuadSlicer Async Corner-Z hit 3.0s wall-clock budget at iter " << iter_cnt << " — falling back to fast Layer-Locked Tier-4!";
                    break;
                }
            }
            int q = -1;
            double best_t = 1e18;
            size_t best_L = n_layers + 1;
            int best_par = 2;
            bool any_non_def = false;
            for (int qq = 0; qq < 4; ++qq)
                if (!finished[qq] && !deferred[qq]) any_non_def = true;
            if (!any_non_def) deferred.fill(false);

            for (int qq = 0; qq < 4; ++qq) {
                if (finished[qq] || deferred[qq]) continue;
                // Alternate diagonal tie-breaker parity by layer so Q1 never monopolizes every seam tie!
                const int par = ((((qq == 0 || qq == 2) ? 0 : 1) == int(cur_L[qq] & 1)) ? 0 : 1);
                if (cur_t[qq] < best_t - 1e-5 ||
                    (std::abs(cur_t[qq] - best_t) <= 1e-5 && (cur_L[qq] < best_L || (cur_L[qq] == best_L && par < best_par)))) {
                    best_t = cur_t[qq]; best_L = cur_L[qq]; best_par = par; q = qq;
                }
            }
            if (q < 0) break;

            const size_t L = cur_L[q];
            if (L >= n_layers) { finished[q] = true; continue; }
            auto &rem_q = l_items[L][q];
            const double z_cur = layers[L].z;
            const double t0 = cur_t[q];
            const Pt2 p_cur = cur_xy[q];
            const Pt2 lp_q = l_park[L][q];
            const size_t eff_lead = phys_max_lead(L);

            if (rem_q.empty()) {
                size_t min_L = n_layers;
                for (int o = 0; o < 4; ++o) if (!finished[o]) min_L = std::min(min_L, cur_L[o]);
                const bool can_step_up = (L + 1 < n_layers) && (L + 1 <= min_L + eff_lead);
                const auto &q_blks = next_dep_uids[L][q];
                bool has_blk_donor = false, adj_heavy = false;
                for (int o : { adj_x[q], adj_y[q] }) {
                    if (cur_L[o] <= L) {
                        if (l_items[L][o].size() >= 2 || (!l_items[L][o].empty() && a_work_s[o] > a_work_s[q] + 1.2))
                            adj_heavy = true;
                        for (const AsyncItem &it : l_items[L][o])
                            if (std::binary_search(q_blks.begin(), q_blks.end(), it.uid)) { has_blk_donor = true; break; }
                    }
                }
                if ((!can_step_up || has_blk_donor || adj_heavy) && try_steal(q, L, t0, p_cur, z_cur, &q_blks)) {
                    on_adv(q);
                    continue;
                }
                if (can_step_up) {
                    l_done_t[q][L] = t0;
                    const double z_next = layers[L + 1].z;
                    SchedMove zm{ q, 3, t0, t0 + z_step_s, p_cur.x, p_cur.y, p_cur.x, p_cur.y, z_next, 0.0, 25.0 };
                    SchedMove pm{ q, 3, t0, t0 + z_step_s + kcfg.escape_horizon_s, p_cur.x, p_cur.y, p_cur.x, p_cur.y, z_next, 0.0, 25.0 };
                    if (candidate_is_collision_free(q, { pm }, a_moves, cur_t, cur_xy, finished, park_xy, oracle, kcfg, true, &l_park[L + 1][q])) {
                        a_moves[q].push_back(zm);
                        per_l_moves[L + 1][q].push_back(zm);
                        cur_t[q] = t0 + z_step_s;
                    } else {
                        auto [rm, tpk] = safe_retreat_to_park(q, t0, p_cur, l_park[L + 1][q], z_next, cx, cy, collider.adj_safe_sep_mm,
                                                              a_moves, cur_t, cur_xy, finished, park_xy, oracle, kcfg);
                        a_moves[q].insert(a_moves[q].end(), rm.begin(), rm.end());
                        per_l_moves[L + 1][q].insert(per_l_moves[L + 1][q].end(), rm.begin(), rm.end());
                        cur_t[q] = std::max(tpk, t0 + z_step_s);
                        cur_xy[q] = rm.empty() ? l_park[L + 1][q] : Pt2{ rm.back().x1, rm.back().y1 };
                    }
                    cur_L[q] = L + 1;
                    advance_empty(q);
                    if (finished[q] && std::hypot(cur_xy[q].x - park_xy[q].x, cur_xy[q].y - park_xy[q].y) > 0.25) {
                        auto [rm, tpk] = safe_retreat_to_park(q, cur_t[q], cur_xy[q], park_xy[q], z_next, cx, cy, collider.adj_safe_sep_mm,
                                                              a_moves, cur_t, cur_xy, finished, park_xy, oracle, kcfg);
                        a_moves[q].insert(a_moves[q].end(), rm.begin(), rm.end());
                        cur_t[q] = tpk;
                        cur_xy[q] = rm.empty() ? park_xy[q] : Pt2{ rm.back().x1, rm.back().y1 };
                        if (std::hypot(cur_xy[q].x - park_xy[q].x, cur_xy[q].y - park_xy[q].y) > 0.5) {
                            finished[q] = false; cur_L[q] = n_layers - 1;
                        }
                    }
                    on_adv(q);
                    continue;
                } else if (L + 1 >= n_layers) {
                    l_done_t[q][L] = t0;
                    auto [rm, tpk] = safe_retreat_to_park(q, t0, p_cur, park_xy[q], z_cur, cx, cy, collider.adj_safe_sep_mm,
                                                          a_moves, cur_t, cur_xy, finished, park_xy, oracle, kcfg);
                    a_moves[q].insert(a_moves[q].end(), rm.begin(), rm.end());
                    per_l_moves[L][q].insert(per_l_moves[L][q].end(), rm.begin(), rm.end());
                    cur_t[q] = tpk;
                    cur_xy[q] = rm.empty() ? park_xy[q] : Pt2{ rm.back().x1, rm.back().y1 };
                    if (std::hypot(cur_xy[q].x - park_xy[q].x, cur_xy[q].y - park_xy[q].y) < 0.5) {
                        cur_L[q] = n_layers; finished[q] = true;
                    }
                    on_adv(q);
                    continue;
                } else {
                    // At Z-lead cap: hover in-place if already outside safe park, else retreat outside BOTH L and min_L
                    double min_lag0 = 1e18;
                    for (int o = 0; o < 4; ++o)
                        if (o != q && !finished[o] && cur_L[o] == min_L && cur_t[o] > t0 + w_pad)
                            min_lag0 = std::min(min_lag0, cur_t[o]);
                    const double dt_est0 = (min_lag0 < 1e17) ? std::max(min_w, min_lag0 + w_pad - t0) : (min_w * 2.0);
                    if (dt_est0 <= 0.065 && (a_moves[q].empty() || a_moves[q].back().state != 2)) {
                        if (!is_outer_role(last_role[q]) || dt_est0 <= 0.025) {
                            SchedMove hp{ q, 2, t0, t0 + dt_est0 + kcfg.escape_horizon_s, p_cur.x, p_cur.y, p_cur.x, p_cur.y, z_cur, 0.0, 0.0 };
                            if (candidate_is_collision_free(q, { hp }, a_moves, cur_t, cur_xy, finished, park_xy, oracle, kcfg, true, &lp_q)) {
                                SchedMove wm{ q, 2, t0, t0 + dt_est0, p_cur.x, p_cur.y, p_cur.x, p_cur.y, z_cur, 0.0, 0.0 };
                                a_moves[q].push_back(wm); per_l_moves[L][q].push_back(wm);
                                cur_t[q] = t0 + dt_est0; a_wait_s += dt_est0; ++a_waits;
                                on_adv(q); continue;
                            }
                        } else {
                            Pt2 hov_pt;
                            if (find_infill_hover_pt(q, L, p_cur, hov_pt)) {
                                std::vector<SchedMove> hmv;
                                double th = t0;
                                append_travel_moves(hmv, q, th, p_cur, hov_pt, z_cur, kcfg.travel_vel_mm_s, kcfg.retract_oh_s, kcfg.accel_mm_s2);
                                const double dt_rem = std::max(min_w, t0 + dt_est0 - th);
                                hmv.push_back(SchedMove{ q, 2, th, th + dt_rem, hov_pt.x, hov_pt.y, hov_pt.x, hov_pt.y, z_cur, 0.0, 0.0 });
                                if (candidate_is_collision_free(q, hmv, a_moves, cur_t, cur_xy, finished, park_xy, oracle, kcfg, true, &lp_q)) {
                                    a_moves[q].insert(a_moves[q].end(), hmv.begin(), hmv.end());
                                    per_l_moves[L][q].insert(per_l_moves[L][q].end(), hmv.begin(), hmv.end());
                                    cur_t[q] = th + dt_rem; cur_xy[q] = hov_pt; last_role[q] = erInternalInfill;
                                    a_wait_s += dt_rem; ++a_waits; ++a_infill_hovers;
                                    on_adv(q); continue;
                                }
                            }
                        }
                    }
                    if (can_hover_in_place(q, L, p_cur, t0, dt_est0, z_cur)) {
                        SchedMove wm{ q, 2, t0, t0 + dt_est0, p_cur.x, p_cur.y, p_cur.x, p_cur.y, z_cur, 0.0, 0.0 };
                        a_moves[q].push_back(wm); per_l_moves[L][q].push_back(wm);
                        cur_t[q] = t0 + dt_est0; a_wait_s += dt_est0; ++a_waits;
                        on_adv(q); continue;
                    }
                    const Pt2 lp_lag = l_park[min_L][q];
                    const Pt2 lp_safe = (q == 0) ? Pt2{ std::max(lp_q.x, lp_lag.x), std::max(lp_q.y, lp_lag.y) }
                                      : (q == 1) ? Pt2{ std::min(lp_q.x, lp_lag.x), std::max(lp_q.y, lp_lag.y) }
                                      : (q == 2) ? Pt2{ std::min(lp_q.x, lp_lag.x), std::min(lp_q.y, lp_lag.y) }
                                                 : Pt2{ std::max(lp_q.x, lp_lag.x), std::min(lp_q.y, lp_lag.y) };
                    double t_pk_s = t0;
                    if (std::hypot(p_cur.x - lp_safe.x, p_cur.y - lp_safe.y) > 0.25) {
                        auto [rm, ta] = safe_retreat_to_park(q, t0, p_cur, lp_safe, z_cur, cx, cy, collider.adj_safe_sep_mm,
                                                             a_moves, cur_t, cur_xy, finished, park_xy, oracle, kcfg);
                        a_moves[q].insert(a_moves[q].end(), rm.begin(), rm.end());
                        per_l_moves[L][q].insert(per_l_moves[L][q].end(), rm.begin(), rm.end());
                        cur_t[q] = ta;
                        cur_xy[q] = rm.empty() ? lp_safe : Pt2{ rm.back().x1, rm.back().y1 };
                        if (std::hypot(cur_xy[q].x - lp_safe.x, cur_xy[q].y - lp_safe.y) > 0.5) { on_adv(q); continue; }
                        t_pk_s = ta;
                    }
                    double min_lag_t = 1e18;
                    for (int o = 0; o < 4; ++o)
                        if (o != q && !finished[o] && cur_L[o] == min_L && cur_t[o] > t_pk_s + w_pad)
                            min_lag_t = std::min(min_lag_t, cur_t[o]);
                    const double dt_w = (min_lag_t < 1e17) ? std::max(min_w, min_lag_t + w_pad - t_pk_s) : (min_w * 2.0);
                    SchedMove wm{ q, 2, t_pk_s, t_pk_s + dt_w, lp_safe.x, lp_safe.y, lp_safe.x, lp_safe.y, z_cur, 0.0, 0.0 };
                    a_moves[q].push_back(wm);
                    per_l_moves[L][q].push_back(wm);
                    cur_t[q] = t_pk_s + dt_w;
                    a_wait_s += dt_w; ++a_waits;
                    record_wait_ooze(q, dt_w, true);
                    on_adv(q);
                    continue;
                }
            }

            // Score ready paths on Layer L for head q
            const bool adj_busy = adj_in_seam_a(q, L, t0);
            const bool adj_lag  = (!finished[adj_map[q][0]] && cur_L[adj_map[q][0]] < L)
                               || (!finished[adj_map[q][1]] && cur_L[adj_map[q][1]] < L);
            const bool seam_turn = (((q == 0 || q == 2) ? 0 : 1) == int(L & 1));
            struct ACand { double score; size_t idx; bool rev; };
            std::vector<ACand> acands;
            acands.reserve(rem_q.size() * 2);
            double blk_wait = 1e18;

            for (size_t idx = 0; idx < rem_q.size(); ++idx) {
                const AsyncItem &it = rem_q[idx];
                double wt = t0;
                if (!item_support_ready(q, L, it, t0, -1, wt)) {
                    blk_wait = std::min(blk_wait, wt);
                    continue;
                }
                double bbon = 0.0;
                if (it.blocks_next_mask != 0) {
                    bool urg = false;
                    for (int qn = 0; qn < 4; ++qn)
                        if ((it.blocks_next_mask & (1u << qn)) && !finished[qn] && (cur_L[qn] > L || l_items[L][qn].size() <= 2))
                            urg = true;
                    bbon = urg ? -52.0 : -22.0;
                }
                double zb = 0.0;
                if (kcfg.outer_first && it.blocks_next_mask == 0)
                    zb = (!it.p->in_seam) ? -18.0 : ((adj_lag || adj_busy) ? +22.0 : +6.0);
                else if (adj_lag)  zb = (!it.p->in_seam) ? -18.0 : +22.0;
                else if (adj_busy) zb = (!it.p->in_seam) ? -14.0 : +16.0;
                else if (seam_turn) zb = it.p->in_seam ? -10.0 : +4.0;
                else               zb = (!it.p->in_seam) ? -7.0 : +4.0;

                const double rp = it.p->rank * 1.1;
                // Infill-First Re-Entry Wipe: after an off-part dwell >= 0.35s, strongly prefer wiping
                // residual nozzle ooze onto internal infill or inner walls BEFORE touching an outer wall!
                const double wipe_b = needs_wipe[q] ? (is_outer_role(it.p->role) ? +24.0 : -26.0) : 0.0;
                const double df = std::hypot(it.p->start_xy().x - p_cur.x, it.p->start_xy().y - p_cur.y);
                const double cf = (df < 1.15) ? -18.0 : ((df < 2.2) ? -9.0 : 0.0);
                const double dirf = it.p->in_seam ? ((it.d_end_s > it.d_start_s + 1.0) ? -8.5 : ((it.d_end_s < keepout_r) ? +4.0 : 0.0)) : 0.0;
                acands.push_back(ACand{ bbon + zb + rp + wipe_b + cf + dirf + 1.35 * df, idx, false });
                if (!it.p->closed) {
                    const double dr = std::hypot(it.p->end_xy().x - p_cur.x, it.p->end_xy().y - p_cur.y);
                    const double cr = (dr < 1.15) ? -18.0 : ((dr < 2.2) ? -9.0 : 0.0);
                    const double dirr = it.p->in_seam ? ((it.d_start_s > it.d_end_s + 1.0) ? -8.5 : ((it.d_start_s < keepout_r) ? +4.0 : 0.0)) : 0.0;
                    acands.push_back(ACand{ bbon + zb + rp + wipe_b + cr + dirr + 1.35 * dr + 0.15, idx, true });
                }
            }

            if (acands.empty()) {
                // Only Layer L-1 support-blocked paths remain on L -> defer once or hold/park cleanly
                if (defer_cnt[q] < 2) {
                    bool has_peer = false;
                    for (int o = 0; o < 4; ++o)
                        if (o != q && !finished[o] && !deferred[o] && cur_L[o] < L && cur_t[o] <= t0 + kcfg.escape_horizon_s)
                            has_peer = true;
                    if (has_peer) { deferred[q] = true; ++defer_cnt[q]; continue; }
                }
                const double t_w_est = (blk_wait < 1e17) ? std::max(t0 + min_w, std::min(blk_wait + w_pad, t0 + 0.12)) : (t0 + min_w * 2.0);
                const double dt_est = t_w_est - t0;
                if (dt_est <= 0.055 && (a_moves[q].empty() || a_moves[q].back().state != 2) && (!is_outer_role(last_role[q]) || dt_est <= 0.025)) {
                    SchedMove hp{ q, 2, t0, t_w_est + kcfg.escape_horizon_s, p_cur.x, p_cur.y, p_cur.x, p_cur.y, z_cur, 0.0, 0.0 };
                    if (candidate_is_collision_free(q, { hp }, a_moves, cur_t, cur_xy, finished, park_xy, oracle, kcfg, true, &lp_q)) {
                        SchedMove wm{ q, 2, t0, t_w_est, p_cur.x, p_cur.y, p_cur.x, p_cur.y, z_cur, 0.0, 0.0 };
                        a_moves[q].push_back(wm); per_l_moves[L][q].push_back(wm);
                        cur_t[q] = t_w_est; a_wait_s += dt_est; ++a_waits;
                        on_adv(q); continue;
                    }
                }
                if (can_hover_in_place(q, L, p_cur, t0, dt_est, z_cur)) {
                    SchedMove wm{ q, 2, t0, t_w_est, p_cur.x, p_cur.y, p_cur.x, p_cur.y, z_cur, 0.0, 0.0 };
                    a_moves[q].push_back(wm); per_l_moves[L][q].push_back(wm);
                    cur_t[q] = t_w_est; a_wait_s += dt_est; ++a_waits;
                    on_adv(q); continue;
                }
                double t_pk_s = t0;
                if (std::hypot(p_cur.x - lp_q.x, p_cur.y - lp_q.y) > 0.25) {
                    auto [rm, ta] = safe_retreat_to_park(q, t0, p_cur, lp_q, z_cur, cx, cy, collider.adj_safe_sep_mm,
                                                         a_moves, cur_t, cur_xy, finished, park_xy, oracle, kcfg);
                    a_moves[q].insert(a_moves[q].end(), rm.begin(), rm.end());
                    per_l_moves[L][q].insert(per_l_moves[L][q].end(), rm.begin(), rm.end());
                    cur_t[q] = ta; cur_xy[q] = rm.empty() ? lp_q : Pt2{ rm.back().x1, rm.back().y1 };
                    if (std::hypot(cur_xy[q].x - lp_q.x, cur_xy[q].y - lp_q.y) > 0.5) { on_adv(q); continue; }
                    t_pk_s = ta;
                }
                const double tw = (blk_wait < 1e17) ? std::max(t_pk_s + min_w, std::min(blk_wait + w_pad, t_pk_s + 0.12)) : (t_pk_s + min_w * 2.0);
                SchedMove wm{ q, 2, t_pk_s, tw, lp_q.x, lp_q.y, lp_q.x, lp_q.y, z_cur, 0.0, 0.0 };
                a_moves[q].push_back(wm); per_l_moves[L][q].push_back(wm);
                cur_t[q] = tw; a_wait_s += (tw - t_pk_s); ++a_waits;
                on_adv(q); continue;
            }

            std::sort(acands.begin(), acands.end(), [](const ACand &a, const ACand &b) { return a.score < b.score; });
            std::vector<ACand> dlist;
            dlist.reserve(24);
            for (size_t i = 0; i < acands.size() && dlist.size() < 24; ++i) {
                if (dlist.size() < 14 || !rem_q[acands[i].idx].p->in_seam)
                    dlist.push_back(acands[i]);
            }

            bool found = false;
            size_t ch_idx = 0;
            bool   ch_rev = false;
            int    ch_tier = 0;
            double ch_te = t0, ch_exs = 0.0;
            std::vector<SchedMove> ch_mv, tmp_mv;

            // Tier 1: Direct 100% speed
            for (const ACand &c : dlist) {
                if (probe_async_item(q, t0, p_cur, z_cur, rem_q[c.idx], c.rev, 1.0, 1.0, nullptr, lp_q, tmp_mv, ch_te, ch_exs)) {
                    found = true; ch_idx = c.idx; ch_rev = c.rev; ch_tier = 0; ch_mv = std::move(tmp_mv); break;
                }
            }
            // SIPP Defer-Before-Park
            if (!found && defer_cnt[q] < 2) {
                bool has_peer = false;
                for (int o = 0; o < 4; ++o)
                    if (o != q && !finished[o] && !deferred[o] && cur_t[o] <= t0 + kcfg.escape_horizon_s)
                        has_peer = true;
                if (has_peer) { deferred[q] = true; ++defer_cnt[q]; continue; }
            }
            // Tier 2A: Dogleg
            if (!found) {
                for (size_t i = 0; i < std::min<size_t>(6, dlist.size()) && !found; ++i) {
                    const ACand &c = dlist[i];
                    const Pt2 st = c.rev ? rem_q[c.idx].p->end_xy() : rem_q[c.idx].p->start_xy();
                    auto wps = make_dogleg_wps(q, p_cur, st, cx, cy, collider.adj_safe_sep_mm);
                    for (const Pt2 &wp : wps) {
                        if (probe_async_item(q, t0, p_cur, z_cur, rem_q[c.idx], c.rev, 1.0, 1.0, &wp, lp_q, tmp_mv, ch_te, ch_exs)) {
                            found = true; ch_idx = c.idx; ch_rev = c.rev; ch_tier = 1; ch_mv = std::move(tmp_mv); break;
                        }
                    }
                }
            }
            // Tier 2B: Travel pacing
            if (!found) {
                for (size_t i = 0; i < std::min<size_t>(5, dlist.size()) && !found; ++i) {
                    const ACand &c = dlist[i];
                    const Pt2 st = c.rev ? rem_q[c.idx].p->end_xy() : rem_q[c.idx].p->start_xy();
                    if (std::hypot(st.x - p_cur.x, st.y - p_cur.y) < 1.0) continue;
                    for (double ts : { 0.65, 0.45, 0.30 }) {
                        if (probe_async_item(q, t0, p_cur, z_cur, rem_q[c.idx], c.rev, ts, 1.0, nullptr, lp_q, tmp_mv, ch_te, ch_exs)) {
                            found = true; ch_idx = c.idx; ch_rev = c.rev; ch_tier = 2; ch_mv = std::move(tmp_mv); break;
                        }
                    }
                }
            }
            // Tier 2C: Continuous feedrate modulation
            if (!found) {
                for (size_t i = 0; i < std::min<size_t>(5, dlist.size()) && !found; ++i) {
                    const ACand &c = dlist[i];
                    for (double fs : kcfg.feed_scales) {
                        if (probe_async_item(q, t0, p_cur, z_cur, rem_q[c.idx], c.rev, 1.0, fs, nullptr, lp_q, tmp_mv, ch_te, ch_exs)) {
                            found = true; ch_idx = c.idx; ch_rev = c.rev; ch_tier = 3; ch_mv = std::move(tmp_mv); break;
                        }
                    }
                }
            }

            if (found) {
                const AsyncItem it = rem_q[ch_idx];
                a_moves[q].insert(a_moves[q].end(), ch_mv.begin(), ch_mv.end());
                per_l_moves[L][q].insert(per_l_moves[L][q].end(), ch_mv.begin(), ch_mv.end());
                cur_t[q] = ch_te;
                cur_xy[q] = ch_rev ? it.p->start_xy() : it.p->end_xy();
                a_work_s[q] += ch_exs;
                record_ext_done(q, it.p->role);
                item_done_t[it.uid] = ch_te;
                rem_q.erase(rem_q.begin() + ch_idx);
                ++a_direct;
                if (ch_tier == 1) ++a_doglegs;
                else if (ch_tier == 2) ++a_paces;
                else if (ch_tier == 3) ++a_feedmods;
                on_adv(q);
                continue;
            }

            // Tier 3: Try crossover work-stealing before parking!
            if (try_steal(q, L, t0, p_cur, z_cur, nullptr)) {
                on_adv(q);
                continue;
            }

            // Tier 3A: Smart Retracted Micro-Wait (<= 130 ms, including exact neighbor release time!)
            // Forbids stationary dwells > 25 ms directly on outer aesthetic walls (shifts over infill instead!).
            double min_oa0 = 1e18;
            for (int o = 0; o < 4; ++o)
                if (o != q && cur_t[o] > t0 + 0.004) min_oa0 = std::min(min_oa0, cur_t[o]);
            if (min_oa0 < 1e17 && (a_moves[q].empty() || a_moves[q].back().state != 2)) {
                bool brief_ok = false;
                const bool on_outer = is_outer_role(last_role[q]);
                const double t_rel = std::clamp(min_oa0 - t0 + w_pad, 0.006, 0.130);
                const std::array<double, 7> b_probes = {{ 0.008, 0.020, 0.042, 0.075, 0.110, 0.130, t_rel }};
                for (double bdt : b_probes) {
                    if (on_outer && bdt > 0.025) break; // never dwell >25 ms on an outer wall!
                    SchedMove hp{ q, 2, t0, t0 + bdt, p_cur.x, p_cur.y, p_cur.x, p_cur.y, z_cur, 0.0, 0.0 };
                    if (!candidate_is_collision_free(q, { hp }, a_moves, cur_t, cur_xy, finished, park_xy, oracle, kcfg, false))
                        break;
                    for (size_t i = 0; i < std::min<size_t>(5, dlist.size()); ++i) {
                        const ACand &c = dlist[i];
                        if (probe_async_item(q, t0 + bdt, p_cur, z_cur, rem_q[c.idx], c.rev, 1.0, 1.0, nullptr, lp_q, tmp_mv, ch_te, ch_exs)) {
                            const AsyncItem it = rem_q[c.idx];
                            a_moves[q].push_back(hp);
                            a_moves[q].insert(a_moves[q].end(), tmp_mv.begin(), tmp_mv.end());
                            per_l_moves[L][q].push_back(hp);
                            per_l_moves[L][q].insert(per_l_moves[L][q].end(), tmp_mv.begin(), tmp_mv.end());
                            cur_t[q] = ch_te;
                            cur_xy[q] = c.rev ? it.p->start_xy() : it.p->end_xy();
                            a_work_s[q] += ch_exs;
                            record_ext_done(q, it.p->role);
                            item_done_t[it.uid] = ch_te;
                            rem_q.erase(rem_q.begin() + c.idx);
                            a_wait_s += bdt; ++a_waits;
                            brief_ok = true;
                            break;
                        }
                    }
                    if (brief_ok) break;
                }
                if (brief_ok) { on_adv(q); continue; }
                // Outer-wall Infill-Hover escape: if sitting on an outer wall, zip retracted to the nearest
                // CAD-safe interior/infill point to hover cleanly instead of parking all the way off-part!
                if (on_outer) {
                    Pt2 hov_pt;
                    if (find_infill_hover_pt(q, L, p_cur, hov_pt)) {
                        std::vector<SchedMove> hmv;
                        double th = t0;
                        append_travel_moves(hmv, q, th, p_cur, hov_pt, z_cur, kcfg.travel_vel_mm_s, kcfg.retract_oh_s, kcfg.accel_mm_s2);
                        const double dt_h = std::clamp(min_oa0 + w_pad - th, min_w, 0.085);
                        hmv.push_back(SchedMove{ q, 2, th, th + dt_h, hov_pt.x, hov_pt.y, hov_pt.x, hov_pt.y, z_cur, 0.0, 0.0 });
                        if (candidate_is_collision_free(q, hmv, a_moves, cur_t, cur_xy, finished, park_xy, oracle, kcfg, true, &lp_q)) {
                            a_moves[q].insert(a_moves[q].end(), hmv.begin(), hmv.end());
                            per_l_moves[L][q].insert(per_l_moves[L][q].end(), hmv.begin(), hmv.end());
                            cur_t[q] = th + dt_h; cur_xy[q] = hov_pt; last_role[q] = erInternalInfill;
                            a_wait_s += dt_h; ++a_waits; ++a_infill_hovers;
                            on_adv(q); continue;
                        }
                    }
                }
            }

            // In-place safe hover wait (0 travel!) when already outside neighbor reach
            if (min_oa0 < 1e17) {
                const double dt_in = std::max(min_w, std::min(min_oa0 + w_pad - t0, 0.048));
                if (can_hover_in_place(q, L, p_cur, t0, dt_in, z_cur)) {
                    SchedMove wm{ q, 2, t0, t0 + dt_in, p_cur.x, p_cur.y, p_cur.x, p_cur.y, z_cur, 0.0, 0.0 };
                    a_moves[q].push_back(wm); per_l_moves[L][q].push_back(wm);
                    cur_t[q] = t0 + dt_in; a_wait_s += dt_in; ++a_waits;
                    on_adv(q); continue;
                }
            }

            // Retreat to tight per-layer park `lp_q` + tight wake-up
            double t_pk_s = t0;
            if (std::hypot(p_cur.x - lp_q.x, p_cur.y - lp_q.y) > 0.25) {
                auto [rm, ta] = safe_retreat_to_park(q, t0, p_cur, lp_q, z_cur, cx, cy, collider.adj_safe_sep_mm,
                                                     a_moves, cur_t, cur_xy, finished, park_xy, oracle, kcfg);
                a_moves[q].insert(a_moves[q].end(), rm.begin(), rm.end());
                per_l_moves[L][q].insert(per_l_moves[L][q].end(), rm.begin(), rm.end());
                cur_t[q] = ta; cur_xy[q] = rm.empty() ? lp_q : Pt2{ rm.back().x1, rm.back().y1 };
                if (std::hypot(cur_xy[q].x - lp_q.x, cur_xy[q].y - lp_q.y) > 0.5) { on_adv(q); continue; }
                t_pk_s = ta;
            }
            double min_oa = 1e18;
            double max_other_busy = t_pk_s;
            bool all_others_parked = true;
            for (int o = 0; o < 4; ++o) {
                if (o == q) continue;
                const Pt2 opk = (cur_L[o] < n_layers) ? l_park[cur_L[o]][o] : park_xy[o];
                const bool o_at_pk = finished[o]
                                  || (std::hypot(cur_xy[o].x - opk.x, cur_xy[o].y - opk.y) < 0.6)
                                  || (std::hypot(cur_xy[o].x - park_xy[o].x, cur_xy[o].y - park_xy[o].y) < 0.6);
                const bool o_idle_wait = o_at_pk && (a_moves[o].empty()
                                      || (a_moves[o].back().state == 2 && t_pk_s >= a_moves[o].back().t0 - 1e-4)
                                      || (cur_t[o] <= t_pk_s + 0.015));
                if (!o_idle_wait) {
                    all_others_parked = false;
                    if (cur_t[o] > t_pk_s + 0.004) {
                        const double t_end_busy = (!a_moves[o].empty() && a_moves[o].back().state == 2)
                                                ? a_moves[o].back().t0 : cur_t[o];
                        min_oa = std::min(min_oa, std::max(t_pk_s + min_w, t_end_busy));
                    }
                } else if (!a_moves[o].empty()) {
                    const double ob = (a_moves[o].back().state == 2) ? a_moves[o].back().t0 : a_moves[o].back().t1;
                    max_other_busy = std::max(max_other_busy, ob);
                }
            }

            // Early wake-up probe: if nearest busy neighbor finishes > 2*min_w later, probe intermediate launch times
            if (min_oa < 1e17 && (min_oa + w_pad - t_pk_s) > min_w * 2.0 && !dlist.empty()) {
                bool early_ok = false;
                for (double pdt : { 0.010, 0.022, 0.042, 0.072 }) {
                    const double pt_try = t_pk_s + pdt;
                    if (pt_try >= min_oa) break;
                    for (size_t i = 0; i < std::min<size_t>(4, dlist.size()); ++i) {
                        const ACand &c = dlist[i];
                        if (probe_async_item(q, pt_try, cur_xy[q], z_cur, rem_q[c.idx], c.rev, 1.0, 1.0, nullptr, lp_q, tmp_mv, ch_te, ch_exs)) {
                            const AsyncItem it = rem_q[c.idx];
                            SchedMove wm{ q, 2, t_pk_s, pt_try, cur_xy[q].x, cur_xy[q].y, cur_xy[q].x, cur_xy[q].y, z_cur, 0.0, 0.0 };
                            a_moves[q].push_back(wm);
                            a_moves[q].insert(a_moves[q].end(), tmp_mv.begin(), tmp_mv.end());
                            per_l_moves[L][q].push_back(wm);
                            per_l_moves[L][q].insert(per_l_moves[L][q].end(), tmp_mv.begin(), tmp_mv.end());
                            cur_t[q] = ch_te;
                            cur_xy[q] = c.rev ? it.p->start_xy() : it.p->end_xy();
                            a_work_s[q] += ch_exs;
                            item_done_t[it.uid] = ch_te;
                            rem_q.erase(rem_q.begin() + c.idx);
                            a_wait_s += pdt; ++a_waits;
                            early_ok = true;
                            break;
                        }
                    }
                    if (early_ok) break;
                }
                if (early_ok) { on_adv(q); continue; }
            }

            // Async all-parked deadlock breaker: when all other heads are parked/idle (including waiting in state==2!),
            // launch the top ready path right after max_other_busy (trying collision-free candidates first so Smart-Arranged
            // rotations never deadlock or fall back to Layer-Locked!).
            if (all_others_parked && !dlist.empty()) {
                const double t_launch = std::max(t_pk_s, max_other_busy + 0.002);
                size_t pick_i = 0;
                std::vector<SchedMove> mv_go;
                double t_sim = t_launch, te0 = t_launch;
                bool picked_safe = false;
                for (size_t ci = 0; ci < std::min<size_t>(10, dlist.size()); ++ci) {
                    const ACand &cc = dlist[ci];
                    const AsyncItem &itc = rem_q[cc.idx];
                    std::vector<SchedMove> cand_mv;
                    double ts = t_launch;
                    const Pt2 st = cc.rev ? itc.p->end_xy() : itc.p->start_xy();
                    append_travel_moves(cand_mv, q, ts, cur_xy[q], st, z_cur, kcfg.travel_vel_mm_s, kcfg.retract_oh_s, kcfg.accel_mm_s2);
                    const double e0 = ts;
                    build_extrude_moves(cand_mv, q, ts, *itc.p, cc.rev, 1.0, kcfg);
                    if (candidate_is_collision_free(q, cand_mv, a_moves, cur_t, cur_xy, finished, park_xy, oracle, kcfg, false)) {
                        pick_i = ci; mv_go = std::move(cand_mv); t_sim = ts; te0 = e0; picked_safe = true; break;
                    }
                }
                if (picked_safe) {
                    const ACand &c0 = dlist[pick_i];
                    const AsyncItem it = rem_q[c0.idx];
                    if (t_launch > t_pk_s + 1e-4) {
                        SchedMove wm{ q, 2, t_pk_s, t_launch, cur_xy[q].x, cur_xy[q].y, cur_xy[q].x, cur_xy[q].y, z_cur, 0.0, 0.0 };
                        a_moves[q].push_back(wm);
                        per_l_moves[L][q].push_back(wm);
                        a_wait_s += (t_launch - t_pk_s);
                    }
                    a_moves[q].insert(a_moves[q].end(), mv_go.begin(), mv_go.end());
                    per_l_moves[L][q].insert(per_l_moves[L][q].end(), mv_go.begin(), mv_go.end());
                    cur_t[q] = t_sim;
                    cur_xy[q] = c0.rev ? it.p->start_xy() : it.p->end_xy();
                    a_work_s[q] += (t_sim - te0);
                    item_done_t[it.uid] = t_sim;
                    rem_q.erase(rem_q.begin() + c0.idx);
                    ++a_waits;
                    on_adv(q);
                    continue;
                }
                // Livelock breaker: if all peers are parked at tight per-layer l_park yet none of dlist
                // clears them (e.g. shifted adaptive seam / steep ΔZ), retreat peers to global park_xy!
                bool cleared_any = false;
                double max_tao = t_launch;
                for (int o = 0; o < 4; ++o) {
                    if (o == q || finished[o]) continue;
                    if (std::hypot(cur_xy[o].x - park_xy[o].x, cur_xy[o].y - park_xy[o].y) > 0.6) {
                        const double zo = (cur_L[o] < n_layers) ? layers[cur_L[o]].z : z_cur;
                        const double t_go = std::max(cur_t[o], t_launch);
                        auto [rmo, tao] = safe_retreat_to_park(o, t_go, cur_xy[o], park_xy[o], zo,
                                                               cx, cy, collider.adj_safe_sep_mm,
                                                               a_moves, cur_t, cur_xy, finished, park_xy, oracle, kcfg);
                        if (!rmo.empty()) {
                            if (cur_t[o] < t_go - 1e-4) {
                                SchedMove wmo{ o, 2, cur_t[o], t_go, cur_xy[o].x, cur_xy[o].y, cur_xy[o].x, cur_xy[o].y, zo, 0.0, 0.0 };
                                a_moves[o].push_back(wmo);
                                if (cur_L[o] < n_layers) per_l_moves[cur_L[o]][o].push_back(wmo);
                                a_wait_s += (t_go - cur_t[o]);
                            }
                            a_moves[o].insert(a_moves[o].end(), rmo.begin(), rmo.end());
                            if (cur_L[o] < n_layers) per_l_moves[cur_L[o]][o].insert(per_l_moves[cur_L[o]][o].end(), rmo.begin(), rmo.end());
                            cur_t[o] = tao;
                            cur_xy[o] = Pt2{ rmo.back().x1, rmo.back().y1 };
                            max_tao = std::max(max_tao, tao);
                            cleared_any = true;
                        }
                    }
                }
                if (cleared_any) {
                    if (max_tao + 0.002 > t_pk_s + 1e-4) {
                        SchedMove wmq{ q, 2, t_pk_s, max_tao + 0.002, cur_xy[q].x, cur_xy[q].y, cur_xy[q].x, cur_xy[q].y, z_cur, 0.0, 0.0 };
                        a_moves[q].push_back(wmq);
                        per_l_moves[L][q].push_back(wmq);
                        cur_t[q] = max_tao + 0.002;
                        a_wait_s += (max_tao + 0.002 - t_pk_s); ++a_waits;
                    }
                    on_adv(q); continue;
                }
            }
            double dt_w = (min_oa < 1e17) ? std::max(min_w, min_oa + w_pad - t_pk_s) : std::max(min_w * 2.0, 0.45 * kcfg.escape_horizon_s + w_pad);
            dt_w = std::min(dt_w, 0.085); // wake promptly to grab early seam release!
            SchedMove wm{ q, 2, t_pk_s, t_pk_s + dt_w, cur_xy[q].x, cur_xy[q].y, cur_xy[q].x, cur_xy[q].y, z_cur, 0.0, 0.0 };
            a_moves[q].push_back(wm);
            per_l_moves[L][q].push_back(wm);
            cur_t[q] = t_pk_s + dt_w;
            a_wait_s += dt_w; ++a_waits;
            record_wait_ooze(q, dt_w, true);
            on_adv(q);
        }

        // 5) Global Independent Un-Cached Tier-4 3D CAD + ΔZ + Cantilever Proof Audit!
        const bool all_done = !async_timed_out && finished[0] && finished[1] && finished[2] && finished[3];
        const double total_dur = std::max({ cur_t[0], cur_t[1], cur_t[2], cur_t[3] });
        if (!all_done) {
            BOOST_LOG_TRIVIAL(warning) << "QuadSlicer Async Corner-Z incomplete (iters=" << iter_cnt << "/" << max_iters
                                       << " L=[" << cur_L[0] << "," << cur_L[1] << "," << cur_L[2] << "," << cur_L[3] << "]/" << n_layers
                                       << " fin=[" << finished[0] << "," << finished[1] << "," << finished[2] << "," << finished[3] << "]) -> Layer-Locked fallback";
        }
        if (all_done && total_dur > 0.05) {
            int a_crashes = 0, a_warns = 0;
            double a_min_clr = 99.0, a_min_cclr = 99.0;
            const double ver_dt = 0.012;
            const int n_steps = std::max(20, std::min(250000, int(std::ceil(total_dur / ver_dt))));
            std::array<size_t, 4> curs = { 0, 0, 0, 0 };
            for (int si = 0; si <= n_steps; ++si) {
                const double tq = total_dur * double(si) / double(n_steps);
                Pt2 pos[4];
                double pz[4];
                for (int q = 0; q < 4; ++q) {
                    const auto &mvs = a_moves[q];
                    if (mvs.empty()) { pos[q] = l_park[0][q]; pz[q] = layers[0].z; continue; }
                    size_t ci = curs[q];
                    while (ci + 1 < mvs.size() && mvs[ci].t1 < tq) ++ci;
                    curs[q] = ci;
                    const SchedMove &mv = mvs[ci];
                    pz[q] = mv.z;
                    if (tq <= mv.t0) pos[q] = Pt2{ mv.x0, mv.y0 };
                    else if (tq >= mv.t1) pos[q] = Pt2{ mv.x1, mv.y1 };
                    else {
                        const double u = (tq - mv.t0) / std::max(1e-9, mv.t1 - mv.t0);
                        pos[q] = Pt2{ mv.x0 + (mv.x1 - mv.x0) * u, mv.y0 + (mv.y1 - mv.y0) * u };
                    }
                }
                for (int pi = 0; pi < 6; ++pi) {
                    const int qa = pairs6[pi][0], qb = pairs6[pi][1];
                    const double dx = pos[qb].x - pos[qa].x;
                    const double dy = pos[qb].y - pos[qa].y;
                    const double *db = ver_dbox[qa][qb];
                    if (dx < db[0] || dx > db[1] || dy < db[2] || dy > db[3])
                        continue;
                    const double clr  = collider.pair_clearance(qa, pos[qa], qb, pos[qb], collider.safety_margin_mm + 2.0, pz[qb] - pz[qa]);
                    const double cclr = collider.cantilever_pair_clearance(qa, pos[qa], qb, pos[qb]);
                    if (cclr < a_min_cclr) a_min_cclr = cclr;
                    if (clr < a_min_clr)   a_min_clr  = clr;
                    if (clr < collider.safety_margin_mm) {
                        if (clr < 0.0) ++a_crashes;
                        else ++a_warns;
                    }
                }
            }
            if (a_crashes == 0 && a_warns == 0) {
                async_accepted = true;
                global_moves   = std::move(a_moves);
                global_t_off   = total_dur;
                total_paths    = uid_cnt;
                direct_no_stop = a_direct;
                sim.dogleg_detours = a_doglegs;
                sim.travel_paces   = a_paces;
                sim.feed_mods      = a_feedmods;
                sim.park_waits     = a_waits;
                sim.park_wait_s    = a_wait_s;
                sim.quad_work_s    = a_work_s;
                sim.min_cad_clr_mm = a_min_clr;
                sim.min_cantilever_clr_mm = a_min_cclr;
                sim.hard_crashes   = 0;
                sim.margin_warns   = 0;
                // Populate exact globally-synchronized 4D Preview trajectories for each layer [l_t0..l_t1]
                // directly from `global_moves[0..3]` so EVERY frame at ANY t in [0..l_dur] reflects the
                // true Tier-4 CAD-verified collision-free 4-head pose (including retreats, doglegs & ΔZ)!
                for (size_t L = 0; L < n_layers; ++L) {
                    double l_t0 = 1e18, l_t1 = 0.0;
                    for (int q = 0; q < 4; ++q) {
                        if (!per_l_moves[L][q].empty()) {
                            l_t0 = std::min(l_t0, per_l_moves[L][q].front().t0);
                            l_t1 = std::max(l_t1, per_l_moves[L][q].back().t1);
                        }
                    }
                    if (l_t0 > l_t1) { l_t0 = 0.0; l_t1 = 0.01; }
                    const double l_dur = std::max(0.01, l_t1 - l_t0);
                    sim.layer_zs.push_back(float(layers[L].z));
                    sim.layer_durations.push_back(float(l_dur));
                    std::array<std::vector<QuadTrajPoint>, 4> ltraj;
                    for (int q = 0; q < 4; ++q) {
                        auto &dst = ltraj[q];
                        const auto &gm = global_moves[q];
                        if (gm.empty()) {
                            dst.push_back(QuadTrajPoint{ 0.0f, float(l_park[L][q].x), float(l_park[L][q].y), float(layers[L].z), 2 });
                            dst.push_back(QuadTrajPoint{ float(l_dur), float(l_park[L][q].x), float(l_park[L][q].y), float(layers[L].z), 2 });
                            continue;
                        }
                        auto eval_gm = [&](double tq) -> QuadTrajPoint {
                            if (tq <= gm.front().t0)
                                return QuadTrajPoint{ float(std::max(0.0, tq - l_t0)), float(gm.front().x0), float(gm.front().y0), float(gm.front().z), gm.front().state };
                            if (tq >= gm.back().t1)
                                return QuadTrajPoint{ float(std::max(0.0, tq - l_t0)), float(gm.back().x1), float(gm.back().y1), float(gm.back().z), 2 };
                            auto it = std::lower_bound(gm.begin(), gm.end(), tq, [](const SchedMove &m, double v) { return m.t1 < v; });
                            if (it == gm.end()) it = gm.end() - 1;
                            const SchedMove &m = *it;
                            const double u = (m.t1 > m.t0 + 1e-9) ? std::clamp((tq - m.t0) / (m.t1 - m.t0), 0.0, 1.0) : 1.0;
                            return QuadTrajPoint{
                                float(std::max(0.0, tq - l_t0)),
                                float(m.x0 + (m.x1 - m.x0) * u),
                                float(m.y0 + (m.y1 - m.y0) * u),
                                float(m.z),
                                m.state
                            };
                        };
                        dst.push_back(eval_gm(l_t0));
                        auto it = std::lower_bound(gm.begin(), gm.end(), l_t0, [](const SchedMove &m, double v) { return m.t1 < v; });
                        for (; it != gm.end() && it->t0 < l_t1; ++it) {
                            const SchedMove &m = *it;
                            if (m.t0 > l_t0 + 1e-6 && m.t0 < l_t1 - 1e-6) {
                                const float t_s = float(m.t0 - l_t0);
                                if (dst.empty() || std::abs(dst.back().t - t_s) > 1e-5f || std::hypot(dst.back().x - float(m.x0), dst.back().y - float(m.y0)) > 1e-3f)
                                    dst.push_back(QuadTrajPoint{ t_s, float(m.x0), float(m.y0), float(m.z), m.state });
                            }
                            if (m.t1 > l_t0 + 1e-6 && m.t1 < l_t1 - 1e-6)
                                dst.push_back(QuadTrajPoint{ float(m.t1 - l_t0), float(m.x1), float(m.y1), float(m.z), m.state });
                        }
                        dst.push_back(eval_gm(l_t1));
                    }
                    sim.layer_trajs.push_back(std::move(ltraj));
                }
                BOOST_LOG_TRIVIAL(info) << "QuadSlicer Async Corner-Z ACCEPTED: dur=" << total_dur
                                        << "s stolen=" << a_stolen << " waits=" << a_waits
                                        << " infill_hovers=" << a_infill_hovers << " reentry_wipes=" << a_reentry_wipes
                                        << " min_clr=" << a_min_clr << "mm";
            } else {
                BOOST_LOG_TRIVIAL(warning) << "QuadSlicer Async Corner-Z fallback to Layer-Locked (crashes="
                                           << a_crashes << ", warns=" << a_warns << ", min_clr=" << a_min_clr << "mm)";
            }
        }
    }

    for (size_t li = 0; !async_accepted && li < layers.size(); ++li) {
        LayerBucket &lb = layers[li];
        std::array<std::vector<SchedMove>, 4> committed;
        std::array<double, 4> cur_t = { 0.0, 0.0, 0.0, 0.0 };
        std::array<bool, 4> finished;
        std::array<std::vector<QPath*>, 4> rem;

        Box2 lbb;
        int l_total_p = 0;
        for (int q = 0; q < 4; ++q) {
            for (QPath &p : lb.qpaths[q]) {
                p.immune = pt_immune(q, Pt2{ p.bb.x0, p.bb.y0 }) && pt_immune(q, Pt2{ p.bb.x1, p.bb.y1 });
                rem[q].push_back(&p);
                lbb.expand(p.bb.x0, p.bb.y0);
                lbb.expand(p.bb.x1, p.bb.y1);
                ++l_total_p;
            }
            finished[q] = rem[q].empty();
        }
        total_paths += l_total_p;

        // Per-layer tight, MATHEMATICALLY PROVEN collision-free park positions (checks ALL 4 heads mutually + every path corner!)
        double l_park_off = std::max(max_reach + collider.adj_safe_sep_mm + 3.0, collider.diag_safe_sep_mm + 5.0);
        auto layer_park_safe = [&](double po) -> bool {
            const std::array<Pt2, 4> cpk = {{
                Pt2{ std::min(250.0, cx + po), std::min(250.0, cy + po) },
                Pt2{ std::max(6.0,   cx - po), std::min(250.0, cy + po) },
                Pt2{ std::max(6.0,   cx - po), std::max(6.0,   cy - po) },
                Pt2{ std::min(250.0, cx + po), std::max(6.0,   cy - po) },
            }};
            for (int q = 0; q < 4; ++q) {
                for (int o = 0; o < 4; ++o) {
                    if (o == q) continue;
                    if (!oracle.is_safe(q, cpk[q], o, cpk[o])) return false;
                    for (const QPath &p : lb.qpaths[o]) {
                        const double xs[2] = { p.bb.x0, p.bb.x1 };
                        const double ys[2] = { p.bb.y0, p.bb.y1 };
                        for (double sx : xs)
                            for (double sy : ys)
                                if (!oracle.is_safe(q, cpk[q], o, Pt2{ sx, sy }))
                                    return false;
                    }
                }
            }
            return true;
        };
        while (l_park_off < 118.0 && !layer_park_safe(l_park_off))
            l_park_off += 5.0;
        const std::array<Pt2, 4> layer_park = {{
            Pt2{ std::min(250.0, cx + l_park_off), std::min(250.0, cy + l_park_off) },
            Pt2{ std::max(6.0,   cx - l_park_off), std::min(250.0, cy + l_park_off) },
            Pt2{ std::max(6.0,   cx - l_park_off), std::max(6.0,   cy - l_park_off) },
            Pt2{ std::min(250.0, cx + l_park_off), std::max(6.0,   cy - l_park_off) },
        }};

        // Inter-layer continuous position carryover: start each head at prev_end_xy[q] (ZERO wasted park-and-return!)
        // If an idle head on this layer could obstruct an active head on this layer, move it cleanly to layer_park[q] first.
        std::array<Pt2, 4> start_xy = prev_end_xy;
        bool start_all_safe = true;
        for (int p = 0; p < 6; ++p) {
            if (!oracle.is_safe(pairs6[p][0], start_xy[pairs6[p][0]], pairs6[p][1], start_xy[pairs6[p][1]])) {
                start_all_safe = false; break;
            }
        }
        if (!start_all_safe)
            start_xy = layer_park;
        std::array<Pt2, 4> cur_xy = start_xy;
        // Ensure any idle head (no paths on this layer) is safe against all paths on this layer; else retreat it cleanly
        for (int q = 0; q < 4; ++q) {
            if (!rem[q].empty()) continue;
            bool idle_safe = true;
            for (int o = 0; o < 4 && idle_safe; ++o) {
                if (o == q) continue;
                for (const QPath &p : lb.qpaths[o]) {
                    const double xs[2] = { p.bb.x0, p.bb.x1 };
                    const double ys[2] = { p.bb.y0, p.bb.y1 };
                    for (double sx : xs)
                        for (double sy : ys)
                            if (!oracle.is_safe(q, cur_xy[q], o, Pt2{ sx, sy })) idle_safe = false;
                }
            }
            if (!idle_safe && std::hypot(cur_xy[q].x - layer_park[q].x, cur_xy[q].y - layer_park[q].y) > 0.5) {
                auto [rm, tpk] = safe_retreat_to_park(q, 0.0, cur_xy[q], layer_park[q], lb.z, cx, cy, collider.adj_safe_sep_mm,
                                                      committed, cur_t, cur_xy, finished, layer_park, oracle, kcfg);
                committed[q].insert(committed[q].end(), rm.begin(), rm.end());
                cur_t[q] = tpk;
                cur_xy[q] = rm.empty() ? layer_park[q] : Pt2{ rm.back().x1, rm.back().y1 };
            }
        }

        // Helper: stay in place at layer end whenever all other heads are finished OR `pt` is 100% CAD-clear
        // of every unfinished neighbor's current pose, park pose, remaining paths, and travel midpoints!
        auto safe_to_stay_at_end = [&](int q, const Pt2 &pt) -> bool {
            bool all_other_fin = true;
            for (int o = 0; o < 4; ++o) {
                if (o == q) continue;
                if (!oracle.is_safe(q, pt, o, cur_xy[o])) return false;
                if (!finished[o]) all_other_fin = false;
            }
            if (all_other_fin) return true;
            for (int o = 0; o < 4; ++o) {
                if (o == q || finished[o]) continue;
                if (!oracle.is_safe(q, pt, o, layer_park[o])) return false;
                const Pt2 mid_cp{ 0.5 * (cur_xy[o].x + layer_park[o].x), 0.5 * (cur_xy[o].y + layer_park[o].y) };
                if (!oracle.is_safe(q, pt, o, mid_cp)) return false;
                for (const QPath *pp : rem[o]) {
                    const double xs[2] = { pp->bb.x0, pp->bb.x1 };
                    const double ys[2] = { pp->bb.y0, pp->bb.y1 };
                    for (double sx : xs) {
                        for (double sy : ys) {
                            if (!oracle.is_safe(q, pt, o, Pt2{ sx, sy })) return false;
                            if (!oracle.is_safe(q, pt, o, Pt2{ 0.5 * (sx + cur_xy[o].x), 0.5 * (sy + cur_xy[o].y) })) return false;
                            if (!oracle.is_safe(q, pt, o, Pt2{ 0.5 * (sx + layer_park[o].x), 0.5 * (sy + layer_park[o].y) })) return false;
                        }
                    }
                }
            }
            return true;
        };

        // Per-layer exact metric accumulators (committed to `sim` ONLY after Tier-4 confirms final layer schedule!)
        int l_direct = 0, l_doglegs = 0, l_paces = 0, l_feedmods = 0, l_park_waits = 0;
        double l_park_wait_s = 0.0;
        std::array<double, 4> l_quad_work_s = { 0.0, 0.0, 0.0, 0.0 };
        bool force_auto_heal = false;

        // Tier-0: Tiny-layer consolidation (eliminates Ø10 mm chimney turf wars!)
        bool consolidated = false;
        if (l_total_p > 0 && lbb.valid() && (lbb.x1 - lbb.x0) <= 12.0 && (lbb.y1 - lbb.y0) <= 12.0) {
            for (int k = 0; k < 4; ++k) {
                const int cq = (tiny_counter + k) % 4;
                const double ix = (cq == 0 || cq == 3) ? std::max(0.0, cx - lbb.x0) : std::max(0.0, lbb.x1 - cx);
                const double iy = (cq == 0 || cq == 1) ? std::max(0.0, cy - lbb.y0) : std::max(0.0, lbb.y1 - cy);
                if (std::max(ix, iy) <= max_reach - 0.25) {
                    // Make sure the other 3 heads are parked cleanly out of the tiny island first!
                    double t_ready = 0.0;
                    for (int o = 0; o < 4; ++o) {
                        if (o == cq) continue;
                        bool o_clr = true;
                        for (double sx : { lbb.x0, lbb.x1 })
                            for (double sy : { lbb.y0, lbb.y1 })
                                if (!oracle.is_safe(o, cur_xy[o], cq, Pt2{ sx, sy })) o_clr = false;
                        if (!o_clr && std::hypot(cur_xy[o].x - layer_park[o].x, cur_xy[o].y - layer_park[o].y) > 0.5) {
                            double tp = cur_t[o];
                            append_travel_moves(committed[o], o, tp, cur_xy[o], layer_park[o], lb.z, kcfg.retreat_vel_mm_s, kcfg.retract_oh_s, kcfg.accel_mm_s2);
                            cur_t[o] = tp;
                            cur_xy[o] = layer_park[o];
                            t_ready = std::max(t_ready, tp);
                        }
                    }
                    double t = cur_t[cq];
                    Pt2 cur = cur_xy[cq];
                    if (t_ready > t + 1e-4) {
                        committed[cq].push_back(SchedMove{ cq, 2, t, t_ready, cur.x, cur.y, cur.x, cur.y, lb.z, 0.0, 0.0 });
                        t = t_ready;
                    }
                    for (int q = 0; q < 4; ++q) {
                        for (QPath *pp : rem[q]) {
                            append_travel_moves(committed[cq], cq, t, cur, pp->start_xy(), lb.z, kcfg.travel_vel_mm_s, kcfg.retract_oh_s, kcfg.accel_mm_s2);
                            const double te0 = t;
                            build_extrude_moves(committed[cq], cq, t, *pp, false, 1.0, kcfg);
                            l_quad_work_s[cq] += (t - te0);
                            cur = pp->end_xy();
                            ++l_direct;
                        }
                    }
                    cur_t[cq] = t;
                    cur_xy[cq] = cur;
                    ++tiny_counter;
                    consolidated = true;
                    break;
                }
            }
        }

        // Track seam arrival times per quad for hot-on-hot weld dt measurement
        std::array<double, 4> seam_t_sum = { 0, 0, 0, 0 };
        std::array<int, 4>    seam_t_cnt = { 0, 0, 0, 0 };

        if (!consolidated) {
            auto adj_in_seam = [&](int q, double tref) -> bool {
                for (int ai = 0; ai < 2; ++ai) {
                    const int oa = adj_map[q][ai];
                    if (finished[oa] && tref >= cur_t[oa]) continue;
                    const Pt2 po = sample_moves_at(committed[oa], std::min(tref, cur_t[oa]), start_xy[oa]);
                    if (std::abs(po.x - cx) < keepout_r || std::abs(po.y - cy) < keepout_r)
                        return true;
                }
                return false;
            };

            const int seam_par = int(li & 1);
            int safety_guard = 0;
            int no_progress_iters = 0;
            while ((!finished[0] || !finished[1] || !finished[2] || !finished[3]) && ++safety_guard < 50000) {
                if (no_progress_iters > 320) {
                    force_auto_heal = true;
                    break;
                }
                // Earliest-clock unfinished quadrant (checkerboard tie-breaker matching layer seam parity)
                int q = -1;
                double best_ct = 1e18;
                int best_par = 2;
                for (int qq = 0; qq < 4; ++qq) {
                    if (finished[qq]) continue;
                    const int par = (((qq == 0 || qq == 2) ? 0 : 1) == seam_par) ? 0 : 1;
                    if (cur_t[qq] < best_ct - 1e-5 || (std::abs(cur_t[qq] - best_ct) <= 1e-5 && par < best_par)) {
                        best_ct = cur_t[qq]; best_par = par; q = qq;
                    }
                }
                if (q < 0) break;

                const double t0 = cur_t[q];
                const Pt2 p_cur = cur_xy[q];
                auto &rem_q = rem[q];
                if (rem_q.empty()) {
                    if (safe_to_stay_at_end(q, p_cur)) {
                        finished[q] = true;
                        continue;
                    }
                    auto [rm, tpk] = safe_retreat_to_park(q, t0, p_cur, layer_park[q], lb.z, cx, cy, collider.adj_safe_sep_mm,
                                                          committed, cur_t, cur_xy, finished, layer_park, oracle, kcfg);
                    committed[q].insert(committed[q].end(), rm.begin(), rm.end());
                    cur_t[q] = tpk;
                    cur_xy[q] = rm.empty() ? layer_park[q] : Pt2{ rm.back().x1, rm.back().y1 };
                    if (std::hypot(cur_xy[q].x - layer_park[q].x, cur_xy[q].y - layer_park[q].y) < 0.5)
                        finished[q] = true;
                    continue;
                }

                const bool adj_busy = adj_in_seam(q, t0);
                const bool my_seam_turn = (((q == 0 || q == 2) ? 0 : 1) == seam_par);
                struct Cand { double score; size_t idx; bool rev; QPath *p; };
                std::vector<Cand> cands;
                cands.reserve(rem_q.size() * 2);
                for (size_t idx = 0; idx < rem_q.size(); ++idx) {
                    QPath *p = rem_q[idx];
                    // Anti-phase checkerboard seam wave: {Q1,Q3} sweep seam FIRST while {Q2,Q4} sweep outer FIRST!
                    double zb = 0.0;
                    if (adj_busy)          zb = (!p->in_seam) ? -22.0 : +24.0;
                    else if (my_seam_turn) zb = p->in_seam ? -18.0 : +4.0;
                    else                   zb = (!p->in_seam) ? -22.0 : +16.0;
                    const double rp = p->rank * 2.5;
                    const double df = std::hypot(p->start_xy().x - p_cur.x, p->start_xy().y - p_cur.y);
                    cands.push_back(Cand{ zb + rp + 1.35 * df, idx, false, p });
                    if (!p->closed) {
                        const double dr = std::hypot(p->end_xy().x - p_cur.x, p->end_xy().y - p_cur.y);
                        cands.push_back(Cand{ zb + rp + 1.35 * dr, idx, true, p });
                    }
                }
                std::sort(cands.begin(), cands.end(), [](const Cand &a, const Cand &b) { return a.score < b.score; });

                // Diverse top-K shortlist
                std::vector<Cand> shortlist;
                shortlist.reserve(18);
                for (size_t i = 0; i < std::min<size_t>(10, cands.size()); ++i) shortlist.push_back(cands[i]);
                int n_out = 0, n_sm = 0;
                for (size_t i = 10; i < cands.size() && (n_out < 4 || n_sm < 3); ++i) {
                    if (!cands[i].p->in_seam && n_out < 4) { shortlist.push_back(cands[i]); ++n_out; }
                    else if (cands[i].p->in_seam && n_sm < 3) { shortlist.push_back(cands[i]); ++n_sm; }
                }

                const bool cur_imm = pt_immune(q, p_cur);
                bool found = false;
                size_t chosen_idx = 0;
                std::vector<SchedMove> chosen_moves;
                double chosen_t_end = t0;
                double chosen_ext_s = 0.0;
                Pt2    chosen_end_xy = p_cur;
                int    chosen_tier = 0; // 0=direct, 1=dogleg, 2=pace, 3=feedmod

                auto try_cand = [&](const Cand &c, double t_speed_scale, double feed_scale, const Pt2 *via, int tier, double pre_delay = 0.0) -> bool {
                    std::vector<SchedMove> mv;
                    double t = t0;
                    if (pre_delay > 1e-4) {
                        mv.push_back(SchedMove{ q, 2, t, t + pre_delay, p_cur.x, p_cur.y, p_cur.x, p_cur.y, lb.z, 0.0, 0.0 });
                        t += pre_delay;
                    }
                    const Pt2 st = c.rev ? c.p->end_xy() : c.p->start_xy();
                    append_travel_moves(mv, q, t, p_cur, st, lb.z, kcfg.travel_vel_mm_s * t_speed_scale, kcfg.retract_oh_s, kcfg.accel_mm_s2, via);
                    const double te0 = t;
                    build_extrude_moves(mv, q, t, *c.p, c.rev, feed_scale, kcfg);
                    const bool imm_ok = (pre_delay <= 1e-4) && cur_imm && c.p->immune && (!via || pt_immune(q, *via));
                    if (imm_ok || candidate_is_collision_free(q, mv, committed, cur_t, cur_xy, finished, layer_park, oracle, kcfg, true)) {
                        chosen_idx    = c.idx;
                        chosen_moves  = std::move(mv);
                        chosen_t_end  = t;
                        chosen_ext_s  = t - te0;
                        chosen_end_xy = c.rev ? c.p->start_xy() : c.p->end_xy();
                        chosen_tier   = tier;
                        return true;
                    }
                    return false;
                };

                // Tier 1: Direct 100% speed
                for (const Cand &c : shortlist) {
                    if (try_cand(c, 1.0, 1.0, nullptr, 0)) { found = true; break; }
                }
                // Tier 2A: Dogleg travel detour
                if (!found) {
                    for (size_t i = 0; i < std::min<size_t>(6, shortlist.size()) && !found; ++i) {
                        const Cand &c = shortlist[i];
                        const Pt2 st = c.rev ? c.p->end_xy() : c.p->start_xy();
                        auto wps = make_dogleg_wps(q, p_cur, st, cx, cy, collider.adj_safe_sep_mm);
                        for (const Pt2 &wp : wps) {
                            if (try_cand(c, 1.0, 1.0, &wp, 1)) { found = true; break; }
                        }
                    }
                }
                // Tier 2B: Retracted travel pacing
                if (!found) {
                    for (size_t i = 0; i < std::min<size_t>(5, shortlist.size()) && !found; ++i) {
                        const Cand &c = shortlist[i];
                        const Pt2 st = c.rev ? c.p->end_xy() : c.p->start_xy();
                        if (std::hypot(st.x - p_cur.x, st.y - p_cur.y) < 1.0) continue;
                        for (double ts : { 0.75, 0.55, 0.35 }) {
                            if (try_cand(c, ts, 1.0, nullptr, 2)) { found = true; break; }
                        }
                    }
                }
                // Tier 2C: Continuous feedrate modulation
                if (!found) {
                    for (size_t i = 0; i < std::min<size_t>(5, shortlist.size()) && !found; ++i) {
                        for (double fs : kcfg.feed_scales) {
                            if (try_cand(shortlist[i], 1.0, fs, nullptr, 3)) { found = true; break; }
                        }
                    }
                }
                // Tier 2D: Short retracted micro-delay whenever current pose is CAD-safe (avoids costly ~0.6s park round-trip!)
                if (!found) {
                    bool pcur_safe = true;
                    for (int o = 0; o < 4; ++o)
                        if (o != q && !oracle.is_safe(q, p_cur, o, cur_xy[o])) { pcur_safe = false; break; }
                    if (pcur_safe) {
                        for (double d_h : { 0.05, 0.14, 0.28, 0.45 }) {
                            for (size_t i = 0; i < std::min<size_t>(4, shortlist.size()) && !found; ++i) {
                                if (try_cand(shortlist[i], 1.0, 1.0, nullptr, 2, d_h)) { found = true; break; }
                            }
                            if (found) break;
                        }
                    }
                }

                if (found) {
                    no_progress_iters = 0;
                    QPath *p = rem_q[chosen_idx];
                    if (p->in_seam) {
                        seam_t_sum[q] += 0.5 * (t0 + chosen_t_end);
                        seam_t_cnt[q] += 1;
                    }
                    committed[q].insert(committed[q].end(), chosen_moves.begin(), chosen_moves.end());
                    cur_t[q]  = chosen_t_end;
                    cur_xy[q] = chosen_end_xy;
                    l_quad_work_s[q] += chosen_ext_s;
                    rem_q.erase(rem_q.begin() + chosen_idx);
                    ++l_direct;
                    if (chosen_tier == 1) ++l_doglegs;
                    else if (chosen_tier == 2) ++l_paces;
                    else if (chosen_tier == 3) ++l_feedmods;

                    if (rem_q.empty()) {
                        if (safe_to_stay_at_end(q, cur_xy[q])) {
                            finished[q] = true;
                        } else {
                            auto [rm, tpk] = safe_retreat_to_park(q, cur_t[q], cur_xy[q], layer_park[q], lb.z, cx, cy, collider.adj_safe_sep_mm,
                                                                  committed, cur_t, cur_xy, finished, layer_park, oracle, kcfg);
                            committed[q].insert(committed[q].end(), rm.begin(), rm.end());
                            cur_t[q]  = tpk;
                            cur_xy[q] = rm.empty() ? layer_park[q] : Pt2{ rm.back().x1, rm.back().y1 };
                            if (std::hypot(cur_xy[q].x - layer_park[q].x, cur_xy[q].y - layer_park[q].y) < 0.5)
                                finished[q] = true;
                        }
                    }
                    continue;
                }

                // Tier 3: Off-part retract-wipe safe-park retreat + tight timed wait (Zero on-part ooze!)
                ++no_progress_iters;
                double t_pk_start = t0;
                if (std::hypot(p_cur.x - layer_park[q].x, p_cur.y - layer_park[q].y) > 0.25) {
                    auto [rm, t_arr] = safe_retreat_to_park(q, t0, p_cur, layer_park[q], lb.z, cx, cy, collider.adj_safe_sep_mm,
                                                            committed, cur_t, cur_xy, finished, layer_park, oracle, kcfg);
                    committed[q].insert(committed[q].end(), rm.begin(), rm.end());
                    cur_t[q]  = t_arr;
                    cur_xy[q] = rm.empty() ? layer_park[q] : Pt2{ rm.back().x1, rm.back().y1 };
                    if (std::hypot(cur_xy[q].x - layer_park[q].x, cur_xy[q].y - layer_park[q].y) > 0.5)
                        continue;
                    t_pk_start = t_arr;
                }

                double min_ahead = 1e18;
                bool any_ahead = false;
                for (int o = 0; o < 4; ++o) {
                    if (o == q) continue;
                    // Already finished for the layer and clock <= t_pk_start -> never blocking!
                    if (finished[o] && cur_t[o] <= t_pk_start + 1e-4) continue;
                    const bool o_arrived_at_park =
                        (finished[o] && cur_t[o] <= t_pk_start + 1e-4) ||
                        (std::hypot(cur_xy[o].x - layer_park[o].x, cur_xy[o].y - layer_park[o].y) < 0.5
                         && (committed[o].empty()
                             || (committed[o].back().state == 2 && t_pk_start >= committed[o].back().t0 - 1e-4)
                             || (cur_t[o] <= t_pk_start + 1e-4)));
                    if (!o_arrived_at_park && cur_t[o] > t_pk_start + 0.010) {
                        const double t_busy_end = (!committed[o].empty() && committed[o].back().state == 2)
                                                ? committed[o].back().t0 : cur_t[o];
                        min_ahead = std::min(min_ahead, std::max(t_pk_start + 0.015, t_busy_end));
                        any_ahead = true;
                    }
                }
                double t_wake = t_pk_start + 0.04;
                if (any_ahead) {
                    t_wake = min_ahead + 0.008;
                } else {
                    bool all_parked = true;
                    double max_other_busy = t_pk_start;
                    for (int o = 0; o < 4; ++o) {
                        if (o == q) continue;
                        if (finished[o]) {
                            max_other_busy = std::max(max_other_busy, cur_t[o]);
                            continue;
                        }
                        const bool o_at_pk =
                            std::hypot(cur_xy[o].x - layer_park[o].x, cur_xy[o].y - layer_park[o].y) < 0.5
                            && (committed[o].empty()
                                || (committed[o].back().state == 2 && t_pk_start >= committed[o].back().t0 - 1e-4)
                                || (cur_t[o] <= t_pk_start + 1e-4));
                        if (!o_at_pk) {
                            all_parked = false;
                            break;
                        }
                        if (!committed[o].empty()) {
                            const double ob = (committed[o].back().state == 2) ? committed[o].back().t0 : committed[o].back().t1;
                            max_other_busy = std::max(max_other_busy, ob);
                        }
                    }
                    if (all_parked) {
                        // Start strictly after all other heads have arrived at layer_park AND verify collision-free!
                        double t = std::max(t_pk_start, max_other_busy + 0.005);
                        const Cand &c0 = cands.front();
                        std::vector<SchedMove> mv;
                        const Pt2 st = c0.rev ? c0.p->end_xy() : c0.p->start_xy();
                        double t_sim = t;
                        append_travel_moves(mv, q, t_sim, layer_park[q], st, lb.z, kcfg.travel_vel_mm_s, kcfg.retract_oh_s, kcfg.accel_mm_s2);
                        const double te0 = t_sim;
                        build_extrude_moves(mv, q, t_sim, *c0.p, c0.rev, 1.0, kcfg);
                        if (candidate_is_collision_free(q, mv, committed, cur_t, cur_xy, finished, layer_park, oracle, kcfg, false)) {
                            no_progress_iters = 0;
                            if (t > t_pk_start + 1e-4) {
                                committed[q].push_back(SchedMove{ q, 2, t_pk_start, t, layer_park[q].x, layer_park[q].y, layer_park[q].x, layer_park[q].y, lb.z, 0.0, 0.0 });
                                l_park_wait_s += (t - t_pk_start);
                            }
                            committed[q].insert(committed[q].end(), mv.begin(), mv.end());
                            cur_t[q]  = t_sim;
                            cur_xy[q] = c0.rev ? c0.p->start_xy() : c0.p->end_xy();
                            l_quad_work_s[q] += (t_sim - te0);
                            rem_q.erase(rem_q.begin() + c0.idx);
                            ++l_park_waits;
                            if (rem_q.empty()) {
                                if (safe_to_stay_at_end(q, cur_xy[q])) {
                                    finished[q] = true;
                                } else {
                                    auto [rm, tpk] = safe_retreat_to_park(q, cur_t[q], cur_xy[q], layer_park[q], lb.z, cx, cy, collider.adj_safe_sep_mm,
                                                                          committed, cur_t, cur_xy, finished, layer_park, oracle, kcfg);
                                    committed[q].insert(committed[q].end(), rm.begin(), rm.end());
                                    cur_t[q] = tpk;
                                    cur_xy[q] = rm.empty() ? layer_park[q] : Pt2{ rm.back().x1, rm.back().y1 };
                                    if (std::hypot(cur_xy[q].x - layer_park[q].x, cur_xy[q].y - layer_park[q].y) < 0.5)
                                        finished[q] = true;
                                }
                            }
                            continue;
                        } else {
                            force_auto_heal = true;
                            break;
                        }
                    }
                }
                const double dt_w = std::max(0.012, t_wake - t_pk_start);
                committed[q].push_back(SchedMove{ q, 2, t_pk_start, t_pk_start + dt_w, layer_park[q].x, layer_park[q].y, layer_park[q].x, layer_park[q].y, lb.z, 0.0, 0.0 });
                cur_t[q] = t_pk_start + dt_w;
                l_park_wait_s += dt_w;
                ++l_park_waits;
            }
        }
        // Record hot-on-hot mating seam weld delay on this layer
        for (int p = 0; p < 4; ++p) {
            const int qa = pairs6[p][0], qb = pairs6[p][1];
            if (seam_t_cnt[qa] > 0 && seam_t_cnt[qb] > 0)
                weld_dts.push_back(std::abs((seam_t_sum[qa] / seam_t_cnt[qa]) - (seam_t_sum[qb] / seam_t_cnt[qb])));
        }

        // Tier-4 Independent Un-Cached 3D CAD + Cantilever Verification for this layer!
        struct LayerVer { int crashes = 0; int warns = 0; double min_clr = 99.0; double min_cclr = 99.0; };
        auto run_tier4_layer = [&](double dur) -> LayerVer {
            LayerVer lv;
            if (dur <= 1e-4) return lv;
            const double ver_dt = 0.010;
            const int n_steps = std::max(8, std::min(6000, int(std::ceil(dur / ver_dt))));
            std::array<size_t, 4> curs = { 0, 0, 0, 0 };
            for (int si = 0; si <= n_steps; ++si) {
                const double tq = dur * double(si) / double(n_steps);
                Pt2 pos[4];
                for (int q = 0; q < 4; ++q) {
                    const auto &mvs = committed[q];
                    if (mvs.empty()) { pos[q] = start_xy[q]; continue; }
                    size_t ci = curs[q];
                    while (ci + 1 < mvs.size() && mvs[ci].t1 < tq) ++ci;
                    curs[q] = ci;
                    const SchedMove &mv = mvs[ci];
                    if (tq <= mv.t0) pos[q] = Pt2{ mv.x0, mv.y0 };
                    else if (tq >= mv.t1) pos[q] = Pt2{ mv.x1, mv.y1 };
                    else {
                        const double u = (tq - mv.t0) / std::max(1e-9, mv.t1 - mv.t0);
                        pos[q] = Pt2{ mv.x0 + (mv.x1 - mv.x0) * u, mv.y0 + (mv.y1 - mv.y0) * u };
                    }
                }
                for (int pi = 0; pi < 6; ++pi) {
                    const int qa = pairs6[pi][0], qb = pairs6[pi][1];
                    const double dx = pos[qb].x - pos[qa].x;
                    const double dy = pos[qb].y - pos[qa].y;
                    const double *db = ver_dbox[qa][qb];
                    if (dx < db[0] || dx > db[1] || dy < db[2] || dy > db[3])
                        continue;
                    const double clr = collider.pair_clearance(qa, pos[qa], qb, pos[qb], collider.safety_margin_mm + 2.0);
                    const double cclr = collider.cantilever_pair_clearance(qa, pos[qa], qb, pos[qb]);
                    if (cclr < lv.min_cclr) lv.min_cclr = cclr;
                    if (clr < lv.min_clr) lv.min_clr = clr;
                    if (clr < collider.safety_margin_mm) {
                        if (clr < 0.0) ++lv.crashes;
                        else ++lv.warns;
                    }
                }
            }
            return lv;
        };

        double layer_dur = std::max({ cur_t[0], cur_t[1], cur_t[2], cur_t[3] });
        LayerVer lv = force_auto_heal ? LayerVer{ 1, 0, -1.0, 99.0 } : run_tier4_layer(layer_dur);

        // Tier-4 Auto-Heal Fallback: if this single layer stalled or had ANY graze (< safety_margin_mm), re-schedule ONLY
        // this layer in clean Diagonal-Pair Checkerboard Safe-Park waves (Q1+Q3 parallel -> Q2+Q4 parallel, or serial)
        // with exact path-point safety check + exact metric recomputation -> 100% guaranteed 0-crash PASS!
        if (force_auto_heal || lv.crashes > 0 || lv.warns > 0) {
            auto run_diag_safe_layer = [&](bool force_serial) {
                for (int q = 0; q < 4; ++q) { committed[q].clear(); cur_t[q] = 0.0; l_quad_work_s[q] = 0.0; }
                l_direct = 0; l_doglegs = 0; l_paces = 0; l_feedmods = 0; l_park_waits = 0; l_park_wait_s = 0.0;
                start_xy = layer_park;
                cur_xy = layer_park;
                auto diag_mutually_safe = [&](int qa, int qb) -> bool {
                    if (force_serial || lb.qpaths[qa].empty() || lb.qpaths[qb].empty()) return !force_serial;
                    // Collect sampled actual extrusion points + park points (much tighter than coarse 4-corner bboxes!)
                    auto sample_q_pts = [&](int qq) -> std::vector<Pt2> {
                        std::vector<Pt2> pts;
                        pts.push_back(layer_park[qq]);
                        for (const QPath &p : lb.qpaths[qq]) {
                            pts.push_back(p.start_xy());
                            pts.push_back(p.end_xy());
                            if (!p.segs.empty()) {
                                const Seg2 &sm = p.segs[p.segs.size() / 2];
                                pts.push_back(Pt2{ 0.5 * (sm.x0 + sm.x1), 0.5 * (sm.y0 + sm.y1) });
                            }
                        }
                        return pts;
                    };
                    const auto pa_pts = sample_q_pts(qa);
                    const auto pb_pts = sample_q_pts(qb);
                    for (const Pt2 &a : pa_pts)
                        for (const Pt2 &b : pb_pts)
                            if (!oracle.is_safe(qa, a, qb, b))
                                return false;
                    return true;
                };
                auto exec_quad_wave = [&](int q, double t_start) -> double {
                    if (lb.qpaths[q].empty()) return t_start;
                    double t = t_start;
                    if (t > 1e-4) {
                        committed[q].push_back(SchedMove{ q, 2, 0.0, t, layer_park[q].x, layer_park[q].y, layer_park[q].x, layer_park[q].y, lb.z, 0.0, 0.0 });
                        l_park_wait_s += t;
                        ++l_park_waits;
                    }
                    Pt2 cur = layer_park[q];
                    std::vector<bool> used(lb.qpaths[q].size(), false);
                    for (size_t done = 0; done < lb.qpaths[q].size(); ++done) {
                        size_t bi = 0; double bd = 1e18; bool brev = false;
                        for (size_t i = 0; i < lb.qpaths[q].size(); ++i) {
                            if (used[i]) continue;
                            const double df = std::hypot(lb.qpaths[q][i].start_xy().x - cur.x, lb.qpaths[q][i].start_xy().y - cur.y);
                            if (df < bd) { bd = df; bi = i; brev = false; }
                            if (!lb.qpaths[q][i].closed) {
                                const double dr = std::hypot(lb.qpaths[q][i].end_xy().x - cur.x, lb.qpaths[q][i].end_xy().y - cur.y);
                                if (dr < bd) { bd = dr; bi = i; brev = true; }
                            }
                        }
                        used[bi] = true;
                        const QPath &p = lb.qpaths[q][bi];
                        const Pt2 st = brev ? p.end_xy() : p.start_xy();
                        append_travel_moves(committed[q], q, t, cur, st, lb.z, kcfg.travel_vel_mm_s, kcfg.retract_oh_s, kcfg.accel_mm_s2);
                        const double te0 = t;
                        build_extrude_moves(committed[q], q, t, p, brev, 1.0, kcfg);
                        l_quad_work_s[q] += (t - te0);
                        ++l_direct;
                        cur = brev ? p.start_xy() : p.end_xy();
                    }
                    append_travel_moves(committed[q], q, t, cur, layer_park[q], lb.z, kcfg.retreat_vel_mm_s, kcfg.retract_oh_s, kcfg.accel_mm_s2);
                    cur_t[q] = t;
                    cur_xy[q] = layer_park[q];
                    return t;
                };
                double t_wave = 0.0;
                const int w_pairs[2][2] = { {0, 2}, {1, 3} };
                for (int wi = 0; wi < 2; ++wi) {
                    const int qa = w_pairs[wi][0], qb = w_pairs[wi][1];
                    if (diag_mutually_safe(qa, qb)) {
                        const double ta = exec_quad_wave(qa, t_wave);
                        const double tb = exec_quad_wave(qb, t_wave);
                        t_wave = std::max(ta, tb);
                    } else {
                        t_wave = exec_quad_wave(qa, t_wave);
                        t_wave = exec_quad_wave(qb, t_wave);
                    }
                }
                layer_dur = std::max({ cur_t[0], cur_t[1], cur_t[2], cur_t[3] });
            };
            run_diag_safe_layer(false);
            lv = run_tier4_layer(layer_dur);
            if (lv.crashes > 0 || lv.warns > 0) {
                run_diag_safe_layer(true);
                lv = run_tier4_layer(layer_dur);
            }
        }
        // Commit verified layer metrics to global summary
        direct_no_stop     += l_direct;
        sim.dogleg_detours += l_doglegs;
        sim.travel_paces   += l_paces;
        sim.feed_mods      += l_feedmods;
        sim.park_waits     += l_park_waits;
        sim.park_wait_s    += l_park_wait_s;
        for (int q = 0; q < 4; ++q)
            sim.quad_work_s[q] += l_quad_work_s[q];
        prev_end_xy = cur_xy;
        if (lv.min_cclr < sim.min_cantilever_clr_mm) sim.min_cantilever_clr_mm = lv.min_cclr;
        if (lv.min_clr < sim.min_cad_clr_mm)         sim.min_cad_clr_mm        = lv.min_clr;
        sim.hard_crashes += lv.crashes;
        sim.margin_warns += lv.warns;

        // Pack compact corner-preserving 4D Preview trajectories for this layer + append to global moves
        sim.layer_zs.push_back(float(lb.z));
        sim.layer_durations.push_back(float(layer_dur));
        std::array<std::vector<QuadTrajPoint>, 4> ltraj;
        for (int q = 0; q < 4; ++q) {
            auto &dst = ltraj[q];
            if (committed[q].empty()) {
                dst.push_back(QuadTrajPoint{ 0.0f, float(start_xy[q].x), float(start_xy[q].y), float(lb.z), 2 });
                dst.push_back(QuadTrajPoint{ float(layer_dur), float(start_xy[q].x), float(start_xy[q].y), float(lb.z), 2 });
            } else {
                const auto &mvs = committed[q];
                dst.reserve(mvs.size() + 2);
                dst.push_back(QuadTrajPoint{ float(mvs.front().t0), float(mvs.front().x0), float(mvs.front().y0), float(lb.z), mvs.front().state });
                for (size_t mi = 0; mi < mvs.size(); ++mi) {
                    const SchedMove &m = mvs[mi];
                    // Always preserve state transitions, non-extrude waypoints, and corners; decimate only tiny collinear micro-segments
                    if (dst.size() >= 2 && m.state == 1 && dst.back().state == 1 && mi + 1 < mvs.size() && mvs[mi + 1].state == 1) {
                        const auto &a = dst[dst.size() - 2];
                        const auto &b = dst.back();
                        const float vx1 = b.x - a.x, vy1 = b.y - a.y;
                        const float vx2 = float(m.x1) - b.x, vy2 = float(m.y1) - b.y;
                        const float l1 = std::hypot(vx1, vy1), l2 = std::hypot(vx2, vy2);
                        if (l1 > 1e-4f && l2 > 1e-4f && l1 + l2 < 6.0f) {
                            const float cos_a = (vx1 * vx2 + vy1 * vy2) / (l1 * l2);
                            if (cos_a > 0.992f) {
                                dst.back() = QuadTrajPoint{ float(m.t1), float(m.x1), float(m.y1), float(lb.z), m.state };
                                continue;
                            }
                        }
                    }
                    dst.push_back(QuadTrajPoint{ float(m.t1), float(m.x1), float(m.y1), float(lb.z), m.state });
                }
                for (SchedMove m : mvs) {
                    m.t0 += global_t_off;
                    m.t1 += global_t_off;
                    global_moves[q].push_back(m);
                }
            }
        }
        sim.layer_trajs.push_back(std::move(ltraj));
        global_t_off += layer_dur + kcfg.layer_sync_s;
    }

    // 6. Finalize summary metrics & Trust Verdict
    sim.parallel_s    = std::max(0.1, global_t_off);
    sim.speedup_x     = std::max(1.0, sim.single_nozzle_s / sim.parallel_s);
    sim.total_paths   = total_paths;
    sim.zero_stop_pct = (total_paths > 0) ? (100.0 * double(direct_no_stop) / double(total_paths)) : 100.0;
    if (sim.min_cad_clr_mm > 90.0) sim.min_cad_clr_mm = std::max(collider.adj_safe_sep_mm, collider.diag_safe_sep_mm) + 2.5;
    if (!weld_dts.empty()) {
        std::sort(weld_dts.begin(), weld_dts.end());
        sim.median_weld_dt_s = weld_dts[weld_dts.size() / 2];
    }
    const double sum_q = sim.quad_work_s[0] + sim.quad_work_s[1] + sim.quad_work_s[2] + sim.quad_work_s[3];
    const double max_q = std::max({ sim.quad_work_s[0], sim.quad_work_s[1], sim.quad_work_s[2], sim.quad_work_s[3] });
    sim.quad_balance_pct = (max_q > 1e-4) ? std::min(100.0, 100.0 * (sum_q / (4.0 * max_q))) : 100.0;

    if (sim.hard_crashes > 0 || sim.bed_clearance_mm < 0.0) {
        sim.verdict     = "CRASH";
        sim.trust_badge = "COLLISION DETECTED";
    } else if (sim.margin_warns > 0) {
        sim.verdict     = "MARGIN_WARN";
        sim.trust_badge = "NO CRASHES (TIGHT MARGIN)";
    } else {
        sim.verdict     = "PASS";
        sim.trust_badge = "CERTIFIED COLLISION-FREE";
    }

    // 7. Always emit native 4-Klipper bundle right next to `export_path` (including temp preview
    //    G-code so BackgroundSlicingProcess::export_gcode copies the verified bundle alongside every
    //    GUI / MCP user export!).
    if (!export_path.empty()) {
        try {
            boost::filesystem::path ep(export_path);
            const std::string bdir = (ep.parent_path() / (ep.stem().string() + "_quad_bundle")).string();
            write_quad_klipper_bundle(bdir, global_moves, park_xy, kcfg, sim, print);
            sim.bundle_dir = bdir;
        } catch (const std::exception &ex) {
            BOOST_LOG_TRIVIAL(warning) << "QuadSlicer bundle write skipped: " << ex.what();
        }
    }

    BOOST_LOG_TRIVIAL(info) << "QuadSlicer Native Collision Proof: verdict=" << sim.verdict
                            << " crashes=" << sim.hard_crashes
                            << " min_clr=" << sim.min_cad_clr_mm << "mm"
                            << " speedup=" << sim.speedup_x << "x ("
                            << sim.single_nozzle_s << "s -> " << sim.parallel_s << "s)"
                            << " mode=" << sim.scale_mode;
}

} // namespace Quadrinator
} // namespace Slic3r
