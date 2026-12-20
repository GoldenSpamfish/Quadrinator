#!/usr/bin/env python3
"""Apply Quadrinator Tier-2 Quad-Native Clipper2 Slicing Hooks to an OrcaSlicer Checkout.

Idempotent, auditable patcher so our OrcaSlicer fork can always be cleanly rebased
onto upstream OrcaSlicer releases.
"""

from __future__ import annotations

import shutil
import sys
from pathlib import Path


def patch_once(path: Path, marker: str, target: str, replacement: str) -> None:
    raw = path.read_text(encoding="utf-8")
    uses_crlf = "\r\n" in raw
    txt = raw.replace("\r\n", "\n")
    if marker in txt:
        print(f"  [SKIP] {path.name} already patched ({marker})")
        return
    if target not in txt:
        raise RuntimeError(f"Target snippet not found in {path}:\n{target[:200]}")
    if txt.count(target) != 1:
        raise RuntimeError(f"Target snippet matched {txt.count(target)} times in {path} (expected 1)")
    out = txt.replace(target, replacement, 1)
    if uses_crlf:
        out = out.replace("\n", "\r\n")
    path.write_text(out, encoding="utf-8")
    print(f"  [OK]   {path.name} ({marker})")


def main() -> int:
    if len(sys.argv) < 2:
        print("Usage: apply_quadrinator_patch.py <path/to/OrcaSlicer>")
        return 2
    orca_root = Path(sys.argv[1]).resolve()
    libslic3r = orca_root / "src" / "libslic3r"
    here = Path(__file__).resolve().parent

    # 0. Copy Quadrinator.hpp, Quadrinator.cpp, QuadrinatorCollision.hpp, QuadrinatorCollision.cpp
    for fn in ("Quadrinator.hpp", "Quadrinator.cpp", "QuadrinatorCollision.hpp", "QuadrinatorCollision.cpp"):
        src_b = (here / fn).read_bytes().replace(b"\r\n", b"\n")
        dst_p = libslic3r / fn
        if dst_p.exists() and dst_p.read_bytes() == src_b:
            print(f"  [SKIP] {fn} unchanged")
        else:
            dst_p.write_bytes(src_b)
            print(f"  [COPY] {fn} -> {dst_p}")

    # 1. CMakeLists.txt
    patch_once(
        libslic3r / "CMakeLists.txt",
        "Quadrinator.cpp",
        "    LayerRegion.cpp\n",
        "    LayerRegion.cpp\n    Quadrinator.hpp\n    Quadrinator.cpp\n",
    )
    patch_once(
        libslic3r / "CMakeLists.txt",
        "QuadrinatorCollision.cpp",
        "    Quadrinator.cpp\n",
        "    Quadrinator.cpp\n    QuadrinatorCollision.hpp\n    QuadrinatorCollision.cpp\n",
    )

    # 2. ExtrusionEntity.hpp
    patch_once(
        libslic3r / "ExtrusionEntity.hpp",
        "uint8_t quad_owner = 0;",
        "    // Orca: Wall index set by the perimeter generators, 0 for the outer wall, -1 if unset\n"
        "    int inset_idx = -1;\n",
        "    // Orca: Wall index set by the perimeter generators, 0 for the outer wall, -1 if unset\n"
        "    int inset_idx = -1;\n"
        "    // Quadrinator: native quadrant owner (0=unassigned, 1..4=Q1..Q4)\n"
        "    uint8_t quad_owner = 0;\n",
    )
    patch_once(
        libslic3r / "ExtrusionEntity.hpp",
        ": ExtrusionEntity(rhs)\n        , polyline(rhs.polyline)",
        "    ExtrusionPath(const ExtrusionPath &rhs)\n"
        "        : polyline(rhs.polyline)\n",
        "    ExtrusionPath(const ExtrusionPath &rhs)\n"
        "        : ExtrusionEntity(rhs)\n"
        "        , polyline(rhs.polyline)\n",
    )
    patch_once(
        libslic3r / "ExtrusionEntity.hpp",
        ": ExtrusionEntity(rhs)\n        , polyline(std::move(rhs.polyline))",
        "    ExtrusionPath(ExtrusionPath &&rhs)\n"
        "        : polyline(std::move(rhs.polyline))\n",
        "    ExtrusionPath(ExtrusionPath &&rhs)\n"
        "        : ExtrusionEntity(rhs)\n"
        "        , polyline(std::move(rhs.polyline))\n",
    )
    patch_once(
        libslic3r / "ExtrusionEntity.hpp",
        ": ExtrusionEntity(rhs)\n        , polyline(polyline)",
        "    ExtrusionPath(const Polyline3 &polyline, const ExtrusionPath &rhs)\n"
        "        : polyline(polyline)\n",
        "    ExtrusionPath(const Polyline3 &polyline, const ExtrusionPath &rhs)\n"
        "        : ExtrusionEntity(rhs)\n"
        "        , polyline(polyline)\n",
    )
    patch_once(
        libslic3r / "ExtrusionEntity.hpp",
        ": ExtrusionEntity(rhs)\n        , polyline(std::move(polyline))",
        "    ExtrusionPath(Polyline3 &&polyline, const ExtrusionPath &rhs)\n"
        "        : polyline(std::move(polyline))\n",
        "    ExtrusionPath(Polyline3 &&polyline, const ExtrusionPath &rhs)\n"
        "        : ExtrusionEntity(rhs)\n"
        "        , polyline(std::move(polyline))\n",
    )
    patch_once(
        libslic3r / "ExtrusionEntity.hpp",
        "this->polyline = rhs.polyline;\n        this->quad_owner = rhs.quad_owner;",
        "        this->polyline = rhs.polyline;\n"
        "        return *this;\n"
        "    }\n"
        "    ExtrusionPath& operator=(ExtrusionPath&& rhs) {\n",
        "        this->polyline = rhs.polyline;\n"
        "        this->quad_owner = rhs.quad_owner;\n"
        "        return *this;\n"
        "    }\n"
        "    ExtrusionPath& operator=(ExtrusionPath&& rhs) {\n",
    )
    patch_once(
        libslic3r / "ExtrusionEntity.hpp",
        "this->polyline = std::move(rhs.polyline);\n        this->quad_owner = rhs.quad_owner;",
        "        this->polyline = std::move(rhs.polyline);\n"
        "        return *this;\n"
        "    }\n",
        "        this->polyline = std::move(rhs.polyline);\n"
        "        this->quad_owner = rhs.quad_owner;\n"
        "        return *this;\n"
        "    }\n",
    )
    patch_once(
        libslic3r / "ExtrusionEntity.hpp",
        "this->quad_owner = path.quad_owner;",
        "    ExtrusionMultiPath(const ExtrusionPath &path) {this->paths.push_back(path); m_can_reverse = path.can_reverse(); }\n",
        "    ExtrusionMultiPath(const ExtrusionPath &path) {this->paths.push_back(path); m_can_reverse = path.can_reverse(); this->quad_owner = path.quad_owner; }\n",
    )
    patch_once(
        libslic3r / "ExtrusionEntity.hpp",
        "ExtrusionLoop(const ExtrusionPath &path, ExtrusionLoopRole role = elrDefault) : m_loop_role(role)\n        { this->paths.push_back(path); this->quad_owner = path.quad_owner; }",
        "    ExtrusionLoop(const ExtrusionPath &path, ExtrusionLoopRole role = elrDefault) : m_loop_role(role)\n"
        "        { this->paths.push_back(path); }\n"
        "    ExtrusionLoop(const ExtrusionPath &&path, ExtrusionLoopRole role = elrDefault) : m_loop_role(role)\n"
        "        { this->paths.emplace_back(std::move(path)); }\n",
        "    ExtrusionLoop(const ExtrusionPath &path, ExtrusionLoopRole role = elrDefault) : m_loop_role(role)\n"
        "        { this->paths.push_back(path); this->quad_owner = path.quad_owner; }\n"
        "    ExtrusionLoop(const ExtrusionPath &&path, ExtrusionLoopRole role = elrDefault) : m_loop_role(role)\n"
        "        { this->quad_owner = path.quad_owner; this->paths.emplace_back(std::move(path)); }\n",
    )
    patch_once(
        libslic3r / "ExtrusionEntity.hpp",
        "this->inset_idx = rhs.inset_idx;\n        this->quad_owner = rhs.quad_owner;",
        "        this->inset_idx = rhs.inset_idx;\n"
        "        return *this;\n"
        "    }\n"
        "    ExtrusionMultiPath &operator=(ExtrusionMultiPath &&rhs)\n"
        "    {\n"
        "        this->paths     = std::move(rhs.paths);\n"
        "        m_can_reverse   = rhs.m_can_reverse;\n"
        "        this->inset_idx = rhs.inset_idx;\n"
        "        return *this;\n",
        "        this->inset_idx = rhs.inset_idx;\n"
        "        this->quad_owner = rhs.quad_owner;\n"
        "        return *this;\n"
        "    }\n"
        "    ExtrusionMultiPath &operator=(ExtrusionMultiPath &&rhs)\n"
        "    {\n"
        "        this->paths     = std::move(rhs.paths);\n"
        "        m_can_reverse   = rhs.m_can_reverse;\n"
        "        this->inset_idx = rhs.inset_idx;\n"
        "        this->quad_owner = rhs.quad_owner;\n"
        "        return *this;\n",
    )

    # 3. ExtrusionEntityCollection.hpp & .cpp
    patch_once(
        libslic3r / "ExtrusionEntityCollection.hpp",
        "this->quad_owner = other.quad_owner;",
        "    ExtrusionEntityCollection(const ExtrusionEntityCollection &other) : no_sort(other.no_sort), is_reverse(other.is_reverse) { this->append(other.entities); }\n"
        "    ExtrusionEntityCollection(ExtrusionEntityCollection &&other) : entities(std::move(other.entities)), no_sort(other.no_sort), is_reverse(other.is_reverse) {}\n"
        "    explicit ExtrusionEntityCollection(const ExtrusionPaths &paths);\n"
        "    ExtrusionEntityCollection& operator=(const ExtrusionEntityCollection &other);\n"
        "    ExtrusionEntityCollection& operator=(ExtrusionEntityCollection &&other)\n"
        "    {\n"
        "        this->entities = std::move(other.entities);\n"
        "        this->no_sort  = other.no_sort;\n"
        "        is_reverse     = other.is_reverse;\n"
        "        return *this;\n"
        "    }\n",
        "    ExtrusionEntityCollection(const ExtrusionEntityCollection &other) : ExtrusionEntity(other), no_sort(other.no_sort), is_reverse(other.is_reverse) { this->append(other.entities); }\n"
        "    ExtrusionEntityCollection(ExtrusionEntityCollection &&other) : ExtrusionEntity(other), entities(std::move(other.entities)), no_sort(other.no_sort), is_reverse(other.is_reverse) {}\n"
        "    explicit ExtrusionEntityCollection(const ExtrusionPaths &paths);\n"
        "    ExtrusionEntityCollection& operator=(const ExtrusionEntityCollection &other);\n"
        "    ExtrusionEntityCollection& operator=(ExtrusionEntityCollection &&other)\n"
        "    {\n"
        "        this->entities = std::move(other.entities);\n"
        "        this->no_sort  = other.no_sort;\n"
        "        is_reverse     = other.is_reverse;\n"
        "        this->quad_owner = other.quad_owner;\n"
        "        return *this;\n"
        "    }\n",
    )
    patch_once(
        libslic3r / "ExtrusionEntityCollection.cpp",
        "this->quad_owner    = other.quad_owner;",
        "    this->no_sort       = other.no_sort;\n"
        "    return *this;\n"
        "}\n"
        "\n"
        "void ExtrusionEntityCollection::swap(ExtrusionEntityCollection &c)\n"
        "{\n"
        "    std::swap(this->entities, c.entities);\n"
        "    std::swap(this->no_sort, c.no_sort);\n",
        "    this->no_sort       = other.no_sort;\n"
        "    this->quad_owner    = other.quad_owner;\n"
        "    return *this;\n"
        "}\n"
        "\n"
        "void ExtrusionEntityCollection::swap(ExtrusionEntityCollection &c)\n"
        "{\n"
        "    std::swap(this->entities, c.entities);\n"
        "    std::swap(this->no_sort, c.no_sort);\n"
        "    std::swap(this->quad_owner, c.quad_owner);\n",
    )

    # 4. PrintConfig.hpp (enums, maps, and PrintObjectConfig options)
    patch_once(
        libslic3r / "PrintConfig.hpp",
        "enum QuadrinatorStaggerPattern",
        "enum SeamPosition {\n"
        "    spNearest, spAligned, spAlignedBack, spRear, spRandom\n"
        "};\n",
        "enum SeamPosition {\n"
        "    spNearest, spAligned, spAlignedBack, spRear, spRandom\n"
        "};\n"
        "\n"
        "// Quadrinator 4-Quadrant Native Slicing Enums\n"
        "enum QuadrinatorStaggerPattern {\n"
        "    qspOrthoCycle, qspEvenOdd, qspQuadCycle\n"
        "};\n"
        "enum QuadrinatorSeamMode {\n"
        "    qsmInterlockIslands, qsmSplitFillInterlock\n"
        "};\n"
        "enum QuadrinatorScaleMode {\n"
        "    qscmAuto, qscmSmallSpeed, qscmBalanced, qscmLargeDeterministic\n"
        "};\n",
    )
    patch_once(
        libslic3r / "PrintConfig.hpp",
        "CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(QuadrinatorStaggerPattern)",
        "CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(SeamPosition)\n",
        "CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(SeamPosition)\n"
        "CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(QuadrinatorStaggerPattern)\n"
        "CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(QuadrinatorSeamMode)\n"
        "CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(QuadrinatorScaleMode)\n",
    )
    patch_once(
        libslic3r / "PrintConfig.hpp",
        "quadrinator_enable",
        "    ((ConfigOptionBool,                staggered_inner_seams))\n",
        "    ((ConfigOptionBool,                staggered_inner_seams))\n"
        "    ((ConfigOptionBool,                quadrinator_enable))\n"
        "    ((ConfigOptionFloat,               quadrinator_seam_cx))\n"
        "    ((ConfigOptionFloat,               quadrinator_seam_cy))\n"
        "    ((ConfigOptionFloat,               quadrinator_stagger_delta))\n"
        "    ((ConfigOptionEnum<QuadrinatorStaggerPattern>, quadrinator_stagger_pattern))\n"
        "    ((ConfigOptionFloat,               quadrinator_max_reach))\n"
        "    ((ConfigOptionFloat,               quadrinator_seam_overlap))\n"
        "    ((ConfigOptionEnum<QuadrinatorSeamMode>, quadrinator_seam_mode))\n"
        "    ((ConfigOptionEnum<QuadrinatorScaleMode>, quadrinator_scale_mode))\n"
        "    ((ConfigOptionFloat,               quadrinator_infill_seam_keepout))\n",
    )

    # 5. PrintConfig.cpp
    patch_once(
        libslic3r / "PrintConfig.cpp",
        "CONFIG_OPTION_ENUM_DEFINE_STATIC_MAPS(QuadrinatorStaggerPattern)",
        "CONFIG_OPTION_ENUM_DEFINE_STATIC_MAPS(SeamPosition)\n",
        "CONFIG_OPTION_ENUM_DEFINE_STATIC_MAPS(SeamPosition)\n"
        "\n"
        "static t_config_enum_values s_keys_map_QuadrinatorStaggerPattern {\n"
        "    { \"ortho_cycle\", qspOrthoCycle },\n"
        "    { \"even_odd\",    qspEvenOdd },\n"
        "    { \"quad_cycle\",  qspQuadCycle }\n"
        "};\n"
        "CONFIG_OPTION_ENUM_DEFINE_STATIC_MAPS(QuadrinatorStaggerPattern)\n"
        "\n"
        "static t_config_enum_values s_keys_map_QuadrinatorSeamMode {\n"
        "    { \"interlock_islands\",   qsmInterlockIslands },\n"
        "    { \"split_fill_interlock\", qsmSplitFillInterlock }\n"
        "};\n"
        "CONFIG_OPTION_ENUM_DEFINE_STATIC_MAPS(QuadrinatorSeamMode)\n"
        "\n"
        "static t_config_enum_values s_keys_map_QuadrinatorScaleMode {\n"
        "    { \"auto\",                qscmAuto },\n"
        "    { \"small_speed\",         qscmSmallSpeed },\n"
        "    { \"balanced\",            qscmBalanced },\n"
        "    { \"large_deterministic\", qscmLargeDeterministic }\n"
        "};\n"
        "CONFIG_OPTION_ENUM_DEFINE_STATIC_MAPS(QuadrinatorScaleMode)\n",
    )
    patch_once(
        libslic3r / "PrintConfig.cpp",
        '"quadrinator_enable"',
        '    def = this->add("staggered_inner_seams", coBool);\n'
        '    def->label = L("Staggered inner seams");\n'
        '    def->category = L("Quality");\n'
        '    def->tooltip = L("This option causes the inner seams to be shifted backwards based on their depth, forming a zigzag pattern.");\n'
        '    def->mode = comAdvanced;\n'
        '    def->set_default_value(new ConfigOptionBool(false));\n',
        '    def = this->add("staggered_inner_seams", coBool);\n'
        '    def->label = L("Staggered inner seams");\n'
        '    def->category = L("Quality");\n'
        '    def->tooltip = L("This option causes the inner seams to be shifted backwards based on their depth, forming a zigzag pattern.");\n'
        '    def->mode = comAdvanced;\n'
        '    def->set_default_value(new ConfigOptionBool(false));\n'
        '\n'
        '    // Quadrinator 4-Quadrant Native Slicing Options\n'
        '    def = this->add("quadrinator_enable", coBool);\n'
        '    def->label = L("Enable Quadrinator 4-Quad Slicing");\n'
        '    def->category = L("Quality");\n'
        '    def->tooltip = L("Partition 2D polygons and fills natively into 4 staggered brick-wall quadrants (Q1..Q4) with hardware reach protection and native ;QUAD_OWNER G-code tags.");\n'
        '    def->set_default_value(new ConfigOptionBool(false));\n'
        '\n'
        '    def = this->add("quadrinator_seam_cx", coFloat);\n'
        '    def->label = L("Quadrinator seam X center");\n'
        '    def->sidetext = L("mm");\n'
        '    def->category = L("Quality");\n'
        '    def->set_default_value(new ConfigOptionFloat(128.0f));\n'
        '\n'
        '    def = this->add("quadrinator_seam_cy", coFloat);\n'
        '    def->label = L("Quadrinator seam Y center");\n'
        '    def->sidetext = L("mm");\n'
        '    def->category = L("Quality");\n'
        '    def->set_default_value(new ConfigOptionFloat(128.0f));\n'
        '\n'
        '    def = this->add("quadrinator_stagger_delta", coFloat);\n'
        '    def->label = L("Quadrinator stagger delta");\n'
        '    def->sidetext = L("mm");\n'
        '    def->min = 0.0f; def->max = 8.0f;\n'
        '    def->category = L("Quality");\n'
        '    def->set_default_value(new ConfigOptionFloat(1.5f));\n'
        '\n'
        '    def = this->add("quadrinator_stagger_pattern", coEnum);\n'
        '    def->label = L("Quadrinator stagger pattern");\n'
        '    def->category = L("Quality");\n'
        '    def->enum_keys_map = &ConfigOptionEnum<QuadrinatorStaggerPattern>::get_enum_values();\n'
        '    def->enum_values = {"ortho_cycle", "even_odd", "quad_cycle"};\n'
        '    def->enum_labels = {L("Ortho-Cycle (4-Phase)"), L("Even-Odd (2-Phase)"), L("Quad-Cycle (4-Corner)")};\n'
        '    def->set_default_value(new ConfigOptionEnum<QuadrinatorStaggerPattern>(qspOrthoCycle));\n'
        '\n'
        '    def = this->add("quadrinator_max_reach", coFloat);\n'
        '    def->label = L("Quadrinator hardware crossover reach");\n'
        '    def->sidetext = L("mm");\n'
        '    def->min = 1.0f; def->max = 60.0f;\n'
        '    def->category = L("Quality");\n'
        '    def->set_default_value(new ConfigOptionFloat(10.0f));\n'
        '\n'
        '    def = this->add("quadrinator_seam_overlap", coFloat);\n'
        '    def->label = L("Quadrinator brick-wall seam overlap");\n'
        '    def->sidetext = L("mm");\n'
        '    def->min = 0.0f; def->max = 2.0f;\n'
        '    def->category = L("Quality");\n'
        '    def->set_default_value(new ConfigOptionFloat(0.30f));\n'
        '\n'
        '    def = this->add("quadrinator_seam_mode", coEnum);\n'
        '    def->label = L("Quadrinator seam architecture");\n'
        '    def->category = L("Quality");\n'
        '    def->enum_keys_map = &ConfigOptionEnum<QuadrinatorSeamMode>::get_enum_values();\n'
        '    def->enum_values = {"interlock_islands", "split_fill_interlock"};\n'
        '    def->enum_labels = {L("Interlocking Quad Islands (Zero Cut Walls)"), L("Monolithic Outer + Native Quad Fill")};\n'
        '    def->set_default_value(new ConfigOptionEnum<QuadrinatorSeamMode>(qsmInterlockIslands));\n'
        '\n'
        '    def = this->add("quadrinator_scale_mode", coEnum);\n'
        '    def->label = L("Quadrinator scale strategy");\n'
        '    def->category = L("Quality");\n'
        '    def->tooltip = L("Auto selects SpeedBoat Async optimization on compact models and Deterministic Outer-to-Inner simplicity on large models.");\n'
        '    def->enum_keys_map = &ConfigOptionEnum<QuadrinatorScaleMode>::get_enum_values();\n'
        '    def->enum_values = {"auto", "small_speed", "balanced", "large_deterministic"};\n'
        '    def->enum_labels = {L("Auto (Adaptive Scale)"), L("Small · Max Speed"), L("Medium · Balanced"), L("Large · Deterministic Simplicity")};\n'
        '    def->set_default_value(new ConfigOptionEnum<QuadrinatorScaleMode>(qscmAuto));\n'
        '\n'
        '    def = this->add("quadrinator_infill_seam_keepout", coFloat);\n'
        '    def->label = L("Quadrinator sparse infill seam keepout");\n'
        '    def->sidetext = L("mm");\n'
        '    def->min = 0.0f; def->max = 10.0f;\n'
        '    def->category = L("Quality");\n'
        '    def->set_default_value(new ConfigOptionFloat(0.0f));\n',
    )

    # 6. Preset.cpp
    patch_once(
        libslic3r / "Preset.cpp",
        '"quadrinator_enable"',
        '    "staggered_inner_seams",\n',
        '    "staggered_inner_seams",\n'
        '    "quadrinator_enable",\n'
        '    "quadrinator_seam_cx",\n'
        '    "quadrinator_seam_cy",\n'
        '    "quadrinator_stagger_delta",\n'
        '    "quadrinator_stagger_pattern",\n'
        '    "quadrinator_max_reach",\n'
        '    "quadrinator_seam_overlap",\n'
        '    "quadrinator_seam_mode",\n'
        '    "quadrinator_scale_mode",\n'
        '    "quadrinator_infill_seam_keepout",\n',
    )

    # 7. LayerRegion.cpp (Per-quadrant PerimeterGenerator OR split_and_tag_perimeters)
    patch_once(
        libslic3r / "LayerRegion.cpp",
        '#include "Quadrinator.hpp"',
        '#include "SurfaceCollection.hpp"\n',
        '#include "SurfaceCollection.hpp"\n#include "Quadrinator.hpp"\n',
    )
    patch_once(
        libslic3r / "LayerRegion.cpp",
        "Quadrinator::split_surfaces_into_quads",
        "    if (this->layer()->object()->config().wall_generator.value == PerimeterGeneratorType::Arachne && !spiral_mode)\n"
        "        g.process_arachne();\n"
        "    else\n"
        "        g.process_classic();\n"
        "}\n",
        "    if (object_config.quadrinator_enable.value && !spiral_mode && object_config.quadrinator_seam_mode.value == qsmInterlockIslands) {\n"
        "        // Quadrinator Mode 1: Native Clipper2 Brick-Wall Quadrant Islands BEFORE PerimeterGenerator!\n"
        "        auto quad_slices = Quadrinator::split_surfaces_into_quads(*this->layer(), slices);\n"
        "        for (uint8_t q = 1; q <= 4; ++q) {\n"
        "            if (quad_slices[q - 1].empty())\n"
        "                continue;\n"
        "            const size_t p_before = this->perimeters.entities.size();\n"
        "            const size_t t_before = this->thin_fills.entities.size();\n"
        "            PerimeterGenerator qg(\n"
        "                &quad_slices[q - 1],\n"
        "                &compatible_regions,\n"
        "                this->layer()->height,\n"
        "                this->layer()->slice_z,\n"
        "                this->flow(frPerimeter),\n"
        "                &region_config,\n"
        "                &this->layer()->object()->config(),\n"
        "                &print_config,\n"
        "                false,\n"
        "                model_rotation_rad,\n"
        "                &this->perimeters,\n"
        "                &this->thin_fills,\n"
        "                fill_surfaces,\n"
        "                fill_no_overlap\n"
        "            );\n"
        "            qg.upper_slices = g.upper_slices;\n"
        "            qg.upper_slices_same_region = g.upper_slices_same_region;\n"
        "            qg.layer_id = g.layer_id;\n"
        "            qg.ext_perimeter_flow = g.ext_perimeter_flow;\n"
        "            qg.overhang_flow = g.overhang_flow;\n"
        "            qg.solid_infill_flow = g.solid_infill_flow;\n"
        "            qg.lower_slices = g.lower_slices;\n"
        "            if (object_config.wall_generator.value == PerimeterGeneratorType::Arachne)\n"
        "                qg.process_arachne();\n"
        "            else\n"
        "                qg.process_classic();\n"
        "            for (size_t i = p_before; i < this->perimeters.entities.size(); ++i)\n"
        "                Quadrinator::tag_entity_recursive(this->perimeters.entities[i], q);\n"
        "            for (size_t i = t_before; i < this->thin_fills.entities.size(); ++i)\n"
        "                Quadrinator::tag_entity_recursive(this->thin_fills.entities[i], q);\n"
        "        }\n"
        "        return;\n"
        "    }\n"
        "\n"
        "    if (this->layer()->object()->config().wall_generator.value == PerimeterGeneratorType::Arachne && !spiral_mode)\n"
        "        g.process_arachne();\n"
        "    else\n"
        "        g.process_classic();\n"
        "\n"
        "    if (object_config.quadrinator_enable.value && !spiral_mode)\n"
        "        Quadrinator::split_and_tag_perimeters(*this->layer(), this->perimeters, this->thin_fills);\n"
        "}\n",
    )

    # 8. Fill/Fill.cpp (Native Clipper2 Quad-Bounded Fill ExPolygons + Bridge Protection!)
    patch_once(
        libslic3r / "Fill" / "Fill.cpp",
        '#include "../Quadrinator.hpp"',
        '#include "../Print.hpp"\n',
        '#include "../Print.hpp"\n#include "../Quadrinator.hpp"\n',
    )
    patch_once(
        libslic3r / "Fill" / "Fill.cpp",
        "Quadrinator::split_fill_expolygon",
        "            f->no_overlap_expolygons = intersection_ex(\n"
        "                ClipperUtils::clip_clipper_polygons_with_subject_bbox(surface_fill.no_overlap_expolygons, no_overlap_bbox),\n"
        "                ExPolygons() = {expoly}, ApplySafetyOffset::Yes);\n"
        "            if (params.symmetric_infill_y_axis) {\n"
        "                params.symmetric_y_axis = f->extended_object_bounding_box().center().x();\n"
        "                expoly.symmetric_y(params.symmetric_y_axis);\n"
        "            }\n"
        "\n"
        "\t\t\t// Spacing is modified by the filler to indicate adjustments. Reset it for each expolygon.\n"
        "\t\t\tf->spacing = surface_fill.params.spacing;\n"
        "\t\t\tsurface_fill.surface.expolygon = std::move(expoly);\n"
        "\n"
        "\t\t\tif(surface_fill.params.bridge && surface_fill.surface.is_external() && surface_fill.params.density > 99.0){\n"
        "\t\t\t\tparams.density = layerm->region().config().bridge_density.get_abs_value(1.0);\n"
        "\t\t\t\tparams.dont_adjust = true;\n"
        "\t\t\t}\n"
        "            if(surface_fill.surface.is_internal_bridge()){\n"
        "                params.density = f->print_object_config->internal_bridge_density.get_abs_value(1.0);\n"
        "                params.dont_adjust = true;\n"
        "            }\n"
        "            // Orca: Elephant foot compensation for solid layers above bottommost by infill density manipulation.\n"
        "            float elefant_density = f->print_object_config->elefant_foot_layers_density.get_abs_value(1.0);\n"
        "            if (!is_approx(elefant_density, 1.0f) && surface_fill.surface.is_solid_infill()) {\n"
        "                size_t elefant_layers = f->print_object_config->elefant_foot_compensation_layers.value;\n"
        "                if (f->layer_id > 0 && f->layer_id <= elefant_layers)\n"
        "                    params.density = 1.0f - (1.0f - elefant_density) * (elefant_layers - (f->layer_id - 1)) / elefant_layers; // Reverse calculation - The higher layer number means the higher density. Counting starts from the second layer.\n"
        "            }\n"
        "            // make fill\n"
        "\t\t\tf->fill_surface_extrusion(&surface_fill.surface,\n"
        "\t\t\t\tparams,\n"
        "\t\t\t\tm_regions[surface_fill.region_id]->fills.entities);\n"
        "\t\t}\n",
        "            ExPolygons base_no_overlap = intersection_ex(\n"
        "                ClipperUtils::clip_clipper_polygons_with_subject_bbox(surface_fill.no_overlap_expolygons, no_overlap_bbox),\n"
        "                ExPolygons() = {expoly}, ApplySafetyOffset::Yes);\n"
        "            const bool quad_on = this->object()->config().quadrinator_enable.value;\n"
        "            if (params.symmetric_infill_y_axis) {\n"
        "                params.symmetric_y_axis = f->extended_object_bounding_box().center().x();\n"
        "                if (!quad_on)\n"
        "                    expoly.symmetric_y(params.symmetric_y_axis);\n"
        "            }\n"
        "\n"
        "\t\t\t// Spacing is modified by the filler to indicate adjustments. Reset it for each expolygon.\n"
        "\t\t\tf->spacing = surface_fill.params.spacing;\n"
        "\t\t\tsurface_fill.surface.expolygon = std::move(expoly);\n"
        "\n"
        "\t\t\tif(surface_fill.params.bridge && surface_fill.surface.is_external() && surface_fill.params.density > 99.0){\n"
        "\t\t\t\tparams.density = layerm->region().config().bridge_density.get_abs_value(1.0);\n"
        "\t\t\t\tparams.dont_adjust = true;\n"
        "\t\t\t}\n"
        "            if(surface_fill.surface.is_internal_bridge()){\n"
        "                params.density = f->print_object_config->internal_bridge_density.get_abs_value(1.0);\n"
        "                params.dont_adjust = true;\n"
        "            }\n"
        "            // Orca: Elephant foot compensation for solid layers above bottommost by infill density manipulation.\n"
        "            float elefant_density = f->print_object_config->elefant_foot_layers_density.get_abs_value(1.0);\n"
        "            if (!is_approx(elefant_density, 1.0f) && surface_fill.surface.is_solid_infill()) {\n"
        "                size_t elefant_layers = f->print_object_config->elefant_foot_compensation_layers.value;\n"
        "                if (f->layer_id > 0 && f->layer_id <= elefant_layers)\n"
        "                    params.density = 1.0f - (1.0f - elefant_density) * (elefant_layers - (f->layer_id - 1)) / elefant_layers; // Reverse calculation - The higher layer number means the higher density. Counting starts from the second layer.\n"
        "            }\n"
        "            // make fill (Quadrinator: partition UN-MIRRORED fill polygons & no_overlap_expolygons natively per quadrant BEFORE symmetric_y!)\n"
        "            auto &dst_fills = m_regions[surface_fill.region_id]->fills.entities;\n"
        "            if (quad_on) {\n"
        "                static thread_local size_t q_fill_salt = 0;\n"
        "                auto q_pieces = Quadrinator::split_fill_expolygon(*this, surface_fill.surface, surface_fill.surface.expolygon, ++q_fill_salt);\n"
        "                for (auto &[q_id, sub_ep] : q_pieces) {\n"
        "                    f->no_overlap_expolygons = base_no_overlap.empty()\n"
        "                        ? ExPolygons{}\n"
        "                        : intersection_ex(base_no_overlap, ExPolygons{sub_ep}, ApplySafetyOffset::Yes);\n"
        "                    if (params.symmetric_infill_y_axis)\n"
        "                        sub_ep.symmetric_y(params.symmetric_y_axis);\n"
        "                    const size_t f_before = dst_fills.size();\n"
        "                    f->spacing = surface_fill.params.spacing;\n"
        "                    surface_fill.surface.expolygon = std::move(sub_ep);\n"
        "                    f->fill_surface_extrusion(&surface_fill.surface, params, dst_fills);\n"
        "                    for (size_t fi = f_before; fi < dst_fills.size(); ++fi)\n"
        "                        Quadrinator::tag_entity_recursive(dst_fills[fi], q_id);\n"
        "                }\n"
        "            } else {\n"
        "                f->no_overlap_expolygons = std::move(base_no_overlap);\n"
        "                f->fill_surface_extrusion(&surface_fill.surface, params, dst_fills);\n"
        "            }\n"
        "        }\n",
    )
    patch_once(
        libslic3r / "Fill" / "Fill.cpp",
        "quad_ironing_pieces",
        "        Surface surface_fill(stTop, ExPolygon());\n"
        "        for (ExPolygon &expoly : ironing_areas) {\n"
        "\t\t\tsurface_fill.expolygon = std::move(expoly);\n"
        "\t\t\tPolylines polylines;\n"
        "\t\t\ttry {\n"
        "\t\t\t\tpolylines = f->fill_surface(&surface_fill, fill_params);\n"
        "\t\t\t} catch (InfillFailedException &) {\n"
        "\t\t\t}\n"
        "\t        if (! polylines.empty()) {\n"
        "\t\t        // Save into layer.\n"
        "\t\t\t\tExtrusionEntityCollection *eec = nullptr;\n"
        "\t\t        ironing_params.layerm->fills.entities.push_back(eec = new ExtrusionEntityCollection());\n"
        "\t\t        // Don't sort the ironing infill lines as they are monotonicly ordered.\n"
        "\t\t\t\teec->no_sort = true;\n"
        "\t\t        extrusion_entities_append_paths(\n"
        "\t\t            eec->entities, std::move(polylines),\n"
        "\t\t            erIroning,\n"
        "\t\t            flow_mm3_per_mm, extrusion_width, float(extrusion_height));\n"
        "\t\t    }\n"
        "\t\t}\n",
        "        Surface surface_fill(stTop, ExPolygon());\n"
        "        const bool quad_iron_on = this->object()->config().quadrinator_enable.value;\n"
        "        for (ExPolygon &expoly : ironing_areas) {\n"
        "            std::vector<std::pair<uint8_t, ExPolygon>> quad_ironing_pieces;\n"
        "            if (quad_iron_on) {\n"
        "                quad_ironing_pieces = Quadrinator::split_fill_expolygon(*this, surface_fill, expoly, 0);\n"
        "            } else {\n"
        "                quad_ironing_pieces.emplace_back(uint8_t(0), std::move(expoly));\n"
        "            }\n"
        "            for (auto &[q_id, sub_ep] : quad_ironing_pieces) {\n"
        "                surface_fill.expolygon = std::move(sub_ep);\n"
        "                Polylines polylines;\n"
        "                try {\n"
        "                    polylines = f->fill_surface(&surface_fill, fill_params);\n"
        "                } catch (InfillFailedException &) {\n"
        "                }\n"
        "                if (! polylines.empty()) {\n"
        "                    ExtrusionEntityCollection *eec = nullptr;\n"
        "                    ironing_params.layerm->fills.entities.push_back(eec = new ExtrusionEntityCollection());\n"
        "                    eec->no_sort = true;\n"
        "                    extrusion_entities_append_paths(\n"
        "                        eec->entities, std::move(polylines),\n"
        "                        erIroning,\n"
        "                        flow_mm3_per_mm, extrusion_width, float(extrusion_height));\n"
        "                    if (q_id >= 1 && q_id <= 4)\n"
        "                        Quadrinator::tag_entity_recursive(eec, q_id);\n"
        "                }\n"
        "            }\n"
        "        }\n",
    )
    patch_once(
        libslic3r / "Fill" / "Fill.cpp",
        "collection.quad_owner = thin_fill->quad_owner;",
        "\t        ExtrusionEntityCollection &collection = *(new ExtrusionEntityCollection());\n"
        "\t        layerm->fills.entities.push_back(&collection);\n"
        "\t        collection.entities.push_back(thin_fill->clone());\n",
        "\t        ExtrusionEntityCollection &collection = *(new ExtrusionEntityCollection());\n"
        "\t        collection.quad_owner = thin_fill->quad_owner;\n"
        "\t        layerm->fills.entities.push_back(&collection);\n"
        "\t        collection.entities.push_back(thin_fill->clone());\n",
    )

    # 9. GCode.hpp & GCode.cpp (Native ;QUAD_SPLIT & ;QUAD_OWNER emission!)
    patch_once(
        libslic3r / "GCode.hpp",
        "m_last_quad_owner",
        "    ExtrusionRole                       m_last_processor_extrusion_role;\n",
        "    ExtrusionRole                       m_last_processor_extrusion_role;\n"
        "    uint8_t                             m_last_quad_owner{0};\n"
        "    uint8_t                             m_active_quad_owner{0};\n",
    )
    patch_once(
        libslic3r / "GCode.cpp",
        '#include "Quadrinator.hpp"',
        '#include "Print.hpp"\n',
        '#include "Print.hpp"\n#include "Quadrinator.hpp"\n',
    )
    patch_once(
        libslic3r / "GCode.cpp",
        ";QUAD_SPLIT X=",
        "    if (!m_config.layer_change_gcode.value.empty())\n"
        "        gcode += this->process_layer_change_gcode(print, print_z, most_used_extruder, has_wipe_tower);\n",
        "    if (!m_config.layer_change_gcode.value.empty())\n"
        "        gcode += this->process_layer_change_gcode(print, print_z, most_used_extruder, has_wipe_tower);\n"
        "    if (m_last_quad_owner != 0) {\n"
        "        gcode += \";QUAD_OWNER Q0\\n\";\n"
        "    }\n"
        "    m_last_quad_owner = 0;\n"
        "    m_active_quad_owner = 0;\n"
        "    if (object_layer != nullptr && object_layer->object()->config().quadrinator_enable.value) {\n"
        "        const auto qsp = Quadrinator::compute_layer_split(*object_layer);\n"
        "        char qbuf[192];\n"
        "        std::snprintf(qbuf, sizeof(qbuf),\n"
        "            \";QUAD_SPLIT X=%.3f Y=%.3f DX=%.3f DY=%.3f MODE=%s SCALE=%s REACH=%.2f\\n\",\n"
        "            qsp.bed_x_split_mm, qsp.bed_y_split_mm, qsp.dx_mm, qsp.dy_mm,\n"
        "            Quadrinator::seam_mode_name(object_layer->object()->config().quadrinator_seam_mode.value),\n"
        "            Quadrinator::scale_mode_name(Quadrinator::resolve_scale_mode(*object_layer->object())),\n"
        "            double(object_layer->object()->config().quadrinator_max_reach.value));\n"
        "        gcode += qbuf;\n"
        "    }\n",
    )
    patch_once(
        libslic3r / "GCode.cpp",
        "uint8_t prev_quad_owner = m_active_quad_owner;",
        "    if (const ExtrusionPath* path = dynamic_cast<const ExtrusionPath*>(&entity))\n"
        "        return this->extrude_path(*path, description, speed);\n"
        "    else if (const ExtrusionMultiPath* multipath = dynamic_cast<const ExtrusionMultiPath*>(&entity))\n"
        "        return this->extrude_multi_path(*multipath, description, speed);\n"
        "    else if (const ExtrusionLoop* loop = dynamic_cast<const ExtrusionLoop*>(&entity))\n"
        "        return this->extrude_loop(*loop, description, speed, region_perimeters, nullptr, wipe_support);\n"
        "    else\n"
        "        throw Slic3r::InvalidArgument(\"Invalid argument supplied to extrude()\");\n"
        "    return \"\";\n",
        "    uint8_t prev_quad_owner = m_active_quad_owner;\n"
        "    if (entity.quad_owner >= 1 && entity.quad_owner <= 4)\n"
        "        m_active_quad_owner = entity.quad_owner;\n"
        "    std::string out_gc;\n"
        "    if (const ExtrusionPath* path = dynamic_cast<const ExtrusionPath*>(&entity))\n"
        "        out_gc = this->extrude_path(*path, description, speed);\n"
        "    else if (const ExtrusionMultiPath* multipath = dynamic_cast<const ExtrusionMultiPath*>(&entity))\n"
        "        out_gc = this->extrude_multi_path(*multipath, description, speed);\n"
        "    else if (const ExtrusionLoop* loop = dynamic_cast<const ExtrusionLoop*>(&entity))\n"
        "        out_gc = this->extrude_loop(*loop, description, speed, region_perimeters, nullptr, wipe_support);\n"
        "    else {\n"
        "        m_active_quad_owner = prev_quad_owner;\n"
        "        throw Slic3r::InvalidArgument(\"Invalid argument supplied to extrude()\");\n"
        "    }\n"
        "    m_active_quad_owner = prev_quad_owner;\n"
        "    return out_gc;\n",
    )
    patch_once(
        libslic3r / "GCode.cpp",
        "const uint8_t prev_q_in = m_active_quad_owner;",
        "                        for (ExtrusionEntity *ee : chained.entities)\n"
        "                            gcode += this->extrude_entity(*ee, extrusion_name);\n",
        "                        const uint8_t prev_q_in = m_active_quad_owner;\n"
        "                        if (eec->quad_owner >= 1 && eec->quad_owner <= 4)\n"
        "                            m_active_quad_owner = eec->quad_owner;\n"
        "                        for (ExtrusionEntity *ee : chained.entities)\n"
        "                            gcode += this->extrude_entity(*ee, extrusion_name);\n"
        "                        m_active_quad_owner = prev_q_in;\n",
    )
    patch_once(
        libslic3r / "GCode.cpp",
        "quad_spatial_owner",
        "    if (path.role() != m_last_processor_extrusion_role) {\n"
        "        m_last_processor_extrusion_role = path.role();\n"
        "        sprintf(buf, \";%s%s\\n\", GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Role).c_str(), ExtrusionEntity::role_to_string(m_last_processor_extrusion_role).c_str());\n"
        "        gcode += buf;\n"
        "    }\n",
        "    uint8_t q_eff = (path.quad_owner >= 1 && path.quad_owner <= 4) ? path.quad_owner : m_active_quad_owner;\n"
        "    // Spatial classification + hardware-reach safety net for rafts, brims, skirts, supports, and any multi-object plate (quad_spatial_owner)\n"
        "    const PrintObjectConfig *qcfg_ptr = nullptr;\n"
        "    if (m_curr_print != nullptr) {\n"
        "        for (const PrintObject *po : m_curr_print->objects()) {\n"
        "            if (po != nullptr && po->config().quadrinator_enable.value) { qcfg_ptr = &po->config(); break; }\n"
        "        }\n"
        "    }\n"
        "    if (qcfg_ptr != nullptr && !path.polyline.points.empty()) {\n"
        "        const double qcx = qcfg_ptr->quadrinator_seam_cx.value;\n"
        "        const double qcy = qcfg_ptr->quadrinator_seam_cy.value;\n"
        "        const double qmr = qcfg_ptr->quadrinator_max_reach.value + 0.15;\n"
        "        const Vec2d plate_off = m_writer.get_xy_offset().cast<double>();\n"
        "        if (q_eff >= 1 && q_eff <= 4) {\n"
        "            // Hard hardware reach guard: if a tagged path ever exceeds q_eff's physical reach, fall back to spatial re-classification!\n"
        "            for (const auto &pt : path.polyline.points) {\n"
        "                const Vec2d g_xy = this->point_to_gcode(Point(pt.x(), pt.y())) - plate_off;\n"
        "                const double ix = (q_eff == 1 || q_eff == 4) ? (qcx - g_xy.x()) : (g_xy.x() - qcx);\n"
        "                const double iy = (q_eff == 1 || q_eff == 2) ? (qcy - g_xy.y()) : (g_xy.y() - qcy);\n"
        "                if (ix > qmr || iy > qmr) { q_eff = 0; break; }\n"
        "            }\n"
        "        }\n"
        "        if (q_eff == 0) {\n"
        "            uint8_t q_all = 0;\n"
        "            bool same_q = true;\n"
        "            for (const auto &pt : path.polyline.points) {\n"
        "                const Vec2d g_xy = this->point_to_gcode(Point(pt.x(), pt.y())) - plate_off;\n"
        "                const uint8_t qp = (g_xy.x() >= qcx) ? ((g_xy.y() >= qcy) ? 1 : 4) : ((g_xy.y() >= qcy) ? 2 : 3);\n"
        "                if (q_all == 0) q_all = qp;\n"
        "                else if (q_all != qp) { same_q = false; break; }\n"
        "            }\n"
        "            // Wholly in one quadrant -> tag directly; seam-crossing -> emit Q0 for per-segment spatial resolution\n"
        "            q_eff = same_q ? q_all : 0;\n"
        "        }\n"
        "    }\n"
        "    if (q_eff != m_last_quad_owner) {\n"
        "        m_last_quad_owner = q_eff;\n"
        "        if (q_eff >= 1 && q_eff <= 4) {\n"
        "            std::snprintf(buf, sizeof(buf), \";QUAD_OWNER Q%u\\n\", static_cast<unsigned>(q_eff));\n"
        "            gcode += buf;\n"
        "        } else {\n"
        "            gcode += \";QUAD_OWNER Q0\\n\";\n"
        "        }\n"
        "    }\n"
        "    if (path.role() != m_last_processor_extrusion_role) {\n"
        "        m_last_processor_extrusion_role = path.role();\n"
        "        sprintf(buf, \";%s%s\\n\", GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Role).c_str(), ExtrusionEntity::role_to_string(m_last_processor_extrusion_role).c_str());\n"
        "        gcode += buf;\n"
        "    }\n",
    )

    # 10. GUI Tab.cpp — expose native "Quadrinator 4-Quad" option group inside OrcaSlicer Quality tab!
    gui_tab = orca_root / "src" / "slic3r" / "GUI" / "Tab.cpp"
    if gui_tab.exists():
        patch_once(
            gui_tab,
            'new_optgroup(L("Quadrinator 4-Quad")',
            '        optgroup->append_single_option_line("retract_after_outer_wall", "quality_settings_seam#retract-after-outer-wall");\n',
            '        optgroup->append_single_option_line("retract_after_outer_wall", "quality_settings_seam#retract-after-outer-wall");\n'
            '\n'
            '        optgroup = page->new_optgroup(L("Quadrinator 4-Quad"), L"param_seam");\n'
            '        optgroup->append_single_option_line("quadrinator_enable");\n'
            '        optgroup->append_single_option_line("quadrinator_seam_mode");\n'
            '        optgroup->append_single_option_line("quadrinator_scale_mode");\n'
            '        optgroup->append_single_option_line("quadrinator_seam_cx");\n'
            '        optgroup->append_single_option_line("quadrinator_seam_cy");\n'
            '        optgroup->append_single_option_line("quadrinator_stagger_delta");\n'
            '        optgroup->append_single_option_line("quadrinator_stagger_pattern");\n'
            '        optgroup->append_single_option_line("quadrinator_max_reach");\n'
            '        optgroup->append_single_option_line("quadrinator_seam_overlap");\n'
            '        optgroup->append_single_option_line("quadrinator_infill_seam_keepout");\n',
        )

    # 11. GCodeProcessor.hpp & .cpp — parse ;QUAD_OWNER Q1..Q4 into MoveVertex::quad_owner for native 3D preview
    gp_hpp = libslic3r / "GCode" / "GCodeProcessor.hpp"
    gp_cpp = libslic3r / "GCode" / "GCodeProcessor.cpp"
    patch_once(
        gp_hpp,
        "uint8_t quad_owner{ 0 };",
        "            int  object_label_id{-1};\n"
        "            float print_z{0.0f};\n",
        "            int  object_label_id{-1};\n"
        "            float print_z{0.0f};\n"
        "            uint8_t quad_owner{ 0 };\n",
    )
    patch_once(
        gp_hpp,
        "bool has_quadrinator_owners{ false };",
        "        float belt_tilt_angle{ 0.f };\n",
        "        float belt_tilt_angle{ 0.f };\n"
        "        bool has_quadrinator_owners{ false };\n",
    )
    patch_once(
        gp_hpp,
        "has_quadrinator_owners = std::forward<Other>(other).has_quadrinator_owners;",
        "            belt_tilt_angle = std::forward<Other>(other).belt_tilt_angle;\n",
        "            belt_tilt_angle = std::forward<Other>(other).belt_tilt_angle;\n"
        "            has_quadrinator_owners = std::forward<Other>(other).has_quadrinator_owners;\n",
    )
    patch_once(
        gp_hpp,
        "uint8_t m_quad_owner{ 0 };",
        "        float m_print_z{0.0f};\n",
        "        float m_print_z{0.0f};\n"
        "        uint8_t m_quad_owner{ 0 };\n",
    )
    patch_once(
        gp_cpp,
        "has_quadrinator_owners = false;",
        "    belt_tilt_angle = 0.f;\n",
        "    belt_tilt_angle = 0.f;\n"
        "    has_quadrinator_owners = false;\n",
    )
    patch_once(
        gp_cpp,
        "m_quad_owner = 0;",
        "    m_travel_dist = 0.0f;\n",
        "    m_travel_dist = 0.0f;\n"
        "    m_quad_owner = 0;\n",
    )
    patch_once(
        gp_cpp,
        'boost::starts_with(comment, "QUAD_OWNER Q")',
        "    // extrusion role tag\n"
        "    if (boost::starts_with(comment, reserved_tag(ETags::Role))) {\n",
        "    // Quadrinator native quadrant ownership tag (;QUAD_OWNER Q1..Q4 / Q0)\n"
        "    if (boost::starts_with(comment, \"QUAD_OWNER Q\") && comment.size() >= 13) {\n"
        "        const char qc = comment[12];\n"
        "        if (qc >= '1' && qc <= '4') {\n"
        "            m_quad_owner = static_cast<uint8_t>(qc - '0');\n"
        "            m_result.has_quadrinator_owners = true;\n"
        "        } else {\n"
        "            m_quad_owner = 0;\n"
        "        }\n"
        "        return;\n"
        "    }\n"
        "\n"
        "    // extrusion role tag\n"
        "    if (boost::starts_with(comment, reserved_tag(ETags::Role))) {\n",
    )
    patch_once(
        gp_cpp,
        "m_print_z,\n        m_quad_owner",
        "        m_object_label_id,\n"
        "        m_print_z\n"
        "    });\n",
        "        m_object_label_id,\n"
        "        m_print_z,\n"
        "        m_quad_owner\n"
        "    });\n",
    )

    # 12. LibVGCodeWrapper.cpp — spatial Q1..Q4 fallback for supports/rafts/brims + parallel 4-quad layer interleaver!
    lw_cpp = orca_root / "src" / "slic3r" / "GUI" / "LibVGCode" / "LibVGCodeWrapper.cpp"
    if lw_cpp.exists():
        patch_once(
            lw_cpp,
            "const bool quad_mode = result.has_quadrinator_owners;",
            "    ret.tools_colors = convert_filament_colors(str_tool_colors);\n"
            "    ret.color_print_colors = convert_filament_colors(str_color_print_colors.empty() ? str_tool_colors : str_color_print_colors);\n"
            "\n"
            "    const std::vector<Slic3r::GCodeProcessorResult::MoveVertex>& moves = result.moves;\n"
            "    // One vertex per move after the first, plus a phantom in front of every path start. Reserving\n"
            "    // the exact count leaves nothing to shrink afterwards, and shrinking would copy the whole array\n"
            "    // while both copies are alive.\n"
            "    size_t vertices_count = moves.empty() ? 0 : moves.size() - 1;\n"
            "    for (size_t i = 1; i < moves.size(); ++i)\n"
            "        if (starts_path(moves[i - 1], moves[i], i == 1))\n"
            "            ++vertices_count;\n",
            "    const bool quad_mode = result.has_quadrinator_owners;\n"
            "    const float q_world_cx = result.quad_sim.valid ? (result.quad_sim.plate_origin_x + result.quad_sim.seam_cx) : 128.0f;\n"
            "    const float q_world_cy = result.quad_sim.valid ? (result.quad_sim.plate_origin_y + result.quad_sim.seam_cy) : 128.0f;\n"
            "    auto resolve_vis_ext = [&](const Slic3r::GCodeProcessorResult::MoveVertex& prev_m,\n"
            "                               const Slic3r::GCodeProcessorResult::MoveVertex& curr_m) -> uint8_t {\n"
            "        if (!quad_mode)\n"
            "            return static_cast<uint8_t>(curr_m.extruder_id);\n"
            "        if (curr_m.quad_owner >= 1 && curr_m.quad_owner <= 4)\n"
            "            return static_cast<uint8_t>(curr_m.quad_owner - 1);\n"
            "        // Spatial fallback for untagged rafts, brims, skirts, and seam-crossing supports (never default to Q1 Orange!)\n"
            "        const float mx = 0.5f * (prev_m.position.x() + curr_m.position.x());\n"
            "        const float my = 0.5f * (prev_m.position.y() + curr_m.position.y());\n"
            "        return static_cast<uint8_t>((mx >= q_world_cx) ? ((my >= q_world_cy) ? 0 : 3) : ((my >= q_world_cy) ? 1 : 2));\n"
            "    };\n"
            "    if (quad_mode) {\n"
            "        // Quadrinator Q1..Q4 high-contrast palette: Q1 Orange, Q2 Teal, Q3 Amber, Q4 Violet\n"
            "        const std::vector<std::string> q_pal = { \"#F26C1D\", \"#2EC4B6\", \"#E6B800\", \"#A78BFA\" };\n"
            "        ret.tools_colors = convert_filament_colors(q_pal);\n"
            "        ret.color_print_colors = ret.tools_colors;\n"
            "    } else {\n"
            "        ret.tools_colors = convert_filament_colors(str_tool_colors);\n"
            "        ret.color_print_colors = convert_filament_colors(str_color_print_colors.empty() ? str_tool_colors : str_color_print_colors);\n"
            "    }\n"
            "\n"
            "    const std::vector<Slic3r::GCodeProcessorResult::MoveVertex>& moves = result.moves;\n"
            "    auto starts_path_quad = [&](size_t idx) -> bool {\n"
            "        if (starts_path(moves[idx - 1], moves[idx], idx == 1))\n"
            "            return true;\n"
            "        if (quad_mode && idx >= 2) {\n"
            "            const EOptionType opt = move_type_to_option(convert(moves[idx].type));\n"
            "            if (opt == EOptionType::COUNT || opt == EOptionType::Travels || opt == EOptionType::Wipes) {\n"
            "                if (resolve_vis_ext(moves[idx - 2], moves[idx - 1]) != resolve_vis_ext(moves[idx - 1], moves[idx]))\n"
            "                    return true;\n"
            "            }\n"
            "        }\n"
            "        return false;\n"
            "    };\n"
            "    size_t vertices_count = moves.empty() ? 0 : moves.size() - 1;\n"
            "    for (size_t i = 1; i < moves.size(); ++i)\n"
            "        if (starts_path_quad(i))\n"
            "            ++vertices_count;\n",
        )
        patch_once(
            lw_cpp,
            "const uint8_t vis_ext_id = resolve_vis_ext(prev, curr);",
            "        if (starts_path(prev, curr, i == 1)) {\n"
            "            // to allow libvgcode to properly detect the start/end of a path we need to add a 'phantom' vertex\n"
            "            // equal to the current one with the exception of the position, which should match the previous move position,\n"
            "            // and the times, which are set to zero\n"
            "#if VGCODE_ENABLE_COG_AND_TOOL_MARKERS\n"
            "            const libvgcode::PathVertex vertex = { xform_pos(prev.position), curr.height, curr.width, curr.feedrate, prev.actual_feedrate,\n"
            "                curr.mm3_per_mm, curr.fan_speed, curr.temperature, 0.0f, curr_role, curr_type,\n"
            "                static_cast<uint32_t>(curr.gcode_id), layer_id,\n"
            "                static_cast<uint8_t>(curr.extruder_id), static_cast<uint8_t>(curr.cp_color_id), { 0.0f, 0.0f },\n"
            "                /* ORCA: Add Pressure Advance visualization support */ 0.0f, curr.pressure_advance,\n"
            "                /* ORCA: Add Acceleration visualization support */ curr.acceleration,\n"
            "                /* ORCA: Add Jerk visualization support */ curr.jerk };\n"
            "#else\n"
            "            const libvgcode::PathVertex vertex = { xform_pos(prev.position), curr.height, curr.width, curr.feedrate, prev.actual_feedrate,\n"
            "                curr.mm3_per_mm, curr.fan_speed, curr.temperature, curr_role, curr_type,\n"
            "                static_cast<uint32_t>(curr.gcode_id), layer_id,\n"
            "                static_cast<uint8_t>(curr.extruder_id), static_cast<uint8_t>(curr.cp_color_id), { 0.0f, 0.0f },\n"
            "                /* ORCA: Add Pressure Advance visualization support */ 0.0f, curr.pressure_advance,\n"
            "                /* ORCA: Add Acceleration visualization support */ curr.acceleration,\n"
            "                /* ORCA: Add Jerk visualization support */ curr.jerk };\n"
            "#endif // VGCODE_ENABLE_COG_AND_TOOL_MARKERS\n"
            "            ret.vertices.emplace_back(vertex);\n"
            "        }\n"
            "\n"
            "#if VGCODE_ENABLE_COG_AND_TOOL_MARKERS\n"
            "        const libvgcode::PathVertex vertex = { xform_pos(curr.position), curr.height, curr.width, curr.feedrate, curr.actual_feedrate,\n"
            "            curr.mm3_per_mm, curr.fan_speed, curr.temperature,\n"
            "            result.filament_densities[curr.extruder_id] * curr.mm3_per_mm * (curr.position - prev.position).norm(),\n"
            "            curr_role, curr_type, static_cast<uint32_t>(curr.gcode_id), layer_id,\n"
            "            static_cast<uint8_t>(curr.extruder_id), static_cast<uint8_t>(curr.cp_color_id), curr.time,\n"
            "            /* ORCA: Add Pressure Advance visualization support */ 0.0f, curr.pressure_advance,\n"
            "            /* ORCA: Add Acceleration visualization support */ curr.acceleration,\n"
            "            /* ORCA: Add Jerk visualization support */ curr.jerk };\n"
            "#else\n"
            "        const libvgcode::PathVertex vertex = { xform_pos(curr.position), curr.height, curr.width, curr.feedrate, curr.actual_feedrate,\n"
            "            curr.mm3_per_mm, curr.fan_speed, curr.temperature, curr_role, curr_type,\n"
            "            static_cast<uint32_t>(curr.gcode_id), layer_id,\n"
            "            static_cast<uint8_t>(curr.extruder_id), static_cast<uint8_t>(curr.cp_color_id), curr.time,\n"
            "            /* ORCA: Add Pressure Advance visualization support */ 0.0f, curr.pressure_advance,\n"
            "            /* ORCA: Add Acceleration visualization support */ curr.acceleration,\n"
            "            /* ORCA: Add Jerk visualization support */ curr.jerk };\n"
            "#endif // VGCODE_ENABLE_COG_AND_TOOL_MARKERS\n",
            "        const uint8_t vis_ext_id = resolve_vis_ext(prev, curr);\n"
            "        if (starts_path_quad(i)) {\n"
            "#if VGCODE_ENABLE_COG_AND_TOOL_MARKERS\n"
            "            const libvgcode::PathVertex vertex = { xform_pos(prev.position), curr.height, curr.width, curr.feedrate, prev.actual_feedrate,\n"
            "                curr.mm3_per_mm, curr.fan_speed, curr.temperature, 0.0f, curr_role, curr_type,\n"
            "                static_cast<uint32_t>(curr.gcode_id), layer_id,\n"
            "                vis_ext_id, vis_ext_id, { 0.0f, 0.0f },\n"
            "                /* ORCA: Add Pressure Advance visualization support */ 0.0f, curr.pressure_advance,\n"
            "                /* ORCA: Add Acceleration visualization support */ curr.acceleration,\n"
            "                /* ORCA: Add Jerk visualization support */ curr.jerk };\n"
            "#else\n"
            "            const libvgcode::PathVertex vertex = { xform_pos(prev.position), curr.height, curr.width, curr.feedrate, prev.actual_feedrate,\n"
            "                curr.mm3_per_mm, curr.fan_speed, curr.temperature, curr_role, curr_type,\n"
            "                static_cast<uint32_t>(curr.gcode_id), layer_id,\n"
            "                vis_ext_id, vis_ext_id, { 0.0f, 0.0f },\n"
            "                /* ORCA: Add Pressure Advance visualization support */ 0.0f, curr.pressure_advance,\n"
            "                /* ORCA: Add Acceleration visualization support */ curr.acceleration,\n"
            "                /* ORCA: Add Jerk visualization support */ curr.jerk };\n"
            "#endif // VGCODE_ENABLE_COG_AND_TOOL_MARKERS\n"
            "            ret.vertices.emplace_back(vertex);\n"
            "        }\n"
            "\n"
            "#if VGCODE_ENABLE_COG_AND_TOOL_MARKERS\n"
            "        const libvgcode::PathVertex vertex = { xform_pos(curr.position), curr.height, curr.width, curr.feedrate, curr.actual_feedrate,\n"
            "            curr.mm3_per_mm, curr.fan_speed, curr.temperature,\n"
            "            result.filament_densities[curr.extruder_id] * curr.mm3_per_mm * (curr.position - prev.position).norm(),\n"
            "            curr_role, curr_type, static_cast<uint32_t>(curr.gcode_id), layer_id,\n"
            "            vis_ext_id, vis_ext_id, curr.time,\n"
            "            /* ORCA: Add Pressure Advance visualization support */ 0.0f, curr.pressure_advance,\n"
            "            /* ORCA: Add Acceleration visualization support */ curr.acceleration,\n"
            "            /* ORCA: Add Jerk visualization support */ curr.jerk };\n"
            "#else\n"
            "        const libvgcode::PathVertex vertex = { xform_pos(curr.position), curr.height, curr.width, curr.feedrate, curr.actual_feedrate,\n"
            "            curr.mm3_per_mm, curr.fan_speed, curr.temperature, curr_role, curr_type,\n"
            "            static_cast<uint32_t>(curr.gcode_id), layer_id,\n"
            "            vis_ext_id, vis_ext_id, curr.time,\n"
            "            /* ORCA: Add Pressure Advance visualization support */ 0.0f, curr.pressure_advance,\n"
            "            /* ORCA: Add Acceleration visualization support */ curr.acceleration,\n"
            "            /* ORCA: Add Jerk visualization support */ curr.jerk };\n"
            "#endif // VGCODE_ENABLE_COG_AND_TOOL_MARKERS\n",
        )
        patch_once(
            lw_cpp,
            "Quadrinator Parallel 4-Quad Layer Interleaver",
            "    // A no-op when the count above is exact; restores the exact fit if the count ever drifts.\n"
            "    ret.vertices.shrink_to_fit();\n",
            "    // A no-op when the count above is exact; restores the exact fit if the count ever drifts.\n"
            "    ret.vertices.shrink_to_fit();\n"
            "\n"
            "    // Quadrinator Parallel 4-Quad Layer Interleaver: interleave Q1..Q4 segments proportionally\n"
            "    // per layer so scrubbing the bottom preview bar grows ALL 4 print lines simultaneously!\n"
            "    if (quad_mode && !ret.vertices.empty()) {\n"
            "        struct QSeg {\n"
            "            libvgcode::PathVertex v0;\n"
            "            libvgcode::PathVertex v1;\n"
            "            bool  is_single{ false };\n"
            "            float len{ 0.0f };\n"
            "            float u{ 0.0f };\n"
            "        };\n"
            "        std::vector<libvgcode::PathVertex> interleaved;\n"
            "        interleaved.reserve(ret.vertices.size() + ret.vertices.size() / 4);\n"
            "        const size_t n_v = ret.vertices.size();\n"
            "        size_t lb = 0;\n"
            "        while (lb < n_v) {\n"
            "            const uint32_t cur_lid = ret.vertices[lb].layer_id;\n"
            "            size_t le = lb + 1;\n"
            "            while (le < n_v && ret.vertices[le].layer_id == cur_lid)\n"
            "                ++le;\n"
            "            std::array<std::vector<QSeg>, 4> q_segs;\n"
            "            for (size_t k = lb; k < le; ++k) {\n"
            "                const auto& va = ret.vertices[k];\n"
            "                const bool has_next = (k + 1 < le);\n"
            "                const bool is_ln = has_next && va.position != ret.vertices[k + 1].position\n"
            "                                && va.type == ret.vertices[k + 1].type && va.type != EMoveType::Seam;\n"
            "                if (is_ln) {\n"
            "                    const auto& vb = ret.vertices[k + 1];\n"
            "                    const float x0 = va.position[0], y0 = va.position[1], z0 = va.position[2];\n"
            "                    const float x1 = vb.position[0], y1 = vb.position[1], z1 = vb.position[2];\n"
            "                    const float dx = x1 - x0, dy = y1 - y0;\n"
            "                    const bool split_brim_supp = (vb.type == EMoveType::Extrude)\n"
            "                        && (vb.role == EGCodeExtrusionRole::Brim || vb.role == EGCodeExtrusionRole::Skirt\n"
            "                            || vb.role == EGCodeExtrusionRole::SupportMaterial || vb.role == EGCodeExtrusionRole::SupportMaterialInterface\n"
            "                            || vb.role == EGCodeExtrusionRole::SupportTransition);\n"
            "                    float ts[4] = { 0.0f, 1.0f, 1.0f, 1.0f };\n"
            "                    int nt = 2;\n"
            "                    if (split_brim_supp) {\n"
            "                        if ((x0 - q_world_cx) * (x1 - q_world_cx) < 0.0f && std::abs(dx) > 1e-4f) {\n"
            "                            const float tx = (q_world_cx - x0) / dx;\n"
            "                            if (tx > 1e-4f && tx < 1.0f - 1e-4f) ts[nt++] = tx;\n"
            "                        }\n"
            "                        if ((y0 - q_world_cy) * (y1 - q_world_cy) < 0.0f && std::abs(dy) > 1e-4f) {\n"
            "                            const float ty = (q_world_cy - y0) / dy;\n"
            "                            if (ty > 1e-4f && ty < 1.0f - 1e-4f) ts[nt++] = ty;\n"
            "                        }\n"
            "                        std::sort(ts, ts + nt);\n"
            "                    }\n"
            "                    for (int si = 0; si + 1 < nt; ++si) {\n"
            "                        const float t_a = ts[si], t_b = ts[si + 1];\n"
            "                        const float dt = t_b - t_a;\n"
            "                        if (dt < 1e-4f) continue;\n"
            "                        libvgcode::PathVertex sa = va;\n"
            "                        libvgcode::PathVertex sb = vb;\n"
            "                        if (nt > 2) {\n"
            "                            sa.position = { x0 + dx * t_a, y0 + dy * t_a, z0 + (z1 - z0) * t_a };\n"
            "                            sb.position = { x0 + dx * t_b, y0 + dy * t_b, z0 + (z1 - z0) * t_b };\n"
            "                            sb.times = { vb.times[0] * dt, vb.times[1] * dt };\n"
            "#if VGCODE_ENABLE_COG_AND_TOOL_MARKERS\n"
            "                            sb.weight = vb.weight * dt;\n"
            "#endif\n"
            "                            const float mx = 0.5f * (sa.position[0] + sb.position[0]);\n"
            "                            const float my = 0.5f * (sa.position[1] + sb.position[1]);\n"
            "                            const uint8_t sq = static_cast<uint8_t>((mx >= q_world_cx) ? ((my >= q_world_cy) ? 0 : 3) : ((my >= q_world_cy) ? 1 : 2));\n"
            "                            sa.extruder_id = sq; sa.color_id = sq;\n"
            "                            sb.extruder_id = sq; sb.color_id = sq;\n"
            "                        }\n"
            "                        const uint8_t q = sb.extruder_id & 3;\n"
            "                        const float d = std::sqrt((sb.position[0] - sa.position[0]) * (sb.position[0] - sa.position[0])\n"
            "                                                + (sb.position[1] - sa.position[1]) * (sb.position[1] - sa.position[1]));\n"
            "                        const float wlen = (sb.type == EMoveType::Extrude) ? std::max(0.05f, d) : (0.12f * d);\n"
            "                        q_segs[q].push_back(QSeg{ sa, sb, false, wlen, 0.0f });\n"
            "                    }\n"
            "                } else if (va.type == EMoveType::Seam || va.type == EMoveType::Retract || va.type == EMoveType::Unretract) {\n"
            "                    const uint8_t q = va.extruder_id & 3;\n"
            "                    q_segs[q].push_back(QSeg{ va, va, true, 0.0f, 0.0f });\n"
            "                }\n"
            "            }\n"
            "            // Chronological 4D Time-Ordered Interleaving: assign every Q1..Q4 extrusion segment its\n"
            "            // EXACT normalized collision-avoided timestamp `u = t / l_dur` from `result.quad_sim.layer_trajs`\n"
            "            // and sort each head's segments chronologically so scrubbing the bottom preview bar replays\n"
            "            // the TRUE smooth, monotonic, collision-free 4-head timeline with ZERO teleport-hopping!\n"
            "            int active_qs = 0;\n"
            "            const auto& qs = result.quad_sim;\n"
            "            size_t sim_l = qs.layer_trajs.size();\n"
            "            if (qs.valid && !qs.layer_trajs.empty() && !qs.layer_zs.empty()) {\n"
            "                float lz_ref = ret.vertices[lb].position[2];\n"
            "                for (size_t k = lb; k < le; ++k) {\n"
            "                    if (ret.vertices[k].type == EMoveType::Extrude) { lz_ref = ret.vertices[k].position[2]; break; }\n"
            "                }\n"
            "                float best_dz = 1e9f;\n"
            "                for (size_t li = 0; li < qs.layer_zs.size() && li < qs.layer_trajs.size(); ++li) {\n"
            "                    const float dz = std::abs(qs.layer_zs[li] - lz_ref);\n"
            "                    if (dz < best_dz) { best_dz = dz; sim_l = li; }\n"
            "                }\n"
            "            }\n"
            "            const bool use_sim_time = (sim_l < qs.layer_trajs.size());\n"
            "            const float sim_ldur = (use_sim_time && sim_l < qs.layer_durations.size()) ? std::max(0.01f, qs.layer_durations[sim_l]) : 1.0f;\n"
            "            const float q_po_x = qs.valid ? qs.plate_origin_x : 0.0f;\n"
            "            const float q_po_y = qs.valid ? qs.plate_origin_y : 0.0f;\n"
            "            for (int q = 0; q < 4; ++q) {\n"
            "                if (!q_segs[q].empty()) {\n"
            "                    ++active_qs;\n"
            "                    if (use_sim_time && qs.layer_trajs[sim_l][q].size() >= 2) {\n"
            "                        const auto& tr = qs.layer_trajs[sim_l][q];\n"
            "                        float last_u = 0.0f;\n"
            "                        for (size_t si = 0; si < q_segs[q].size(); ++si) {\n"
            "                            auto& s = q_segs[q][si];\n"
            "                            if (s.is_single) { s.u = last_u; continue; }\n"
            "                            const float mx = 0.5f * (s.v0.position[0] + s.v1.position[0]) - q_po_x;\n"
            "                            const float my = 0.5f * (s.v0.position[1] + s.v1.position[1]) - q_po_y;\n"
            "                            float best_d2 = 1e18f, best_t = last_u * sim_ldur;\n"
            "                            for (size_t ti = 0; ti + 1 < tr.size(); ++ti) {\n"
            "                                const auto& a = tr[ti];\n"
            "                                const auto& b = tr[ti + 1];\n"
            "                                if (s.v1.type == EMoveType::Extrude && b.state != 1) continue;\n"
            "                                const float dx = b.x - a.x, dy = b.y - a.y;\n"
            "                                const float l2 = dx * dx + dy * dy;\n"
            "                                const float f = (l2 > 1e-8f) ? std::clamp(((mx - a.x) * dx + (my - a.y) * dy) / l2, 0.0f, 1.0f) : 1.0f;\n"
            "                                const float px = a.x + dx * f, py = a.y + dy * f;\n"
            "                                const float d2 = (mx - px) * (mx - px) + (my - py) * (my - py);\n"
            "                                if (d2 < best_d2) { best_d2 = d2; best_t = a.t + (b.t - a.t) * f; }\n"
            "                            }\n"
            "                            s.u = std::clamp(best_t / sim_ldur, 0.0f, 1.0f);\n"
            "                            last_u = s.u;\n"
            "                        }\n"
            "                        std::stable_sort(q_segs[q].begin(), q_segs[q].end(), [](const QSeg& a, const QSeg& b) { return a.u < b.u; });\n"
            "                    } else {\n"
            "                        float tot = 0.0f;\n"
            "                        for (const auto& s : q_segs[q]) tot += s.len;\n"
            "                        const float inv = (tot > 1e-4f) ? (1.0f / tot) : (1.0f / float(q_segs[q].size()));\n"
            "                        float acc = 0.0f;\n"
            "                        for (size_t si = 0; si < q_segs[q].size(); ++si) {\n"
            "                            acc += (tot > 1e-4f) ? q_segs[q][si].len : 1.0f;\n"
            "                            q_segs[q][si].u = acc * inv;\n"
            "                        }\n"
            "                    }\n"
            "                }\n"
            "            }\n"
            "            if (active_qs <= 1) {\n"
            "                interleaved.insert(interleaved.end(), ret.vertices.begin() + lb, ret.vertices.begin() + le);\n"
            "            } else {\n"
            "                std::array<size_t, 4> q_idx = { 0, 0, 0, 0 };\n"
            "                for (;;) {\n"
            "                    int pick = -1;\n"
            "                    float best_u = 2.0f;\n"
            "                    for (int q = 0; q < 4; ++q) {\n"
            "                        if (q_idx[q] < q_segs[q].size() && q_segs[q][q_idx[q]].u < best_u) {\n"
            "                            best_u = q_segs[q][q_idx[q]].u;\n"
            "                            pick = q;\n"
            "                        }\n"
            "                    }\n"
            "                    if (pick < 0) break;\n"
            "                    const QSeg& seg = q_segs[pick][q_idx[pick]++];\n"
            "                    if (seg.is_single) {\n"
            "                        if (!interleaved.empty() && interleaved.back().type == seg.v0.type) {\n"
            "                            libvgcode::PathVertex brk = seg.v0;\n"
            "                            brk.type = EMoveType::Noop;\n"
            "                            brk.times = { 0.0f, 0.0f };\n"
            "#if VGCODE_ENABLE_COG_AND_TOOL_MARKERS\n"
            "                            brk.weight = 0.0f;\n"
            "#endif\n"
            "                            interleaved.push_back(brk);\n"
            "                        }\n"
            "                        interleaved.push_back(seg.v0);\n"
            "                    } else {\n"
            "                        const bool cont = !interleaved.empty()\n"
            "                            && interleaved.back().position == seg.v0.position\n"
            "                            && interleaved.back().type == seg.v1.type\n"
            "                            && interleaved.back().extruder_id == seg.v1.extruder_id\n"
            "                            && interleaved.back().role == seg.v1.role\n"
            "                            && interleaved.back().width == seg.v1.width\n"
            "                            && interleaved.back().height == seg.v1.height;\n"
            "                        if (!cont) {\n"
            "                            if (!interleaved.empty() && interleaved.back().type == seg.v1.type) {\n"
            "                                libvgcode::PathVertex brk = seg.v1;\n"
            "                                brk.position = seg.v0.position;\n"
            "                                brk.type = EMoveType::Noop;\n"
            "                                brk.times = { 0.0f, 0.0f };\n"
            "#if VGCODE_ENABLE_COG_AND_TOOL_MARKERS\n"
            "                                brk.weight = 0.0f;\n"
            "#endif\n"
            "                                interleaved.push_back(brk);\n"
            "                            }\n"
            "                            libvgcode::PathVertex ph = seg.v1;\n"
            "                            ph.position = seg.v0.position;\n"
            "                            ph.times = { 0.0f, 0.0f };\n"
            "#if VGCODE_ENABLE_COG_AND_TOOL_MARKERS\n"
            "                            ph.weight = 0.0f;\n"
            "#endif\n"
            "                            interleaved.push_back(ph);\n"
            "                        }\n"
            "                        interleaved.push_back(seg.v1);\n"
            "                    }\n"
            "                }\n"
            "            }\n"
            "            lb = le;\n"
            "        }\n"
            "        if (!interleaved.empty())\n"
            "            ret.vertices = std::move(interleaved);\n"
            "    }\n",
        )

    # 13. GCodeViewer.hpp & .cpp — 4 simultaneous 30° tilted Quadrinator toolheads + Q1..Q4 colored legend
    gv_hpp = orca_root / "src" / "slic3r" / "GUI" / "GCodeViewer.hpp"
    gv_cpp = orca_root / "src" / "slic3r" / "GUI" / "GCodeViewer.cpp"
    if gv_hpp.exists() and gv_cpp.exists():
        patch_once(
            gv_hpp,
            "bool m_direct_cad_pose",
            "            bool m_high_precision_gcode{ false };\n"
            "            float m_scale_factor{ 1.0f };\n",
            "            bool m_high_precision_gcode{ false };\n"
            "            bool m_direct_cad_pose{ false };\n"
            "            float m_scale_factor{ 1.0f };\n",
        )
        patch_once(
            gv_hpp,
            "void set_direct_cad_pose",
            "            void set_nozzle_axis(const Vec3d& axis) { m_nozzle_axis = axis.normalized(); } // ORCA\n",
            "            void set_nozzle_axis(const Vec3d& axis) { m_nozzle_axis = axis.normalized(); } // ORCA\n"
            "            void set_direct_cad_pose(bool direct) { m_direct_cad_pose = direct; }\n",
        )
        patch_once(
            gv_cpp,
            "m_model.reset();\n    if (filename.empty())",
            "void GCodeViewer::SequentialView::Marker::init(std::string filename)\n"
            "{\n"
            "    if (filename.empty()) {\n",
            "void GCodeViewer::SequentialView::Marker::init(std::string filename)\n"
            "{\n"
            "    m_model.reset();\n"
            "    if (filename.empty()) {\n",
        )
        patch_once(
            gv_cpp,
            "m_direct_cad_pose ?",
            "    // ORCA Tilt the model around the nozzle tip\n"
            "    const Transform3d tilt(Eigen::Quaterniond::FromTwoVectors(Vec3d::UnitZ(), m_nozzle_axis));\n"
            "    const Transform3d model_matrix = Geometry::translation_transform(m_world_position.cast<double>()) * tilt *\n"
            "        Geometry::translation_transform((m_model_z_offset + scale_factor * m_model.get_bounding_box().size().z()) * Vec3d::UnitZ()) *\n"
            "        Geometry::rotation_transform({ M_PI, 0.0, 0.0 }) * Geometry::scale_transform(scale_factor);\n",
            "    // ORCA Tilt the model around the nozzle tip (Quadrinator Rev 7.1 CAD markers already sit tip-at-origin right-side-up!)\n"
            "    const Transform3d tilt(Eigen::Quaterniond::FromTwoVectors(Vec3d::UnitZ(), m_nozzle_axis));\n"
            "    const Transform3d model_matrix = m_direct_cad_pose ?\n"
            "        Geometry::translation_transform(m_world_position.cast<double>() + double(m_model_z_offset) * Vec3d::UnitZ()) :\n"
            "        (Geometry::translation_transform(m_world_position.cast<double>()) * tilt *\n"
            "        Geometry::translation_transform((m_model_z_offset + scale_factor * m_model.get_bounding_box().size().z()) * Vec3d::UnitZ()) *\n"
            "        Geometry::rotation_transform({ M_PI, 0.0, 0.0 }) * Geometry::scale_transform(scale_factor));\n",
        )
        patch_once(
            gv_hpp,
            "m_quadrinator_preview{",
            "    float m_legend_height;\n",
            "    float m_legend_height;\n"
            "    // Quadrinator 4-Head Preview Visualization State\n"
            "    bool  m_quadrinator_preview{ false };\n"
            "    Vec2f m_quad_center{ 128.0f, 128.0f };\n"
            "    Vec3f m_quad_plate_origin{ 0.0f, 0.0f, 0.0f };\n"
            "    std::vector<std::array<std::vector<Vec3f>, 4>> m_quad_layer_pts;\n"
            "    std::vector<float> m_quad_layer_zs;\n",
        )
        patch_once(
            gv_cpp,
            "if (m_quadrinator_preview) {",
            "        m_viewer.set_tool_colors(libvgcode::convert_filament_colors(str_tool_colors));\n"
            "        m_viewer.set_color_print_colors(libvgcode::convert_filament_colors(str_color_print_colors.empty() ? str_tool_colors : str_color_print_colors));\n",
            "        if (m_quadrinator_preview) {\n"
            "            const std::vector<std::string> q_pal = { \"#F26C1D\", \"#2EC4B6\", \"#E6B800\", \"#A78BFA\" };\n"
            "            m_viewer.set_tool_colors(libvgcode::convert_filament_colors(q_pal));\n"
            "            m_viewer.set_color_print_colors(libvgcode::convert_filament_colors(q_pal));\n"
            "        } else {\n"
            "            m_viewer.set_tool_colors(libvgcode::convert_filament_colors(str_tool_colors));\n"
            "            m_viewer.set_color_print_colors(libvgcode::convert_filament_colors(str_color_print_colors.empty() ? str_tool_colors : str_color_print_colors));\n"
            "        }\n",
        )
        patch_once(
            gv_cpp,
            "m_quadrinator_preview = gcode_result.has_quadrinator_owners;",
            "    m_extruders_count = gcode_result.filaments_count;\n",
            "    m_quadrinator_preview = gcode_result.has_quadrinator_owners;\n"
            "    m_quad_center = Vec2f(128.0f, 128.0f);\n"
            "    m_quad_plate_origin = Vec3f(float(print.get_plate_origin().x()), float(print.get_plate_origin().y()), 0.0f);\n"
            "    m_quad_layer_pts.clear();\n"
            "    m_quad_layer_zs.clear();\n"
            "    std::array<double, 4> quad_volumes_mm3 = { 0.0, 0.0, 0.0, 0.0 };\n"
            "    if (m_quadrinator_preview) {\n"
            "        if (!print.objects().empty()) {\n"
            "            const auto &ocfg = print.objects().front()->config();\n"
            "            m_quad_center = Vec2f(float(ocfg.quadrinator_seam_cx.value), float(ocfg.quadrinator_seam_cy.value));\n"
            "        }\n"
            "        const float w_cx = m_quad_plate_origin.x() + m_quad_center.x();\n"
            "        const float w_cy = m_quad_plate_origin.y() + m_quad_center.y();\n"
            "        const size_t n_vis_layers = std::max<size_t>(1, m_viewer.get_layers_count());\n"
            "        m_quad_layer_pts.resize(n_vis_layers);\n"
            "        m_quad_layer_zs.assign(n_vis_layers, 0.2f);\n"
            "        for (size_t li = 0; li < n_vis_layers; ++li)\n"
            "            m_quad_layer_zs[li] = m_viewer.get_layer_z(li);\n"
            "        for (size_t mi = 1; mi < gcode_result.moves.size(); ++mi) {\n"
            "            const auto &mv = gcode_result.moves[mi];\n"
            "            const auto &pv = gcode_result.moves[mi - 1];\n"
            "            if (mv.type == EMoveType::Extrude) {\n"
            "                size_t qi = 0;\n"
            "                if (mv.quad_owner >= 1 && mv.quad_owner <= 4) {\n"
            "                    qi = size_t(mv.quad_owner - 1);\n"
            "                } else {\n"
            "                    const float mx = 0.5f * (pv.position.x() + mv.position.x());\n"
            "                    const float my = 0.5f * (pv.position.y() + mv.position.y());\n"
            "                    qi = (mx >= w_cx) ? ((my >= w_cy) ? 0 : 3) : ((my >= w_cy) ? 1 : 2);\n"
            "                }\n"
            "                const size_t q_lid = std::min<size_t>(size_t(m_viewer.get_layer_id_at(mv.position[2])), n_vis_layers - 1);\n"
            "                m_quad_layer_pts[q_lid][qi].push_back(mv.position);\n"
            "                quad_volumes_mm3[qi] += double(mv.mm3_per_mm) * double((mv.position - pv.position).norm());\n"
            "            }\n"
            "        }\n"
            "    }\n"
            "    m_extruders_count = m_quadrinator_preview ? 4 : gcode_result.filaments_count;\n",
        )
        patch_once(
            gv_cpp,
            "if (extruder_id >= filament_maps.size()",
            "    for (auto extruder_id : m_viewer.get_used_extruders_ids()) {\n"
            "        if (filament_maps[extruder_id] == 1) {\n",
            "    for (auto extruder_id : m_viewer.get_used_extruders_ids()) {\n"
            "        if (extruder_id >= filament_maps.size() || extruder_id >= color_opt.size() || extruder_id >= type_opt.size() || extruder_id >= support_filament_opt.size())\n"
            "            continue;\n"
            "        if (filament_maps[extruder_id] == 1) {\n",
        )
        patch_once(
            gv_cpp,
            "if (m_quadrinator_preview) {\n        const float d0 =",
            "    m_print_statistics = gcode_result.print_statistics;\n",
            "    m_print_statistics = gcode_result.print_statistics;\n"
            "    if (m_quadrinator_preview) {\n"
            "        const float d0 = m_filament_diameters.empty() ? 1.75f : m_filament_diameters[0];\n"
            "        const float r0 = m_filament_densities.empty() ? 1.24f : m_filament_densities[0];\n"
            "        while (m_filament_diameters.size() < 4) m_filament_diameters.push_back(d0);\n"
            "        while (m_filament_densities.size() < 4) m_filament_densities.push_back(r0);\n"
            "        m_print_statistics.model_volumes_per_extruder.clear();\n"
            "        for (int qi = 0; qi < 4; ++qi)\n"
            "            m_print_statistics.model_volumes_per_extruder[qi] = quad_volumes_mm3[qi];\n"
            "        select_view_type(libvgcode::EViewType::ColorPrint);\n"
            "        m_sequential_view.m_show_marker = true;\n"
            "    }\n",
        )
        patch_once(
            gv_cpp,
            "m_quadrinator_preview = false;",
            "    m_last_result_id = -1;\n",
            "    m_last_result_id = -1;\n"
            "    m_quadrinator_preview = false;\n"
            "    m_quad_layer_pts.clear();\n"
            "    m_quad_layer_zs.clear();\n",
        )
        patch_once(
            gv_cpp,
            "Quadrinator 4 simultaneous Rev 7.1 CAD toolheads",
            "        if (!imex_active) {\n"
            "            m_sequential_view.m_imex_secondary_markers.clear();\n"
            "            // The primary marker is the one every preview draws, so the carriage colour it may\n"
            "            // have been given has to come back off when no parallel mode is active.\n"
            "            m_sequential_view.marker.set_color(SequentialView::Marker::default_color());\n"
            "        }\n",
            "        if (!imex_active && m_quadrinator_preview && !m_quad_layer_pts.empty()) {\n"
            "            // Quadrinator 4 simultaneous Rev 7.1 CAD toolheads (Q1 NE, Q2 NW, Q3 SW, Q4 SE)\n"
            "            // Prefers pre-rotated watertight Rev 7.1 B-Rep STLs (quadrinator_toolhead_q1..q4.stl)\n"
            "            // with zero extra tilting; falls back to 30-deg tilted stock nozzle marker if absent.\n"
            "            m_sequential_view.m_show_marker = !m_no_render_path;\n"
            "            const std::string res_models = Slic3r::resources_dir() + \"/models/\";\n"
            "            const std::array<std::string, 4> q_stls = {{\n"
            "                res_models + \"quadrinator_toolhead_q1.stl\",\n"
            "                res_models + \"quadrinator_toolhead_q2.stl\",\n"
            "                res_models + \"quadrinator_toolhead_q3.stl\",\n"
            "                res_models + \"quadrinator_toolhead_q4.stl\",\n"
            "            }};\n"
            "            const bool has_cad_q = boost::filesystem::exists(q_stls[0]) && boost::filesystem::exists(q_stls[1])\n"
            "                                && boost::filesystem::exists(q_stls[2]) && boost::filesystem::exists(q_stls[3]);\n"
            "            if (m_sequential_view.m_imex_secondary_markers.size() != 3) {\n"
            "                m_sequential_view.marker.init(has_cad_q ? q_stls[0] : m_marker_filename);\n"
            "                m_sequential_view.m_imex_secondary_markers.resize(3);\n"
            "                for (size_t i = 0; i < 3; ++i)\n"
            "                    m_sequential_view.m_imex_secondary_markers[i].init(has_cad_q ? q_stls[i + 1] : m_marker_filename);\n"
            "            }\n"
            "            static const std::array<ColorRGBA, 4> q_colors = {{\n"
            "                { 0.949f, 0.424f, 0.114f, 0.92f }, // Q1 Signal Orange\n"
            "                { 0.180f, 0.769f, 0.714f, 0.92f }, // Q2 Teal Cyan\n"
            "                { 0.902f, 0.722f, 0.000f, 0.92f }, // Q3 Amber Gold\n"
            "                { 0.655f, 0.545f, 0.980f, 0.92f }, // Q4 Violet\n"
            "            }};\n"
            "            // Exact 30 deg outward corner tilt for fallback upright nozzle marker\n"
            "            static const std::array<Vec3d, 4> q_axes = {{\n"
            "                Vec3d(+0.353553, +0.353553, 0.866025),\n"
            "                Vec3d(-0.353553, +0.353553, 0.866025),\n"
            "                Vec3d(-0.353553, -0.353553, 0.866025),\n"
            "                Vec3d(+0.353553, -0.353553, 0.866025),\n"
            "            }};\n"
            "            static const std::array<Vec2f, 4> q_park_dir = {{\n"
            "                Vec2f(+1.f, +1.f), Vec2f(-1.f, +1.f), Vec2f(-1.f, -1.f), Vec2f(+1.f, -1.f)\n"
            "            }};\n"
            "            const size_t top_l = std::min<size_t>(m_viewer.get_layers_view_range()[1], m_quad_layer_pts.size() - 1);\n"
            "            const float z_l = (top_l < m_quad_layer_zs.size()) ? m_quad_layer_zs[top_l] : curr_vertex.position[2];\n"
            "            // Active plate world origin (fixes Plate 2, Plate 3, ... toolhead placement!)\n"
            "            Vec3f plate_off = m_quad_plate_origin;\n"
            "            if (wxGetApp().is_editor() && wxGetApp().plater() != nullptr) {\n"
            "                if (PartPlate *cp = wxGetApp().plater()->get_partplate_list().get_curr_plate()) {\n"
            "                    const Vec3d po = cp->get_origin();\n"
            "                    plate_off = Vec3f(float(po.x()), float(po.y()), 0.0f);\n"
            "                }\n"
            "            }\n"
            "            // TRUE COLLISION-FREE 4D PLAYBACK LOCKED TO GROWING BEAD:\n"
            "            // 1) Identify the single active nozzle extruding at the bottom slider vertex.\n"
            "            // 2) Match its EXACT timestamp `t_match` inside the Tier-4 CAD-verified\n"
            "            //    `m_quad_sim.layer_trajs[sim_l]` schedule.\n"
            "            // 3) Sample ALL FOUR toolheads simultaneously at `t_match` so every inactive\n"
            "            //    head shows its real collision-avoidance retreat/park/dogleg pose (0 collisions!)\n"
            "            //    while the active nozzle stays 0.00 mm locked onto the growing bead!\n"
            "            int   active_q = -1;\n"
            "            Vec3f active_pos(0.f, 0.f, z_l);\n"
            "            const size_t total_v = m_viewer.get_vertices_count();\n"
            "            if (total_v > 0) {\n"
            "                size_t k = std::min<size_t>(current[1], total_v - 1);\n"
            "                for (size_t steps = 0; steps < 250000; ++steps) {\n"
            "                    const libvgcode::PathVertex &v = m_viewer.get_vertex_at(k);\n"
            "                    if (v.layer_id < top_l) break;\n"
            "                    if (v.layer_id == top_l && v.type == libvgcode::EMoveType::Extrude && v.extruder_id < 4) {\n"
            "                        active_q   = int(v.extruder_id);\n"
            "                        active_pos = libvgcode::convert(v.position);\n"
            "                        break;\n"
            "                    }\n"
            "                    if (k == 0) break;\n"
            "                    --k;\n"
            "                }\n"
            "            }\n"
            "            std::array<Vec3f, 4> synced_pos;\n"
            "            bool has_synced = false;\n"
            "            if (m_quad_sim.valid && !m_quad_sim.layer_trajs.empty() && !m_quad_sim.layer_zs.empty()) {\n"
            "                const float target_z = (active_q >= 0) ? active_pos.z() : z_l;\n"
            "                size_t sim_l = 0;\n"
            "                float best_dz = 1e9f;\n"
            "                for (size_t li = 0; li < m_quad_sim.layer_zs.size() && li < m_quad_sim.layer_trajs.size(); ++li) {\n"
            "                    const float dz = std::abs(m_quad_sim.layer_zs[li] - target_z);\n"
            "                    if (dz < best_dz) { best_dz = dz; sim_l = li; }\n"
            "                }\n"
            "                const auto &ltraj = m_quad_sim.layer_trajs[sim_l];\n"
            "                const float l_dur = (sim_l < m_quad_sim.layer_durations.size()) ? std::max(0.01f, m_quad_sim.layer_durations[sim_l]) : 1.0f;\n"
            "                const float u_bar = (endpoints[1] > endpoints[0]) ? std::clamp(float(current[1] - endpoints[0]) / float(endpoints[1] - endpoints[0]), 0.0f, 1.0f) : 0.0f;\n"
            "                const float t_hint = u_bar * l_dur;\n"
            "                float t_match = t_hint;\n"
            "                bool matched_pt = false;\n"
            "                if (active_q >= 0 && ltraj[active_q].size() >= 2) {\n"
            "                    const float lx = active_pos.x() - plate_off.x();\n"
            "                    const float ly = active_pos.y() - plate_off.y();\n"
            "                    const auto &tr = ltraj[active_q];\n"
            "                    float best_sc = 1e18f;\n"
            "                    float best_d2 = 1e18f;\n"
            "                    for (size_t i = 0; i + 1 < tr.size(); ++i) {\n"
            "                        const auto &a = tr[i];\n"
            "                        const auto &b = tr[i + 1];\n"
            "                        if (b.state != 1) continue; // match active extrusion segment!\n"
            "                        const float dx = b.x - a.x, dy = b.y - a.y;\n"
            "                        const float len2 = dx * dx + dy * dy;\n"
            "                        const float u = (len2 > 1e-8f) ? std::clamp(((lx - a.x) * dx + (ly - a.y) * dy) / len2, 0.0f, 1.0f) : 1.0f;\n"
            "                        const float px = a.x + dx * u, py = a.y + dy * u;\n"
            "                        const float d2 = (lx - px) * (lx - px) + (ly - py) * (ly - py);\n"
            "                        const float tc = a.t + (b.t - a.t) * u;\n"
            "                        const float dt_u = (tc - t_hint) / l_dur;\n"
            "                        // Prefer monotonic progress when a head revisits nearby XY twice on the same layer\n"
            "                        const float sc = d2 + 0.35f * dt_u * dt_u;\n"
            "                        if (sc < best_sc) {\n"
            "                            best_sc = sc;\n"
            "                            best_d2 = d2;\n"
            "                            t_match = tc;\n"
            "                            matched_pt = true;\n"
            "                        }\n"
            "                    }\n"
            "                    if (best_d2 > 9.0f) matched_pt = false;\n"
            "                }\n"
            "                if (!matched_pt)\n"
            "                    t_match = t_hint;\n"
            "                auto sample_tr = [&](size_t qi, float tq) -> Vec3f {\n"
            "                    const auto &tr = ltraj[qi];\n"
            "                    if (tr.empty()) {\n"
            "                        m_quad_live_state[qi] = 2;\n"
            "                        return Vec3f(plate_off.x() + m_quad_center.x() + 34.0f * q_park_dir[qi].x(),\n"
            "                                     plate_off.y() + m_quad_center.y() + 34.0f * q_park_dir[qi].y(), target_z);\n"
            "                    }\n"
            "                    if (tq <= tr.front().t) {\n"
            "                        m_quad_live_state[qi] = tr.front().state;\n"
            "                        return Vec3f(plate_off.x() + tr.front().x, plate_off.y() + tr.front().y, tr.front().z);\n"
            "                    }\n"
            "                    if (tq >= tr.back().t) {\n"
            "                        m_quad_live_state[qi] = tr.back().state;\n"
            "                        return Vec3f(plate_off.x() + tr.back().x, plate_off.y() + tr.back().y, tr.back().z);\n"
            "                    }\n"
            "                    auto it = std::lower_bound(tr.begin(), tr.end(), tq, [](const Slic3r::Quadrinator::QuadTrajPoint &p, float v) { return p.t < v; });\n"
            "                    if (it == tr.begin()) {\n"
            "                        m_quad_live_state[qi] = it->state;\n"
            "                        return Vec3f(plate_off.x() + it->x, plate_off.y() + it->y, it->z);\n"
            "                    }\n"
            "                    const Slic3r::Quadrinator::QuadTrajPoint &b = *it;\n"
            "                    const Slic3r::Quadrinator::QuadTrajPoint &a = *(it - 1);\n"
            "                    const float u = (b.t > a.t + 1e-6f) ? std::clamp((tq - a.t) / (b.t - a.t), 0.0f, 1.0f) : 1.0f;\n"
            "                    m_quad_live_state[qi] = b.state;\n"
            "                    return Vec3f(plate_off.x() + a.x + (b.x - a.x) * u,\n"
            "                                 plate_off.y() + a.y + (b.y - a.y) * u,\n"
            "                                 a.z + (b.z - a.z) * u);\n"
            "                };\n"
            "                for (size_t qi = 0; qi < 4; ++qi)\n"
            "                    synced_pos[qi] = sample_tr(qi, t_match);\n"
            "                has_synced = true;\n"
            "            }\n"
            "            auto quad_pos = [&](size_t qi) -> Vec3f {\n"
            "                if (has_synced)\n"
            "                    return synced_pos[qi];\n"
            "                if (active_q == int(qi)) {\n"
            "                    m_quad_live_state[qi] = 1;\n"
            "                    return active_pos;\n"
            "                }\n"
            "                m_quad_live_state[qi] = 2;\n"
            "                return Vec3f(plate_off.x() + m_quad_center.x() + 34.0f * q_park_dir[qi].x(),\n"
            "                             plate_off.y() + m_quad_center.y() + 34.0f * q_park_dir[qi].y(), z_l);\n"
            "            };\n"
            "            m_sequential_view.marker.set_color(q_colors[0]);\n"
            "            m_sequential_view.marker.set_world_position(quad_pos(0));\n"
            "            m_sequential_view.marker.set_z_offset(m_z_offset + (has_cad_q ? 0.0f : 0.5f));\n"
            "            m_sequential_view.marker.set_direct_cad_pose(has_cad_q);\n"
            "            m_sequential_view.marker.set_nozzle_axis(has_cad_q ? Vec3d::UnitZ() : q_axes[0]);\n"
            "            for (size_t i = 0; i < 3; ++i) {\n"
            "                auto &sm = m_sequential_view.m_imex_secondary_markers[i];\n"
            "                sm.set_color(q_colors[i + 1]);\n"
            "                sm.set_world_position(quad_pos(i + 1));\n"
            "                sm.set_z_offset(m_z_offset + (has_cad_q ? 0.0f : 0.5f));\n"
            "                sm.set_direct_cad_pose(has_cad_q);\n"
            "                sm.set_nozzle_axis(has_cad_q ? Vec3d::UnitZ() : q_axes[i + 1]);\n"
            "            }\n"
            "        } else if (!imex_active) {\n"
            "            m_sequential_view.m_imex_secondary_markers.clear();\n"
            "            // The primary marker is the one every preview draws, so the carriage colour it may\n"
            "            // have been given has to come back off when no parallel mode is active.\n"
            "            m_sequential_view.marker.set_color(SequentialView::Marker::default_color());\n"
            "            m_sequential_view.marker.set_direct_cad_pose(false);\n"
            "            m_sequential_view.marker.set_nozzle_axis(Vec3d::UnitZ());\n"
            "        }\n",
        )
        patch_once(
            gv_cpp,
            "m_quadrinator_preview ? _u8L(\"Quadrant\")",
            "        append_headers({ {_u8L(\"Filament\"), offsets[0]}, {_u8L(\"Usage\"), offsets[1]} });\n",
            "        append_headers({ {m_quadrinator_preview ? _u8L(\"Quadrant\") : _u8L(\"Filament\"), offsets[0]}, {_u8L(\"Usage\"), offsets[1]} });\n",
        )
        patch_once(
            gv_cpp,
            "Q1 (+X,+Y NE)",
            "        for (uint8_t extruder_id : used_extruders_ids) {\n"
            "            const std::string weight_text = format_compact_weight(model_used_filaments_g[i], imperial_units);\n"
            "            ::sprintf(buf, imperial_units ? \"%.2f in    %s\" : \"%.2f m    %s\", model_used_filaments_m[i], weight_text.c_str());\n"
            "            append_item(EItemType::Rect, shown_filament_color(libvgcode::convert(m_viewer.get_tool_colors()[extruder_id])), { { _u8L(\"Extruder\") + \" \" + std::to_string(extruder_id + 1), offsets[0]}, {buf, offsets[1]} });\n",
            "        static const char* kQuadLabels[4] = { \"Q1 (+X,+Y NE)\", \"Q2 (-X,+Y NW)\", \"Q3 (-X,-Y SW)\", \"Q4 (+X,-Y SE)\" };\n"
            "        for (uint8_t extruder_id : used_extruders_ids) {\n"
            "            const double fm = (i < (int)model_used_filaments_m.size()) ? model_used_filaments_m[i] : 0.0;\n"
            "            const double fg = (i < (int)model_used_filaments_g.size()) ? model_used_filaments_g[i] : 0.0;\n"
            "            const std::string weight_text = format_compact_weight(fg, imperial_units);\n"
            "            std::snprintf(buf, sizeof(buf), imperial_units ? \"%.2f in    %s\" : \"%.2f m    %s\", fm, weight_text.c_str());\n"
            "            const std::string lbl = (m_quadrinator_preview && extruder_id < 4)\n"
            "                ? std::string(kQuadLabels[extruder_id])\n"
            "                : (_u8L(\"Extruder\") + \" \" + std::to_string(extruder_id + 1));\n"
            "            append_item(EItemType::Rect, shown_filament_color(libvgcode::convert(m_viewer.get_tool_colors()[extruder_id])), { { lbl, offsets[0]}, {buf, offsets[1]} });\n",
        )
        patch_once(
            gv_cpp,
            "m_quadrinator_preview && extruder_idx < 4",
            "                columns_offsets.push_back({ std::to_string(extruder_idx + 1), color_print_offsets[_u8L(\"Filament\")]});\n",
            "                const std::string q_cp_lbl = (m_quadrinator_preview && extruder_idx < 4)\n"
            "                    ? (\"Q\" + std::to_string(extruder_idx + 1))\n"
            "                    : std::to_string(extruder_idx + 1);\n"
            "                columns_offsets.push_back({ q_cp_lbl, color_print_offsets[_u8L(\"Filament\")]});\n",
        )

    # 14. ArrangeJob.cpp — Native C++ Smart Auto-Arrange (1-part Q1-Q4 balance & N-part seam-isolated quadrant packing!)
    aj_cpp = orca_root / "src" / "slic3r" / "GUI" / "Jobs" / "ArrangeJob.cpp"
    if aj_cpp.exists():
        patch_once(
            aj_cpp,
            '#include "libslic3r/Quadrinator.hpp"',
            '#include "libslic3r/IMEXArrange.hpp"\n',
            '#include "libslic3r/IMEXArrange.hpp"\n'
            '#include "libslic3r/Quadrinator.hpp"\n',
        )
        patch_once(
            aj_cpp,
            "Quadrinator::smart_arrange_polygons",
            "    const ArrangePolygons before = imex.active() ? m_selected : ArrangePolygons();\n"
            "    arrangement::arrange(m_selected, m_unselected, bedpts, params);\n",
            "    const ArrangePolygons before = imex.active() ? m_selected : ArrangePolygons();\n"
            "    bool quad_arranged = false;\n"
            "    if (!imex.active() && global_config.opt_bool(\"quadrinator_enable\") && m_unselected.empty()) {\n"
            "        // Extract compact 3D shared-Z triangle-area work profiles so Smart Arrange balances TRUE 3D volume\n"
            "        // & Z-height overlap across Q1..Q4 instead of flat 2D XY footprints!\n"
            "        std::vector<Quadrinator::ArrangeWorkProfile> q_profs(m_selected.size());\n"
            "        if (m_plater != nullptr) {\n"
            "            const Model &mdl = m_plater->model();\n"
            "            std::vector<std::pair<const ModelInstance*, Quadrinator::ArrangeWorkProfile>> inst_profs;\n"
            "            for (const ModelObject *mo : mdl.objects) {\n"
            "                if (mo == nullptr) continue;\n"
            "                for (const ModelInstance *mi : mo->instances) {\n"
            "                    if (mi == nullptr || !mi->printable) continue;\n"
            "                    Geometry::Transformation tr = mi->get_transformation();\n"
            "                    tr.set_offset(X, 0.0);\n"
            "                    tr.set_offset(Y, 0.0);\n"
            "                    tr.set_rotation(Z, 0.0);\n"
            "                    const Transform3d base_m = tr.get_matrix();\n"
            "                    struct RawS { float x, y, z, w; };\n"
            "                    std::vector<RawS> raw;\n"
            "                    double z_lo = 1e9, z_hi = -1e9, x_lo = 1e9, x_hi = -1e9, y_lo = 1e9, y_hi = -1e9;\n"
            "                    for (const ModelVolume *vol : mo->volumes) {\n"
            "                        if (vol == nullptr || !vol->is_model_part()) continue;\n"
            "                        const indexed_triangle_set &its = vol->mesh().its;\n"
            "                        if (its.indices.empty()) continue;\n"
            "                        const Transform3d tm = base_m * vol->get_matrix();\n"
            "                        const size_t n_t = its.indices.size();\n"
            "                        const size_t step = std::max<size_t>(1, n_t / 1400);\n"
            "                        for (size_t ti = 0; ti < n_t; ti += step) {\n"
            "                            const stl_triangle_vertex_indices &f = its.indices[ti];\n"
            "                            const Vec3d a = tm * its.vertices[f(0)].cast<double>();\n"
            "                            const Vec3d b = tm * its.vertices[f(1)].cast<double>();\n"
            "                            const Vec3d c = tm * its.vertices[f(2)].cast<double>();\n"
            "                            const double area = 0.5 * (b - a).cross(c - a).norm() * double(step);\n"
            "                            if (area < 1e-6) continue;\n"
            "                            const Vec3d ctr = (a + b + c) / 3.0;\n"
            "                            z_lo = std::min(z_lo, ctr.z()); z_hi = std::max(z_hi, ctr.z());\n"
            "                            x_lo = std::min(x_lo, ctr.x()); x_hi = std::max(x_hi, ctr.x());\n"
            "                            y_lo = std::min(y_lo, ctr.y()); y_hi = std::max(y_hi, ctr.y());\n"
            "                            raw.push_back(RawS{ float(ctr.x()), float(ctr.y()), float(ctr.z()), float(area) });\n"
            "                        }\n"
            "                    }\n"
            "                    Quadrinator::ArrangeWorkProfile prof;\n"
            "                    if (!raw.empty() && z_hi > z_lo) {\n"
            "                        prof.z_max_mm = std::max(1.0, z_hi - z_lo);\n"
            "                        // Bin into a 10x10x10 voxel grid (<= 250 samples) for microsecond pose scoring!\n"
            "                        static constexpr int GX = 10, GY = 10, GZ = 10;\n"
            "                        struct VBin { double sx = 0, sy = 0, sz = 0, sw = 0; };\n"
            "                        std::vector<VBin> grid(GX * GY * GZ);\n"
            "                        const double inv_x = double(GX) / std::max(1.0, x_hi - x_lo);\n"
            "                        const double inv_y = double(GY) / std::max(1.0, y_hi - y_lo);\n"
            "                        const double inv_z = double(GZ) / std::max(1.0, z_hi - z_lo);\n"
            "                        for (const RawS &r : raw) {\n"
            "                            const int ix = std::clamp(int((r.x - x_lo) * inv_x), 0, GX - 1);\n"
            "                            const int iy = std::clamp(int((r.y - y_lo) * inv_y), 0, GY - 1);\n"
            "                            const int iz = std::clamp(int((r.z - z_lo) * inv_z), 0, GZ - 1);\n"
            "                            VBin &vb = grid[(iz * GY + iy) * GX + ix];\n"
            "                            vb.sx += double(r.x) * r.w;\n"
            "                            vb.sy += double(r.y) * r.w;\n"
            "                            vb.sz += double(r.z - z_lo) * r.w;\n"
            "                            vb.sw += double(r.w);\n"
            "                        }\n"
            "                        for (const VBin &vb : grid) {\n"
            "                            if (vb.sw > 1e-6) {\n"
            "                                prof.samples.push_back(Quadrinator::ArrangeWorkSample{\n"
            "                                    float(vb.sx / vb.sw), float(vb.sy / vb.sw), float(vb.sz / vb.sw), float(vb.sw) });\n"
            "                                prof.total_work += vb.sw;\n"
            "                            }\n"
            "                        }\n"
            "                    }\n"
            "                    inst_profs.emplace_back(mi, std::move(prof));\n"
            "                }\n"
            "            }\n"
            "            std::vector<bool> used_inst(inst_profs.size(), false);\n"
            "            for (size_t si = 0; si < m_selected.size(); ++si) {\n"
            "                const auto &ap = m_selected[si];\n"
            "                const double tx_m = unscale<double>(ap.translation(X));\n"
            "                const double ty_m = unscale<double>(ap.translation(Y));\n"
            "                int best_ii = -1;\n"
            "                double best_d = 1e18;\n"
            "                for (size_t ii = 0; ii < inst_profs.size(); ++ii) {\n"
            "                    if (used_inst[ii]) continue;\n"
            "                    const ModelInstance *mi = inst_profs[ii].first;\n"
            "                    if (mi->get_object()->name != ap.name) continue;\n"
            "                    const double d = std::hypot(mi->get_offset(X) - tx_m, mi->get_offset(Y) - ty_m);\n"
            "                    if (d < best_d) { best_d = d; best_ii = int(ii); }\n"
            "                }\n"
            "                if (best_ii >= 0) {\n"
            "                    used_inst[best_ii] = true;\n"
            "                    q_profs[si] = inst_profs[best_ii].second;\n"
            "                }\n"
            "            }\n"
            "        }\n"
            "        quad_arranged = Quadrinator::smart_arrange_polygons(\n"
            "            m_selected, global_config, bedpts, params.min_obj_distance, true, &q_profs);\n"
            "    }\n"
            "    if (!quad_arranged)\n"
            "        arrangement::arrange(m_selected, m_unselected, bedpts, params);\n",
        )

    # 15. Native C++ Rev 7.1 CAD Collision Avoidance + Apples-to-Apples Speedup Engine
    # 15a. GCodeProcessor.hpp / .cpp — carry QuadrinatorSimResult directly on GCodeProcessorResult
    gp_hpp = libslic3r / "GCode" / "GCodeProcessor.hpp"
    gp_cpp = libslic3r / "GCode" / "GCodeProcessor.cpp"
    patch_once(
        gp_hpp,
        '#include "libslic3r/QuadrinatorCollision.hpp"',
        '#include "libslic3r/GCode/MachineFrameTransform.hpp"\n',
        '#include "libslic3r/GCode/MachineFrameTransform.hpp"\n'
        '#include "libslic3r/QuadrinatorCollision.hpp"\n',
    )
    patch_once(
        gp_hpp,
        "Quadrinator::QuadrinatorSimResult quad_sim;",
        "        bool has_quadrinator_owners{ false };\n",
        "        bool has_quadrinator_owners{ false };\n"
        "        Quadrinator::QuadrinatorSimResult quad_sim;\n",
    )
    patch_once(
        gp_hpp,
        "quad_sim = std::forward<Other>(other).quad_sim;",
        "            has_quadrinator_owners = std::forward<Other>(other).has_quadrinator_owners;\n",
        "            has_quadrinator_owners = std::forward<Other>(other).has_quadrinator_owners;\n"
        "            quad_sim = std::forward<Other>(other).quad_sim;\n",
    )
    patch_once(
        gp_cpp,
        "quad_sim.reset();",
        "    has_quadrinator_owners = false;\n",
        "    has_quadrinator_owners = false;\n"
        "    quad_sim.reset();\n",
    )

    # 15b. GCode.cpp — run native Rev 7.1 collision avoidance & speedup proof on every QuadSlicer slice/export!
    gc_cpp = libslic3r / "GCode.cpp"
    patch_once(
        gc_cpp,
        '#include "QuadrinatorCollision.hpp"',
        '#include "Quadrinator.hpp"\n',
        '#include "Quadrinator.hpp"\n'
        '#include "QuadrinatorCollision.hpp"\n',
    )
    patch_once(
        gc_cpp,
        "Quadrinator::run_native_collision_avoidance",
        "    m_processor.finalize(true);\n",
        "    m_processor.finalize(true);\n"
        "    if (m_processor.result().has_quadrinator_owners) {\n"
        "        Quadrinator::run_native_collision_avoidance(m_processor.result(), *print, path ? std::string(path) : std::string());\n"
        "        if (m_processor.result().quad_sim.hard_crashes > 0) {\n"
        "            print->active_step_add_warning(\n"
        "                PrintStateBase::WarningLevel::CRITICAL,\n"
        "                Slic3r::format(\"QuadSlicer Rev 7.1 CAD Proof detected %1% collision(s) (min clr %2% mm). Adjust arrangement or scale mode before printing.\",\n"
        "                               m_processor.result().quad_sim.hard_crashes, m_processor.result().quad_sim.min_cad_clr_mm),\n"
        "                PrintStateBase::SlicingExclusionVolumeToolpath);\n"
        "        }\n"
        "    }\n",
    )

    # 15c. GCodeViewer.hpp / .cpp — Compact collapsible QuadSlicer summary inside Print Summary + collapsible G-code preview!
    if gv_hpp.exists() and gv_cpp.exists():
        patch_once(
            gv_hpp,
            "Quadrinator::QuadrinatorSimResult m_quad_sim;",
            "    std::vector<float> m_quad_layer_zs;\n",
            "    std::vector<float> m_quad_layer_zs;\n"
            "    Quadrinator::QuadrinatorSimResult m_quad_sim;\n"
            "    std::array<uint8_t, 4> m_quad_live_state{ 0, 0, 0, 0 };\n",
        )
        patch_once(
            gv_cpp,
            "m_quad_sim = gcode_result.quad_sim;",
            "    m_quad_layer_zs.clear();\n"
            "    std::array<double, 4> quad_volumes_mm3 = { 0.0, 0.0, 0.0, 0.0 };\n",
            "    m_quad_layer_zs.clear();\n"
            "    m_quad_sim = gcode_result.quad_sim;\n"
            "    m_quad_live_state = { 0, 0, 0, 0 };\n"
            "    std::array<double, 4> quad_volumes_mm3 = { 0.0, 0.0, 0.0, 0.0 };\n",
        )
        patch_once(
            gv_cpp,
            "m_quad_sim.reset();",
            "    m_quadrinator_preview = false;\n"
            "    m_quad_layer_pts.clear();\n"
            "    m_quad_layer_zs.clear();\n",
            "    m_quadrinator_preview = false;\n"
            "    m_quad_layer_pts.clear();\n"
            "    m_quad_layer_zs.clear();\n"
            "    m_quad_sim.reset();\n",
        )
        # Display real 4-Quad Parallel Total Time directly in the main Time Estimation box!
        patch_once(
            gv_cpp,
            "4-Quad total time",
            "    ImGui::Dummy({ window_padding, window_padding });\n"
            "    ImGui::SameLine();\n"
            "    imgui.text(print_str + \":\");\n"
            "    ImGui::SameLine(max_len);\n"
            "    imgui.text(short_time(get_time_dhms(time_mode.time - time_mode.prepare_time)));\n"
            "    ImGui::Dummy({ window_padding, window_padding });\n"
            "    ImGui::SameLine();\n"
            "    imgui.text(total_str + \":\");\n"
            "    ImGui::SameLine(max_len);\n"
            "    imgui.text(short_time(get_time_dhms(time_mode.time)));\n",
            "    if (m_quadrinator_preview && m_quad_sim.valid) {\n"
            "        const float q_prep = time_mode.prepare_time;\n"
            "        ImGui::Dummy({ window_padding, window_padding });\n"
            "        ImGui::SameLine();\n"
            "        imgui.text(std::string(\"1-Nozzle baseline:\"));\n"
            "        ImGui::SameLine(max_len);\n"
            "        imgui.text(short_time(get_time_dhms(float(m_quad_sim.single_nozzle_s))));\n"
            "        ImGui::Dummy({ window_padding, window_padding });\n"
            "        ImGui::SameLine();\n"
            "        ImGui::TextColored(ImVec4(0.949f, 0.424f, 0.114f, 1.0f), \"4-Quad total time:\");\n"
            "        ImGui::SameLine(max_len);\n"
            "        ImGui::TextColored(ImVec4(0.949f, 0.424f, 0.114f, 1.0f), \"%s\", short_time(get_time_dhms(float(m_quad_sim.parallel_s) + q_prep)).c_str());\n"
            "    } else {\n"
            "        ImGui::Dummy({ window_padding, window_padding });\n"
            "        ImGui::SameLine();\n"
            "        imgui.text(print_str + \":\");\n"
            "        ImGui::SameLine(max_len);\n"
            "        imgui.text(short_time(get_time_dhms(time_mode.time - time_mode.prepare_time)));\n"
            "        ImGui::Dummy({ window_padding, window_padding });\n"
            "        ImGui::SameLine();\n"
            "        imgui.text(total_str + \":\");\n"
            "        ImGui::SameLine(max_len);\n"
            "        imgui.text(short_time(get_time_dhms(time_mode.time)));\n"
            "    }\n",
        )
        # Compact collapsible QuadSlicer Speedup & CAD Proof section right at bottom of Print Summary (zero floating HUD!)
        patch_once(
            gv_cpp,
            "s_quad_panel_open",
            "    legend_height = ImGui::GetCurrentWindow()->Size.y;\n"
            "    imgui.end();\n"
            "    ImGui::PopStyleColor(7);\n"
            "    ImGui::PopStyleVar(2);\n",
            "    if (m_quadrinator_preview && m_quad_sim.valid) {\n"
            "        static bool s_quad_panel_open = true;\n"
            "        auto fmt_hm = [](double sec) -> std::string {\n"
            "            int s = std::max(0, int(std::llround(sec)));\n"
            "            int h = s / 3600; s %= 3600;\n"
            "            int m = s / 60;   s %= 60;\n"
            "            char b[32];\n"
            "            if (h > 0) std::snprintf(b, sizeof(b), \"%dh%02dm\", h, m);\n"
            "            else       std::snprintf(b, sizeof(b), \"%dm%02ds\", m, s);\n"
            "            return std::string(b);\n"
            "        };\n"
            "        const ImVec4 c_ora(0.949f, 0.424f, 0.114f, 1.0f);\n"
            "        const ImVec4 c_ok(0.22f, 0.85f, 0.52f, 1.0f);\n"
            "        const ImVec4 c_wrn(0.96f, 0.74f, 0.15f, 1.0f);\n"
            "        const ImVec4 c_err(0.96f, 0.26f, 0.26f, 1.0f);\n"
            "        const ImVec4 c_dim(0.72f, 0.73f, 0.77f, 1.0f);\n"
            "        const ImVec4 v_col = (m_quad_sim.verdict == \"PASS\") ? c_ok : ((m_quad_sim.verdict == \"MARGIN_WARN\") ? c_wrn : c_err);\n"
            "        ImGui::Separator();\n"
            "        ImGui::Dummy({ window_padding, 2.0f * m_scale });\n"
            "        ImGui::SameLine();\n"
            "        char hdr[96];\n"
            "        std::snprintf(hdr, sizeof(hdr), \"%s QuadSlicer  %.2fx  [%s]###QuadSlicerToggle\",\n"
            "                      s_quad_panel_open ? \"v\" : \">\", m_quad_sim.speedup_x, m_quad_sim.verdict.c_str());\n"
            "        ImGui::PushStyleColor(ImGuiCol_Text, c_ora);\n"
            "        ImGui::PushStyleColor(ImGuiCol_Header, ImVec4(0.16f, 0.16f, 0.18f, 0.6f));\n"
            "        ImGui::PushStyleColor(ImGuiCol_HeaderHovered, ImVec4(0.949f, 0.424f, 0.114f, 0.25f));\n"
            "        ImGui::PushStyleColor(ImGuiCol_HeaderActive, ImVec4(0.949f, 0.424f, 0.114f, 0.40f));\n"
            "        if (ImGui::Selectable(hdr, false, ImGuiSelectableFlags_None, ImVec2(ImGui::GetContentRegionAvail().x - window_padding, 0.0f)))\n"
            "            s_quad_panel_open = !s_quad_panel_open;\n"
            "        ImGui::PopStyleColor(4);\n"
            "        if (s_quad_panel_open) {\n"
            "            ImGui::Dummy({ window_padding, 1.0f }); ImGui::SameLine();\n"
            "            ImGui::PushStyleColor(ImGuiCol_PlotHistogram, c_ora);\n"
            "            ImGui::PushStyleColor(ImGuiCol_FrameBg, ImVec4(0.18f, 0.18f, 0.21f, 1.0f));\n"
            "            char ov[32];\n"
            "            std::snprintf(ov, sizeof(ov), \"%.2fx / 4.00x\", m_quad_sim.speedup_x);\n"
            "            ImGui::ProgressBar(float(std::clamp(m_quad_sim.speedup_x / 4.0, 0.0, 1.0)), ImVec2(-window_padding, 14.0f * m_scale), ov);\n"
            "            ImGui::PopStyleColor(2);\n"
            "            ImGui::Dummy({ window_padding, 1.0f }); ImGui::SameLine();\n"
            "            ImGui::TextColored(c_dim, \"1-Noz %s -> 4-Quad %s\", fmt_hm(m_quad_sim.single_nozzle_s).c_str(), fmt_hm(m_quad_sim.parallel_s).c_str());\n"
            "            ImGui::Dummy({ window_padding, 1.0f }); ImGui::SameLine();\n"
            "            ImGui::TextColored(v_col, \"CAD: %s (%d cr, %.1fmm clr)\", m_quad_sim.verdict.c_str(), m_quad_sim.hard_crashes, m_quad_sim.min_cad_clr_mm);\n"
            "        }\n"
            "        ImGui::Dummy({ window_padding, window_padding * 0.5f });\n"
            "    }\n"
            "    legend_height = ImGui::GetCurrentWindow()->Size.y;\n"
            "    imgui.end();\n"
            "    ImGui::PopStyleColor(7);\n"
            "    ImGui::PopStyleVar(2);\n",
        )
        # Compact & collapsible line-by-line G-code Preview (capped height + 1-click collapse header!)
        patch_once(
            gv_cpp,
            "s_gcode_wnd_open",
            "    // window height\n"
            "    const float wnd_height = bottom - top;\n"
            "\n"
            "    // number of visible lines\n"
            "    const float text_height = ImGui::CalcTextSize(\"0\").y;\n"
            "    const ImGuiStyle& style = ImGui::GetStyle();\n"
            "    const uint64_t lines_count = static_cast<uint64_t>((wnd_height - 2.0f * style.WindowPadding.y + style.ItemSpacing.y) / (text_height + style.ItemSpacing.y));\n",
            "    static bool s_gcode_wnd_open = true;\n"
            "    const float text_height = ImGui::CalcTextSize(\"0\").y;\n"
            "    const ImGuiStyle& style = ImGui::GetStyle();\n"
            "    const float header_h = text_height + 2.0f * style.ItemSpacing.y;\n"
            "    // Compact capped height (~8 lines) when expanded, single clickable pill when collapsed!\n"
            "    const float max_compact_h = 185.0f * m_scale;\n"
            "    const float wnd_height = s_gcode_wnd_open ? std::min(bottom - top, max_compact_h) : (header_h + 2.0f * style.WindowPadding.y);\n"
            "    if (!s_gcode_wnd_open) {\n"
            "        ImGuiWrapper& imgui = *wxGetApp().imgui();\n"
            "        imgui.set_next_window_pos(right, top + 6 * m_scale, ImGuiCond_Always, 1.0f, 0.0f);\n"
            "        ImGui::SetNextWindowSize(ImVec2(145.0f * m_scale, wnd_height), ImGuiCond_Always);\n"
            "        ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 8.0f * m_scale);\n"
            "        ImGui::SetNextWindowBgAlpha(0.8f);\n"
            "        imgui.begin(std::string(\"G-code\"), ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove);\n"
            "        if (ImGui::Selectable(\"> G-code Preview###GCodeFold\", false))\n"
            "            s_gcode_wnd_open = true;\n"
            "        imgui.end();\n"
            "        ImGui::PopStyleVar(1);\n"
            "        return;\n"
            "    }\n"
            "\n"
            "    // number of visible lines\n"
            "    const uint64_t lines_count = static_cast<uint64_t>(std::max(1.0f, (wnd_height - header_h - 2.0f * style.WindowPadding.y + style.ItemSpacing.y) / (text_height + style.ItemSpacing.y)));\n",
        )
        patch_once(
            gv_cpp,
            "v G-code Preview###GCodeFold",
            "    // center the text in the window by pushing down the first line\n"
            "    const float f_lines_count = static_cast<float>(lines_count);\n"
            "    ImGui::SetCursorPosY(0.5f * (wnd_height - f_lines_count * text_height - (f_lines_count - 1.0f) * style.ItemSpacing.y));\n",
            "    if (ImGui::Selectable(\"v G-code Preview###GCodeFold\", false))\n"
            "        s_gcode_wnd_open = false;\n"
            "    ImGui::Separator();\n",
        )

    # 17. Default line-by-line G-code window collapsed (off) on first launch — 1-click toggleable via </> button!
    gui_app_hpp = orca_root / "src" / "slic3r" / "GUI" / "GUI_App.hpp"
    if gui_app_hpp.exists():
        patch_once(
            gui_app_hpp,
            "m_show_gcode_window{false};",
            "    bool             m_show_gcode_window{true};\n",
            "    bool             m_show_gcode_window{false};\n",
        )
    app_cfg_cpp = libslic3r / "AppConfig.cpp"
    if app_cfg_cpp.exists():
        patch_once(
            app_cfg_cpp,
            'set_bool("show_gcode_window", false);',
            '    if (get("show_gcode_window").empty())\n'
            '        set_bool("show_gcode_window", true);\n',
            '    if (get("show_gcode_window").empty())\n'
            '        set_bool("show_gcode_window", false);\n',
        )

    # 16. PlateTools.cpp — Expose live Quadrinator Speedup & Rev 7.1 CAD Collision Proof inside MCP `plate_slice_stats`!
    pt_cpp = orca_root / "src" / "slic3r" / "GUI" / "Mcp" / "Tools" / "PlateTools.cpp"
    if pt_cpp.exists():
        patch_once(
            pt_cpp,
            'out["quadrinator"]',
            '                json out{{"plate", index}, {"summary", std::move(summary)}};\n',
            '                json out{{"plate", index}, {"summary", std::move(summary)}};\n'
            '                if (result->quad_sim.valid) {\n'
            '                    const auto &qs = result->quad_sim;\n'
            '                    out["quadrinator"] = {\n'
            '                        {"verdict", qs.verdict},\n'
            '                        {"trust_badge", qs.trust_badge},\n'
            '                        {"cad_model", qs.cad_model_name},\n'
            '                        {"scale_mode", qs.scale_mode},\n'
            '                        {"strategy", qs.strategy_title},\n'
            '                        {"single_nozzle_s", std::round(qs.single_nozzle_s * 10.0) / 10.0},\n'
            '                        {"parallel_s", std::round(qs.parallel_s * 10.0) / 10.0},\n'
            '                        {"speedup_x", std::round(qs.speedup_x * 100.0) / 100.0},\n'
            '                        {"accel_mm_s2", qs.accel_mm_s2},\n'
            '                        {"max_vel_mm_s", qs.max_vel_mm_s},\n'
            '                        {"max_vol_flow_mm3_s", qs.max_vol_flow_mm3_s},\n'
            '                        {"crashes", qs.hard_crashes},\n'
            '                        {"margin_warns", qs.margin_warns},\n'
            '                        {"min_cad_clr_mm", std::round(qs.min_cad_clr_mm * 100.0) / 100.0},\n'
            '                        {"min_cantilever_clr_mm", std::round(qs.min_cantilever_clr_mm * 100.0) / 100.0},\n'
            '                        {"zero_stop_pct", std::round(qs.zero_stop_pct * 10.0) / 10.0},\n'
            '                        {"park_waits", qs.park_waits},\n'
            '                        {"park_wait_s", std::round(qs.park_wait_s * 100.0) / 100.0},\n'
            '                        {"dogleg_detours", qs.dogleg_detours},\n'
            '                        {"lap_width_mm", qs.lap_width_mm},\n'
            '                        {"median_weld_dt_s", std::round(qs.median_weld_dt_s * 100.0) / 100.0},\n'
            '                        {"quad_balance_pct", std::round(qs.quad_balance_pct * 10.0) / 10.0},\n'
            '                        {"quad_work_s", {qs.quad_work_s[0], qs.quad_work_s[1], qs.quad_work_s[2], qs.quad_work_s[3]}},\n'
            '                        {"bundle_dir", qs.bundle_dir},\n'
            '                    };\n'
            '                }\n',
        )

    # 18. PrintApply.cpp, Print.cpp & PrintObject.cpp — Force independent PrintObjects per cloned/identical object + re-slice on XY drag & config change!
    pr_cpp = libslic3r / "Print.cpp"
    if pr_cpp.exists():
        patch_once(
            pr_cpp,
            "object1->config().quadrinator_enable.value || object2->config().quadrinator_enable.value",
            "    auto is_print_object_the_same = [](const PrintObject* object1, const PrintObject* object2) -> bool{\n"
            "        if (object1->trafo().matrix() != object2->trafo().matrix())\n"
            "            return false;\n",
            "    auto is_print_object_the_same = [](const PrintObject* object1, const PrintObject* object2) -> bool{\n"
            "        // Quadrinator: identical objects at different bed XY positions cross (cx, cy) differently -> NEVER share sliced layers!\n"
            "        if (object1->config().quadrinator_enable.value || object2->config().quadrinator_enable.value)\n"
            "            return false;\n"
            "        if (object1->trafo().matrix() != object2->trafo().matrix())\n"
            "            return false;\n",
        )
    pa_cpp = libslic3r / "PrintApply.cpp"
    if pa_cpp.exists():
        patch_once(
            pa_cpp,
            "m_default_object_config.quadrinator_enable.value",
            "            bool belt_force_separate = m_config.belt_printer.value;\n",
            "            bool belt_force_separate = m_config.belt_printer.value || m_default_object_config.quadrinator_enable.value;\n",
        )
        patch_once(
            pa_cpp,
            "belt_instances_shifted && (m_config.belt_printer.value || m_default_object_config.quadrinator_enable.value)",
            "        if (belt_instances_shifted && m_config.belt_printer.value) {\n"
            "            for (PrintObject *object : m_objects)\n"
            "                update_apply_status(object->invalidate_step(posSlice));\n"
            "        }\n",
            "        if (belt_instances_shifted && (m_config.belt_printer.value || m_default_object_config.quadrinator_enable.value)) {\n"
            "            for (PrintObject *object : m_objects)\n"
            "                update_apply_status(object->invalidate_step(posSlice));\n"
            "        }\n",
        )
    po_cpp = libslic3r / "PrintObject.cpp"
    if po_cpp.exists():
        patch_once(
            po_cpp,
            'opt_key == "quadrinator_enable"',
            '        } else if (opt_key == "bridge_flow" || opt_key == "internal_bridge_flow") {\n'
            '            steps.emplace_back(posPerimeters);\n'
            '            steps.emplace_back(posInfill);\n'
            '            steps.emplace_back(posSupportMaterial);\n',
            '        } else if (opt_key == "bridge_flow" || opt_key == "internal_bridge_flow"\n'
            '            || opt_key == "quadrinator_enable" || opt_key == "quadrinator_seam_cx" || opt_key == "quadrinator_seam_cy"\n'
            '            || opt_key == "quadrinator_stagger_delta" || opt_key == "quadrinator_stagger_pattern"\n'
            '            || opt_key == "quadrinator_max_reach" || opt_key == "quadrinator_seam_overlap"\n'
            '            || opt_key == "quadrinator_seam_mode" || opt_key == "quadrinator_scale_mode"\n'
            '            || opt_key == "quadrinator_infill_seam_keepout") {\n'
            '            steps.emplace_back(posPerimeters);\n'
            '            steps.emplace_back(posInfill);\n'
            '            steps.emplace_back(posSupportMaterial);\n',
        )

    # 19. BackgroundSlicingProcess.cpp — Copy verified _quad_bundle/ (q1..q4.gcode + manifest.json) next to every exported G-code!
    bsp_cpp = orca_root / "src" / "slic3r" / "GUI" / "BackgroundSlicingProcess.cpp"
    if bsp_cpp.exists():
        patch_once(
            bsp_cpp,
            "copy_quad_bundle_if_present_1",
            "    if (m_export_statistics)\n"
            "        export_gcode_statistics(*m_gcode_result, gcode_statistics_path(export_path));\n"
            "\n"
            "    m_print->set_status(100, GUI::format(_L(\"G-code file exported to %1%\"), export_path));\n",
            "    if (m_export_statistics)\n"
            "        export_gcode_statistics(*m_gcode_result, gcode_statistics_path(export_path));\n"
            "    // copy_quad_bundle_if_present_1: deliver verified q1..q4.gcode + manifest.json alongside user G-code\n"
            "    if (m_gcode_result != nullptr && !m_gcode_result->quad_sim.bundle_dir.empty()) {\n"
            "        try {\n"
            "            const boost::filesystem::path src_b(m_gcode_result->quad_sim.bundle_dir);\n"
            "            const boost::filesystem::path ep(export_path);\n"
            "            const boost::filesystem::path dst_b = ep.parent_path() / (ep.stem().string() + \"_quad_bundle\");\n"
            "            if (boost::filesystem::is_directory(src_b) && src_b != dst_b) {\n"
            "                boost::filesystem::create_directories(dst_b);\n"
            "                for (const auto &ent : boost::filesystem::directory_iterator(src_b)) {\n"
            "                    if (boost::filesystem::is_regular_file(ent.path()))\n"
            "                        boost::filesystem::copy_file(ent.path(), dst_b / ent.path().filename(), boost::filesystem::copy_options::overwrite_existing);\n"
            "                }\n"
            "            }\n"
            "        } catch (...) {}\n"
            "    }\n"
            "\n"
            "    m_print->set_status(100, GUI::format(_L(\"G-code file exported to %1%\"), export_path));\n",
        )
        patch_once(
            bsp_cpp,
            "copy_quad_bundle_if_present_2",
            "    if (m_export_statistics)\n"
            "        export_gcode_statistics(*m_gcode_result, gcode_statistics_path(export_path));\n"
            "\n"
            "    // BBS\n",
            "    if (m_export_statistics)\n"
            "        export_gcode_statistics(*m_gcode_result, gcode_statistics_path(export_path));\n"
            "    // copy_quad_bundle_if_present_2: deliver verified q1..q4.gcode + manifest.json alongside user G-code\n"
            "    if (m_gcode_result != nullptr && !m_gcode_result->quad_sim.bundle_dir.empty()) {\n"
            "        try {\n"
            "            const boost::filesystem::path src_b(m_gcode_result->quad_sim.bundle_dir);\n"
            "            const boost::filesystem::path ep(export_path);\n"
            "            const boost::filesystem::path dst_b = ep.parent_path() / (ep.stem().string() + \"_quad_bundle\");\n"
            "            if (boost::filesystem::is_directory(src_b) && src_b != dst_b) {\n"
            "                boost::filesystem::create_directories(dst_b);\n"
            "                for (const auto &ent : boost::filesystem::directory_iterator(src_b)) {\n"
            "                    if (boost::filesystem::is_regular_file(ent.path()))\n"
            "                        boost::filesystem::copy_file(ent.path(), dst_b / ent.path().filename(), boost::filesystem::copy_options::overwrite_existing);\n"
            "                }\n"
            "            }\n"
            "        } catch (...) {}\n"
            "    }\n"
            "\n"
            "    // BBS\n",
        )

    # Quiet UX: silence noisy non-critical popups (Slice complete permanent card, Daily Tips,
    # infinite-duration slicing warnings, selection count toasts, network plugin nag, 20s export toast).
    spn_cpp = gui_dir / "SlicingProgressNotification.cpp"
    if spn_cpp.exists():
        patch_once(
            spn_cpp,
            "quad_quiet_slice_complete",
            "\tcase Slic3r::GUI::NotificationManager::SlicingProgressNotification::SlicingProgressState::SP_COMPLETED:\n"
            "\t{\n"
            "\t\tNotificationData data{ NotificationType::SlicingProgress, NotificationLevel::ProgressBarNotificationLevel, 0,  _u8L(\"Slice complete\") };\n"
            "\t\tupdate(data);\n"
            "\t\tm_state = EState::Shown;\n"
            "\t}\n"
            "\t\tbreak;\n",
            "\tcase Slic3r::GUI::NotificationManager::SlicingProgressNotification::SlicingProgressState::SP_COMPLETED:\n"
            "\t{\n"
            "\t\t// quad_quiet_slice_complete: hide immediately on completion instead of blocking viewport\n"
            "\t\tm_state = EState::Hidden;\n"
            "\t}\n"
            "\t\tbreak;\n",
        )
        patch_once(
            spn_cpp,
            "quad_quiet_sidebar_collapsed",
            "\tif (m_sp_state == SlicingProgressState::SP_COMPLETED && collapsed)\n"
            "\t\tm_state = EState::NotFading;\n",
            "\t// quad_quiet_sidebar_collapsed: keep completed slicing card hidden even when sidebar collapses\n"
            "\tif (m_sp_state == SlicingProgressState::SP_COMPLETED && collapsed)\n"
            "\t\tm_state = EState::Hidden;\n",
        )

    nm_cpp = gui_dir / "NotificationManager.cpp"
    if nm_cpp.exists():
        patch_once(
            nm_cpp,
            "quad_quiet_slicing_warning",
            "\tNotificationData data { NotificationType::SlicingWarning, level, 0,  _u8L(\"Warning:\") + \"\\n\" + text, link, callback };\n",
            "\t// quad_quiet_slicing_warning: auto-dismiss non-fatal slicing warnings after 4s instead of pinning forever\n"
            "\tNotificationData data { NotificationType::SlicingWarning, level, 4,  _u8L(\"Warning:\") + \"\\n\" + text, link, callback };\n",
        )
        patch_once(
            nm_cpp,
            "quad_quiet_export_toast",
            "\tNotificationData data{ NotificationType::ExportFinished, NotificationLevel::RegularNotificationLevel, on_removable ? 0 : 20,  _u8L(\"Exported successfully\") + \"\\n\" + path };\n",
            "\t// quad_quiet_export_toast: brief 3s export toast instead of 20s banner\n"
            "\tNotificationData data{ NotificationType::ExportFinished, NotificationLevel::RegularNotificationLevel, on_removable ? 4 : 3,  _u8L(\"Exported successfully\") + \"\\n\" + path };\n",
        )
        patch_once(
            nm_cpp,
            "quad_quiet_file_saved_toast",
            "    NotificationData data{ NotificationType::ExportFinished, NotificationLevel::RegularNotificationLevel, 20, text + \"\\n\" + path };\n",
            "    // quad_quiet_file_saved_toast: brief 3s toast\n"
            "    NotificationData data{ NotificationType::ExportFinished, NotificationLevel::RegularNotificationLevel, 3, text + \"\\n\" + path };\n",
        )
        patch_once(
            nm_cpp,
            "quad_quiet_plugin_missing",
            "void NotificationManager::push_plugin_missing_notification(NotificationType type,\n"
            "                                                           const std::string& text,\n"
            "                                                           const std::string& resolve_label,\n"
            "                                                           std::vector<JumpTo> body,\n"
            "                                                           std::function<bool(wxEvtHandler*)> resolve_callback)\n"
            "{\n",
            "void NotificationManager::push_plugin_missing_notification(NotificationType type,\n"
            "                                                           const std::string& text,\n"
            "                                                           const std::string& resolve_label,\n"
            "                                                           std::vector<JumpTo> body,\n"
            "                                                           std::function<bool(wxEvtHandler*)> resolve_callback)\n"
            "{\n"
            "\t// quad_quiet_plugin_missing: suppress Bambu cloud/network plugin missing nag popups\n"
            "\treturn;\n",
        )
        patch_once(
            nm_cpp,
            "quad_quiet_obj_info",
            "void NotificationManager::bbl_show_objectsinfo_notification(const std::string &text, bool is_warning, bool is_hidden)\n"
            "{\n",
            "void NotificationManager::bbl_show_objectsinfo_notification(const std::string &text, bool is_warning, bool is_hidden)\n"
            "{\n"
            "    // quad_quiet_obj_info: suppress selection-count info popups; only keep real mesh-repair warnings\n"
            "    if (!is_warning) { bbl_close_objectsinfo_notification(); return; }\n",
        )

    print("ALL QUADRINATOR TIER-2 ORCASLICER PATCHES APPLIED CLEANLY!")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
