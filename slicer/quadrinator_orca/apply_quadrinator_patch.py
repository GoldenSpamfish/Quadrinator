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
    txt = path.read_text(encoding="utf-8")
    if marker in txt:
        print(f"  [SKIP] {path.name} already patched ({marker})")
        return
    if target not in txt:
        raise RuntimeError(f"Target snippet not found in {path}:\n{target[:200]}")
    if txt.count(target) != 1:
        raise RuntimeError(f"Target snippet matched {txt.count(target)} times in {path} (expected 1)")
    path.write_text(txt.replace(target, replacement, 1), encoding="utf-8")
    print(f"  [OK]   {path.name} ({marker})")


def main() -> int:
    if len(sys.argv) < 2:
        print("Usage: apply_quadrinator_patch.py <path/to/OrcaSlicer>")
        return 2
    orca_root = Path(sys.argv[1]).resolve()
    libslic3r = orca_root / "src" / "libslic3r"
    here = Path(__file__).resolve().parent

    # 0. Copy Quadrinator.hpp & Quadrinator.cpp (only when changed so Ninja mtimes stay clean)
    for fn in ("Quadrinator.hpp", "Quadrinator.cpp"):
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
        "this->quad_owner = rhs.quad_owner;",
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
        "};\n",
    )
    patch_once(
        libslic3r / "PrintConfig.hpp",
        "CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(QuadrinatorStaggerPattern)",
        "CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(SeamPosition)\n",
        "CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(SeamPosition)\n"
        "CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(QuadrinatorStaggerPattern)\n"
        "CONFIG_OPTION_ENUM_DECLARE_STATIC_MAPS(QuadrinatorSeamMode)\n",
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
        "CONFIG_OPTION_ENUM_DEFINE_STATIC_MAPS(QuadrinatorSeamMode)\n",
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
        "            // make fill\n"
        "\t\t\tf->fill_surface_extrusion(&surface_fill.surface,\n"
        "\t\t\t\tparams,\n"
        "\t\t\t\tm_regions[surface_fill.region_id]->fills.entities);\n"
        "\t\t}\n",
        "            // make fill (Quadrinator: partition fill polygons natively per quadrant BEFORE toolpaths!)\n"
        "            auto &dst_fills = m_regions[surface_fill.region_id]->fills.entities;\n"
        "            if (this->object()->config().quadrinator_enable.value) {\n"
        "                static thread_local size_t q_fill_salt = 0;\n"
        "                auto q_pieces = Quadrinator::split_fill_expolygon(*this, surface_fill.surface, surface_fill.surface.expolygon, ++q_fill_salt);\n"
        "                for (auto &[q_id, sub_ep] : q_pieces) {\n"
        "                    const size_t f_before = dst_fills.size();\n"
        "                    f->spacing = surface_fill.params.spacing;\n"
        "                    surface_fill.surface.expolygon = std::move(sub_ep);\n"
        "                    f->fill_surface_extrusion(&surface_fill.surface, params, dst_fills);\n"
        "                    for (size_t fi = f_before; fi < dst_fills.size(); ++fi)\n"
        "                        Quadrinator::tag_entity_recursive(dst_fills[fi], q_id);\n"
        "                }\n"
        "            } else {\n"
        "                f->fill_surface_extrusion(&surface_fill.surface, params, dst_fills);\n"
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
        "    m_last_quad_owner = 0;\n"
        "    m_active_quad_owner = 0;\n"
        "    if (object_layer != nullptr && object_layer->object()->config().quadrinator_enable.value) {\n"
        "        const auto qsp = Quadrinator::compute_layer_split(*object_layer);\n"
        "        char qbuf[192];\n"
        "        std::snprintf(qbuf, sizeof(qbuf),\n"
        "            \";QUAD_SPLIT X=%.3f Y=%.3f DX=%.3f DY=%.3f MODE=%s REACH=%.2f\\n\",\n"
        "            qsp.bed_x_split_mm, qsp.bed_y_split_mm, qsp.dx_mm, qsp.dy_mm,\n"
        "            Quadrinator::seam_mode_name(object_layer->object()->config().quadrinator_seam_mode.value),\n"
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
    if ";QUAD_OWNER Q" not in (libslic3r / "GCode.cpp").read_text(encoding="utf-8"):
        patch_once(
            libslic3r / "GCode.cpp",
            ";QUAD_OWNER Q0",
            "    if (path.role() != m_last_processor_extrusion_role) {\n"
            "        m_last_processor_extrusion_role = path.role();\n"
            "        sprintf(buf, \";%s%s\\n\", GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Role).c_str(), ExtrusionEntity::role_to_string(m_last_processor_extrusion_role).c_str());\n"
            "        gcode += buf;\n"
            "    }\n",
            "    const uint8_t q_eff = (path.quad_owner >= 1 && path.quad_owner <= 4) ? path.quad_owner : m_active_quad_owner;\n"
            "    if (q_eff != m_last_quad_owner) {\n"
            "        m_last_quad_owner = q_eff;\n"
            "        if (q_eff >= 1 && q_eff <= 4) {\n"
            "            sprintf(buf, \";QUAD_OWNER Q%u\\n\", static_cast<unsigned>(q_eff));\n"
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
    else:
        patch_once(
            libslic3r / "GCode.cpp",
            ";QUAD_OWNER Q0",
            "    const uint8_t q_eff = (path.quad_owner >= 1 && path.quad_owner <= 4) ? path.quad_owner : m_active_quad_owner;\n"
            "    if (q_eff >= 1 && q_eff <= 4 && q_eff != m_last_quad_owner) {\n"
            "        m_last_quad_owner = q_eff;\n"
            "        sprintf(buf, \";QUAD_OWNER Q%u\\n\", static_cast<unsigned>(q_eff));\n"
            "        gcode += buf;\n"
            "    }\n",
            "    const uint8_t q_eff = (path.quad_owner >= 1 && path.quad_owner <= 4) ? path.quad_owner : m_active_quad_owner;\n"
            "    if (q_eff != m_last_quad_owner) {\n"
            "        m_last_quad_owner = q_eff;\n"
            "        if (q_eff >= 1 && q_eff <= 4) {\n"
            "            sprintf(buf, \";QUAD_OWNER Q%u\\n\", static_cast<unsigned>(q_eff));\n"
            "            gcode += buf;\n"
            "        } else {\n"
            "            gcode += \";QUAD_OWNER Q0\\n\";\n"
            "        }\n"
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

    # 12. LibVGCodeWrapper.cpp — map MoveVertex::quad_owner (Q1..Q4) -> vivid 4-quadrant preview colors
    lw_cpp = orca_root / "src" / "slic3r" / "GUI" / "LibVGCode" / "LibVGCodeWrapper.cpp"
    if lw_cpp.exists():
        patch_once(
            lw_cpp,
            "prev.quad_owner != curr.quad_owner",
            "        || prev.mm3_per_mm != curr.mm3_per_mm || prev.acceleration != curr.acceleration || prev.jerk != curr.jerk;\n",
            "        || prev.mm3_per_mm != curr.mm3_per_mm || prev.acceleration != curr.acceleration || prev.jerk != curr.jerk\n"
            "        || prev.quad_owner != curr.quad_owner;\n",
        )
        patch_once(
            lw_cpp,
            "const bool quad_mode = result.has_quadrinator_owners;",
            "    ret.tools_colors = convert_filament_colors(str_tool_colors);\n"
            "    ret.color_print_colors = convert_filament_colors(str_color_print_colors.empty() ? str_tool_colors : str_color_print_colors);\n"
            "\n"
            "    const std::vector<Slic3r::GCodeProcessorResult::MoveVertex>& moves = result.moves;\n",
            "    const bool quad_mode = result.has_quadrinator_owners;\n"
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
            "    const std::vector<Slic3r::GCodeProcessorResult::MoveVertex>& moves = result.moves;\n",
        )
        patch_once(
            lw_cpp,
            "const uint8_t vis_ext_id = (quad_mode && curr.quad_owner >= 1 && curr.quad_owner <= 4)",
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
            "        const uint8_t vis_ext_id = (quad_mode && curr.quad_owner >= 1 && curr.quad_owner <= 4)\n"
            "            ? static_cast<uint8_t>(curr.quad_owner - 1)\n"
            "            : static_cast<uint8_t>(curr.extruder_id);\n"
            "        if (starts_path(prev, curr, i == 1)) {\n"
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

    # 13. GCodeViewer.hpp & .cpp — 4 simultaneous 30° tilted Quadrinator toolheads + Q1..Q4 colored legend
    gv_hpp = orca_root / "src" / "slic3r" / "GUI" / "GCodeViewer.hpp"
    gv_cpp = orca_root / "src" / "slic3r" / "GUI" / "GCodeViewer.cpp"
    if gv_hpp.exists() and gv_cpp.exists():
        patch_once(
            gv_hpp,
            "m_quadrinator_preview{",
            "    float m_legend_height;\n",
            "    float m_legend_height;\n"
            "    // Quadrinator 4-Head Preview Visualization State\n"
            "    bool  m_quadrinator_preview{ false };\n"
            "    Vec2f m_quad_center{ 128.0f, 128.0f };\n"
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
            "    m_quad_layer_pts.clear();\n"
            "    m_quad_layer_zs.clear();\n"
            "    std::array<double, 4> quad_volumes_mm3 = { 0.0, 0.0, 0.0, 0.0 };\n"
            "    if (m_quadrinator_preview) {\n"
            "        if (!print.objects().empty()) {\n"
            "            const auto &ocfg = print.objects().front()->config();\n"
            "            m_quad_center = Vec2f(float(ocfg.quadrinator_seam_cx.value), float(ocfg.quadrinator_seam_cy.value));\n"
            "        }\n"
            "        const size_t n_vis_layers = std::max<size_t>(1, m_viewer.get_layers_count());\n"
            "        m_quad_layer_pts.resize(n_vis_layers);\n"
            "        m_quad_layer_zs.assign(n_vis_layers, 0.2f);\n"
            "        for (size_t li = 0; li < n_vis_layers; ++li)\n"
            "            m_quad_layer_zs[li] = m_viewer.get_layer_z(li);\n"
            "        for (size_t mi = 1; mi < gcode_result.moves.size(); ++mi) {\n"
            "            const auto &mv = gcode_result.moves[mi];\n"
            "            const auto &pv = gcode_result.moves[mi - 1];\n"
            "            if (mv.type == EMoveType::Extrude && mv.quad_owner >= 1 && mv.quad_owner <= 4) {\n"
            "                const size_t q_lid = std::min<size_t>(size_t(m_viewer.get_layer_id_at(mv.position[2])), n_vis_layers - 1);\n"
            "                const size_t qi = size_t(mv.quad_owner - 1);\n"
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
            "Quadrinator 4 simultaneous 30-deg tilted toolheads",
            "        if (!imex_active) {\n"
            "            m_sequential_view.m_imex_secondary_markers.clear();\n"
            "            // The primary marker is the one every preview draws, so the carriage colour it may\n"
            "            // have been given has to come back off when no parallel mode is active.\n"
            "            m_sequential_view.marker.set_color(SequentialView::Marker::default_color());\n"
            "        }\n",
            "        if (!imex_active && m_quadrinator_preview && !m_quad_layer_pts.empty()) {\n"
            "            // Quadrinator 4 simultaneous 30-deg tilted toolheads (Q1 NE, Q2 NW, Q3 SW, Q4 SE)\n"
            "            m_sequential_view.m_show_marker = !m_no_render_path;\n"
            "            if (m_sequential_view.m_imex_secondary_markers.size() != 3) {\n"
            "                m_sequential_view.m_imex_secondary_markers.resize(3);\n"
            "                for (size_t i = 0; i < 3; ++i)\n"
            "                    m_sequential_view.m_imex_secondary_markers[i].init(m_marker_filename);\n"
            "            }\n"
            "            static const std::array<ColorRGBA, 4> q_colors = {{\n"
            "                { 0.949f, 0.424f, 0.114f, 0.92f }, // Q1 Signal Orange\n"
            "                { 0.180f, 0.769f, 0.714f, 0.92f }, // Q2 Teal Cyan\n"
            "                { 0.902f, 0.722f, 0.000f, 0.92f }, // Q3 Amber Gold\n"
            "                { 0.655f, 0.545f, 0.980f, 0.92f }, // Q4 Violet\n"
            "            }};\n"
            "            // Exact 30 deg outward corner tilt (sin30*cos45=0.3536, cos30=0.8660)\n"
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
            "            const double span_v = std::max<double>(1.0, double(endpoints[1]) - double(endpoints[0]));\n"
            "            const double frac = std::clamp((double(current[1]) - double(endpoints[0])) / span_v, 0.0, 1.0);\n"
            "            const float z_l = (top_l < m_quad_layer_zs.size()) ? m_quad_layer_zs[top_l] : curr_vertex.position[2];\n"
            "            auto quad_pos = [&](size_t qi) -> Vec3f {\n"
            "                const auto &pts = m_quad_layer_pts[top_l][qi];\n"
            "                if (!pts.empty()) {\n"
            "                    const size_t idx = std::min<size_t>(pts.size() - 1, size_t(std::llround(frac * double(pts.size() - 1))));\n"
            "                    return pts[idx];\n"
            "                }\n"
            "                return Vec3f(m_quad_center.x() + 26.0f * q_park_dir[qi].x(), m_quad_center.y() + 26.0f * q_park_dir[qi].y(), z_l);\n"
            "            };\n"
            "            m_sequential_view.marker.set_color(q_colors[0]);\n"
            "            m_sequential_view.marker.set_world_position(quad_pos(0));\n"
            "            m_sequential_view.marker.set_z_offset(m_z_offset + 0.5f);\n"
            "            m_sequential_view.marker.set_nozzle_axis(q_axes[0]);\n"
            "            for (size_t i = 0; i < 3; ++i) {\n"
            "                auto &sm = m_sequential_view.m_imex_secondary_markers[i];\n"
            "                sm.set_color(q_colors[i + 1]);\n"
            "                sm.set_world_position(quad_pos(i + 1));\n"
            "                sm.set_z_offset(m_z_offset + 0.5f);\n"
            "                sm.set_nozzle_axis(q_axes[i + 1]);\n"
            "            }\n"
            "        } else if (!imex_active) {\n"
            "            m_sequential_view.m_imex_secondary_markers.clear();\n"
            "            // The primary marker is the one every preview draws, so the carriage colour it may\n"
            "            // have been given has to come back off when no parallel mode is active.\n"
            "            m_sequential_view.marker.set_color(SequentialView::Marker::default_color());\n"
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
            "            ::sprintf(buf, imperial_units ? \"%.2f in    %s\" : \"%.2f m    %s\", fm, weight_text.c_str());\n"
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

    print("ALL QUADRINATOR TIER-2 ORCASLICER PATCHES APPLIED CLEANLY!")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
