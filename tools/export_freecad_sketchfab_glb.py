"""
Export the FreeCAD 26.3 parametric CAD drone assembly (Drone.FCStd -> 156 STLs + manifest.json)
as an uncompressed, Sketchfab-safe glTF 2.0 (.glb) model with crisp CAD edge-split normals,
packed 3K twill carbon fiber weave texture, translucent emerald props, and glowing FC LEDs.

Usage:
  blender --background --python tools/export_freecad_sketchfab_glb.py -- \
      --mesh-dir <dir_with_stl_and_manifest> \
      --output hardware/ESP32_S3_FPV_Quadcopter_CAD.glb
"""

import json
import math
import os
import sys

import bpy
import mathutils


SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(SCRIPT_DIR)
DEFAULT_OUT = os.path.join(REPO_ROOT, "hardware", "ESP32_S3_FPV_Quadcopter_CAD.glb")


def _parse_arg(flag, default=None):
    if flag in sys.argv:
        idx = sys.argv.index(flag)
        if idx + 1 < len(sys.argv):
            return sys.argv[idx + 1]
    return default


def _new_mat(name):
    mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    return mat


def _bsdf(mat):
    return next(n for n in mat.node_tree.nodes if n.type == "BSDF_PRINCIPLED")


def _set(node, key, val):
    if key in node.inputs:
        node.inputs[key].default_value = val


def create_carbon_twill_image(size=256):
    """Create a seamless 2x2 twill 3K carbon-fiber weave texture packed for glTF 2.0."""
    img = bpy.data.images.new("CarbonFiber3K_Albedo", width=size, height=size, alpha=False)
    pixels = [0.0] * (size * size * 4)
    cell = size // 8  # 8 tows across tile (32 px per tow)
    for y in range(size):
        ty = (y // cell) % 4
        fy = (y % cell) / float(cell)
        for x in range(size):
            tx = (x // cell) % 4
            fx = (x % cell) / float(cell)
            # 2x2 diagonal twill weave pattern
            phase = (tx + ty) % 4
            if phase < 2:
                # Warp tow (horizontal fibers, subtle sheen gradient along x)
                shade = 0.085 + 0.048 * math.sin(fy * math.pi)
                # Subtle micro-fiber lines
                shade *= 0.94 + 0.06 * math.sin(fy * math.pi * 8.0)
            else:
                # Weft tow (vertical fibers, darker contrast)
                shade = 0.040 + 0.030 * math.sin(fx * math.pi)
                shade *= 0.94 + 0.06 * math.sin(fx * math.pi * 8.0)
            # Darken tow seams very slightly
            seam = min(fx, 1.0 - fx, fy, 1.0 - fy)
            if seam < 0.07:
                shade *= 0.72 + 4.0 * seam
            idx = (y * size + x) * 4
            pixels[idx + 0] = shade * 0.96
            pixels[idx + 1] = shade * 1.00
            pixels[idx + 2] = shade * 1.08
            pixels[idx + 3] = 1.0
    img.pixels.foreach_set(pixels)
    img.pack()
    return img


def make_gltf_pbr(name, color, metallic=0.0, roughness=0.35, alpha=1.0,
                  emission=None, emission_strength=0.0):
    """Pure glTF 2.0 core Principled BSDF material (zero Cycles-only shader nodes)."""
    mat = _new_mat(name)
    bsdf = _bsdf(mat)
    _set(bsdf, "Base Color", (*color, 1.0))
    _set(bsdf, "Metallic", metallic)
    _set(bsdf, "Roughness", roughness)
    if alpha < 0.999:
        _set(bsdf, "Alpha", alpha)
        if hasattr(mat, "blend_method"):
            mat.blend_method = "BLEND"
    if emission is not None and emission_strength > 0.0:
        _set(bsdf, "Emission Color", (*emission, 1.0))
        _set(bsdf, "Emission Strength", emission_strength)
    return mat


def make_carbon_gltf_mat():
    mat = _new_mat("CAD_CarbonFiber3K")
    nt = mat.node_tree
    nodes = nt.nodes
    links = nt.links
    bsdf = _bsdf(mat)

    tex = nodes.new("ShaderNodeTexImage")
    tex.image = create_carbon_twill_image(256)
    links.new(tex.outputs["Color"], bsdf.inputs["Base Color"])

    _set(bsdf, "Metallic", 0.22)
    _set(bsdf, "Roughness", 0.30)
    return mat


def build_cad_materials():
    """glTF 2.0 / Sketchfab-optimized PBR materials faithful to Drone.FCStd."""
    return {
        "carbon": make_carbon_gltf_mat(),
        "red_alu": make_gltf_pbr("CAD_RedAlu", (0.78, 0.045, 0.050), metallic=0.88, roughness=0.22),
        "steel": make_gltf_pbr("CAD_Steel", (0.80, 0.82, 0.86), metallic=0.92, roughness=0.20),
        "gunmetal": make_gltf_pbr("CAD_Gunmetal", (0.16, 0.175, 0.20), metallic=0.75, roughness=0.28),
        "gold": make_gltf_pbr("CAD_Gold", (0.92, 0.68, 0.16), metallic=0.95, roughness=0.18),
        "solder": make_gltf_pbr("CAD_Solder", (0.84, 0.86, 0.90), metallic=0.92, roughness=0.16),
        "copper": make_gltf_pbr("CAD_Copper", (0.88, 0.38, 0.13), metallic=0.95, roughness=0.24),
        "tpu": make_gltf_pbr("CAD_TpuOrange", (0.88, 0.17, 0.008), metallic=0.0, roughness=0.36),
        "pcb_blue": make_gltf_pbr("CAD_PcbBlue", (0.02, 0.14, 0.48), metallic=0.10, roughness=0.24),
        "pcb_black": make_gltf_pbr("CAD_PcbBlack", (0.025, 0.028, 0.035), metallic=0.08, roughness=0.28),
        "cap_black": make_gltf_pbr("CAD_CapBlack", (0.03, 0.035, 0.042), metallic=0.18, roughness=0.22),
        "lipo_blue": make_gltf_pbr("CAD_LiPoBlue", (0.025, 0.14, 0.58), metallic=0.14, roughness=0.22),
        "strap": make_gltf_pbr("CAD_StrapCharcoal", (0.042, 0.046, 0.052), metallic=0.0, roughness=0.80),
        "rubber": make_gltf_pbr("CAD_Rubber", (0.030, 0.033, 0.038), metallic=0.0, roughness=0.74),
        "wire_red": make_gltf_pbr("CAD_WireRed", (0.72, 0.025, 0.022), metallic=0.0, roughness=0.34),
        "wire_black": make_gltf_pbr("CAD_WireBlack", (0.025, 0.028, 0.034), metallic=0.0, roughness=0.38),
        "wire_dark": make_gltf_pbr("CAD_WireDark", (0.09, 0.10, 0.12), metallic=0.0, roughness=0.38),
        "xt30_yellow": make_gltf_pbr("CAD_XT30Yellow", (0.94, 0.65, 0.015), metallic=0.0, roughness=0.26),
        "white_plastic": make_gltf_pbr("CAD_WhitePlastic", (0.84, 0.84, 0.82), metallic=0.0, roughness=0.38),
        "prop_green": make_gltf_pbr(
            "CAD_PropGreen",
            (0.015, 0.64, 0.17),
            metallic=0.04,
            roughness=0.12,
            alpha=0.78,
        ),
        "lens_glass": make_gltf_pbr(
            "CAD_LensGlass",
            (0.008, 0.025, 0.070),
            metallic=0.35,
            roughness=0.04,
        ),
        "led_green": make_gltf_pbr(
            "CAD_LedGreen", (0.10, 1.0, 0.30),
            emission=(0.15, 1.0, 0.35), emission_strength=4.5,
        ),
        "led_cyan": make_gltf_pbr(
            "CAD_LedCyan", (0.10, 0.85, 1.0),
            emission=(0.10, 0.85, 1.0), emission_strength=5.0,
        ),
        "led_rear": make_gltf_pbr(
            "CAD_LedRear", (1.0, 0.18, 0.03),
            emission=(1.0, 0.22, 0.04), emission_strength=5.0,
        ),
    }


def apply_box_uv(mesh, tile_m=0.016):
    """Fast triplanar box UV mapping in meters so 3K carbon weave scales uniformly across every plate."""
    uv_layer = mesh.uv_layers.new(name="UVMap")
    uv_data = uv_layer.data
    verts = mesh.vertices
    inv = 1.0 / tile_m
    for poly in mesh.polygons:
        n = poly.normal
        ax, ay, az = abs(n.x), abs(n.y), abs(n.z)
        for loop_idx in poly.loop_indices:
            co = verts[mesh.loops[loop_idx].vertex_index].co
            if az >= ax and az >= ay:
                u, v = co.x * inv, co.y * inv
            elif ax >= ay and ax >= az:
                u, v = co.y * inv, co.z * inv
            else:
                u, v = co.x * inv, co.z * inv
            uv_data[loop_idx].uv = (u, v)


def import_stl_mesh(filepath):
    before = set(bpy.data.objects)
    if hasattr(bpy.ops.wm, "stl_import"):
        bpy.ops.wm.stl_import(filepath=filepath)
    else:
        bpy.ops.import_mesh.stl(filepath=filepath)
    after = set(bpy.data.objects)
    new_objs = list(after - before)
    if not new_objs:
        raise RuntimeError(f"Failed to import STL: {filepath}")
    return new_objs[0]


def main():
    mesh_dir = _parse_arg("--mesh-dir")
    out_path = _parse_arg("--output", DEFAULT_OUT)
    if not mesh_dir or not os.path.isdir(mesh_dir):
        raise FileNotFoundError(f"Missing --mesh-dir: {mesh_dir}")

    manifest_path = os.path.join(mesh_dir, "manifest.json")
    with open(manifest_path, "r", encoding="utf-8") as f:
        manifest = json.load(f)

    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene

    # Root empty matching standard Sketchfab display orientation
    root = bpy.data.objects.new("ESP32_S3_FPV_Drone_CAD", None)
    scene.collection.objects.link(root)

    mats = build_cad_materials()
    scale_mtx = mathutils.Matrix.Scale(0.001, 4)  # FreeCAD mm -> meters

    group_empties = {}
    total_tris = 0
    final_tris = 0
    max_tris_part = ("", 0)
    imported = 0

    parts = manifest["parts"] if isinstance(manifest, dict) else manifest

    for item in parts:
        stl_rel = item.get("file") or item.get("stl")
        part_name = item.get("name") or item.get("label") or "Part"
        stl_path = os.path.join(mesh_dir, stl_rel)
        if not os.path.isfile(stl_path):
            continue

        obj = import_stl_mesh(stl_path)
        obj.name = part_name
        obj.location = (0.0, 0.0, 0.0)
        obj.rotation_euler = (0.0, 0.0, 0.0)
        obj.scale = (1.0, 1.0, 1.0)

        mesh = obj.data
        mesh.transform(scale_mtx)

        # Clean smooth shading
        mesh.polygons.foreach_set("use_smooth", [True] * len(mesh.polygons))
        mesh.update()

        mat_key = item.get("material_key", "gunmetal")
        mat = mats.get(mat_key, mats["gunmetal"])
        mesh.materials.clear()
        mesh.materials.append(mat)

        tri_count = len(mesh.polygons)
        total_tris += tri_count

        # 1) Planar dissolve on dense flat CAD plates (preserves circular bolt holes & bevels)
        if tri_count > 2500:
            bpy.context.view_layer.objects.active = obj
            pdec = obj.modifiers.new(name="CADPlanarClean", type="DECIMATE")
            pdec.decimate_type = "DISSOLVE"
            pdec.angle_limit = math.radians(1.5)
            bpy.ops.object.modifier_apply(modifier=pdec.name)

            tri_mod = obj.modifiers.new(name="CADTriangulate", type="TRIANGULATE")
            tri_mod.quad_method = "BEAUTY"
            tri_mod.ngon_method = "BEAUTY"
            bpy.ops.object.modifier_apply(modifier=tri_mod.name)

        # 2) Gentle collapse decimation only on still-dense curved parts (prop blades, coils, wires)
        cur_tris = len(obj.data.polygons)
        target_cap = 5000 if mat_key == "prop_green" else 3500
        if cur_tris > target_cap:
            bpy.context.view_layer.objects.active = obj
            cdec = obj.modifiers.new(name="CADCurveDecimate", type="DECIMATE")
            cdec.decimate_type = "COLLAPSE"
            cdec.ratio = float(target_cap) / float(cur_tris)
            bpy.ops.object.modifier_apply(modifier=cdec.name)

        # Re-apply smooth shading + box UV (for carbon) AFTER topology cleanup
        obj.data.polygons.foreach_set("use_smooth", [True] * len(obj.data.polygons))
        obj.data.update()
        if mat_key == "carbon":
            while obj.data.uv_layers:
                obj.data.uv_layers.remove(obj.data.uv_layers[0])
            apply_box_uv(obj.data, tile_m=0.014)

        es = obj.modifiers.new(name="CADEdgeSplit", type="EDGE_SPLIT")
        es.use_edge_angle = True
        es.split_angle = math.radians(32.0)

        grp_name = item.get("group", "Drone") or "Drone"
        if grp_name not in group_empties:
            g_empty = bpy.data.objects.new(grp_name, None)
            g_empty.parent = root
            scene.collection.objects.link(g_empty)
            group_empties[grp_name] = g_empty
        obj.parent = group_empties[grp_name]

        cur_final = len(obj.data.polygons)
        final_tris += cur_final
        if cur_final > max_tris_part[1]:
            max_tris_part = (obj.name, cur_final)
        imported += 1

    # Rotate -90 deg around Z so FreeCAD +X nose points toward glTF +Z (front camera)
    root.rotation_euler = (0.0, 0.0, math.radians(-90.0))

    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    bpy.ops.export_scene.gltf(
        filepath=out_path,
        export_format="GLB",
        export_draco_mesh_compression_enable=False,
        export_apply=True,
        export_yup=True,
        export_normals=True,
        export_texcoords=True,
        export_materials="EXPORT",
        export_lights=False,
        export_cameras=False,
        export_animations=False,
    )

    size_mb = os.path.getsize(out_path) / (1024.0 * 1024.0)
    print(
        f"EXPORTED_CAD_GLB={out_path} parts={imported} raw_tris={total_tris} "
        f"final_tris={final_tris} densest={max_tris_part[0]}({max_tris_part[1]}) size_mb={size_mb:.2f}"
    )


if __name__ == "__main__":
    main()
