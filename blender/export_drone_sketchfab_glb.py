"""
Export a clean, standalone, Sketchfab-safe uncompressed glTF 2.0 (.glb) of the
3.5-inch ESP32-S3 Freestyle FPV Quadcopter from blender/fpv_drone_sim.blend.

Guarantees:
  - Isolates ONLY QuadRoot and its descendants (strips terrain, trees, gates, helipads, lights, cameras)
  - Resets QuadRoot to world origin (level hover pose) with animations cleared
  - Converts all 3D wire NURBS curves (motor leads, battery/ESC pigtails) to meshes
  - Bakes every object's matrix_world before unparenting & deleting EMPTYs (zero displaced parts!)
  - Simplifies procedural Cycles shader networks to clean glTF 2.0 Principled PBR
    (Base Color, Metallic, Roughness, Alpha, Emission) so Sketchfab renders vividly with zero Error 23
  - Uncompressed core glTF 2.0 (export_draco_mesh_compression_enable=False)
"""

import os
import bpy
import mathutils

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.dirname(SCRIPT_DIR)
SRC_BLEND = os.path.join(SCRIPT_DIR, "fpv_drone_sim.blend")
OUT_GLB = os.path.join(ROOT_DIR, "hardware", "ESP32_S3_FPV_Quadcopter.glb")


def collect_descendants(root_obj):
    out = set()
    stack = [root_obj]
    while stack:
        cur = stack.pop()
        out.add(cur)
        for ch in cur.children:
            if ch not in out:
                stack.append(ch)
    return out


def simplify_material_for_gltf(mat):
    """Strip procedural Cycles-only shader chains while preserving exact PBR visual appearance."""
    if not mat or not mat.use_nodes or not mat.node_tree:
        return
    nt = mat.node_tree
    bsdf = next((n for n in nt.nodes if n.type == "BSDF_PRINCIPLED"), None)
    if bsdf is None:
        return

    # Sample clean scalar fallback values matching build_fpv_drone_sim.py materials
    name = mat.name
    base_rgba = tuple(mat.diffuse_color)
    metallic = float(bsdf.inputs["Metallic"].default_value) if "Metallic" in bsdf.inputs else 0.0
    roughness = float(bsdf.inputs["Roughness"].default_value) if "Roughness" in bsdf.inputs else 0.4
    alpha = float(bsdf.inputs["Alpha"].default_value) if "Alpha" in bsdf.inputs else base_rgba[3]
    em_col = tuple(bsdf.inputs["Emission Color"].default_value) if "Emission Color" in bsdf.inputs else (0, 0, 0, 1)
    em_str = float(bsdf.inputs["Emission Strength"].default_value) if "Emission Strength" in bsdf.inputs else 0.0

    # Preserve rich material appearance for procedural materials whose inputs were link-driven
    if "CarbonFiber" in name:
        base_rgba = (0.045, 0.050, 0.060, 1.0)
        metallic = 0.28
        roughness = 0.26
    elif "Copper" in name:
        base_rgba = (0.88, 0.38, 0.12, 1.0)
        metallic = 0.96
        roughness = 0.22
    elif "Tpu" in name:
        roughness = 0.42
        metallic = 0.0
    elif "Anodized" in name or "RedAlu" in name or "red_alu" in name.lower():
        metallic = 0.92
        roughness = 0.20
    elif "Prop" in name or "prop" in name.lower():
        alpha = min(alpha, 0.72) if alpha > 0.9 else alpha
        roughness = 0.14
        metallic = 0.0
    elif "LensGlass" in name or "lens" in name.lower():
        base_rgba = (0.06, 0.10, 0.18, 0.85)
        metallic = 0.15
        roughness = 0.05

    # Remove all non-BSDF / non-Output nodes so glTF 2.0 exports pure clean PBR
    out_node = next((n for n in nt.nodes if n.type == "OUTPUT_MATERIAL"), None)
    for link in list(nt.links):
        nt.links.remove(link)
    for node in list(nt.nodes):
        if node not in (bsdf, out_node):
            nt.nodes.remove(node)

    if out_node is None:
        out_node = nt.nodes.new("ShaderNodeOutputMaterial")
    nt.links.new(bsdf.outputs["BSDF"], out_node.inputs["Surface"])

    # Assign clean unlinked PBR values
    if "Base Color" in bsdf.inputs:
        bsdf.inputs["Base Color"].default_value = (base_rgba[0], base_rgba[1], base_rgba[2], 1.0)
    if "Metallic" in bsdf.inputs:
        bsdf.inputs["Metallic"].default_value = metallic
    if "Roughness" in bsdf.inputs:
        bsdf.inputs["Roughness"].default_value = roughness
    if "Alpha" in bsdf.inputs:
        bsdf.inputs["Alpha"].default_value = alpha
    if "Emission Color" in bsdf.inputs:
        bsdf.inputs["Emission Color"].default_value = em_col
    if "Emission Strength" in bsdf.inputs:
        bsdf.inputs["Emission Strength"].default_value = em_str
    # Zero out Cycles-specific inputs that confuse some glTF viewers
    for zero_in in ("Transmission Weight", "Subsurface Weight", "Coat Weight", "Sheen Weight", "Thin Film Thickness"):
        if zero_in in bsdf.inputs:
            bsdf.inputs[zero_in].default_value = 0.0

    if alpha < 0.99:
        mat.blend_method = "BLEND" if hasattr(mat, "blend_method") else "OPAQUE"


def main():
    os.makedirs(os.path.dirname(OUT_GLB), exist_ok=True)
    bpy.ops.wm.open_mainfile(filepath=SRC_BLEND)

    quad_root = bpy.data.objects.get("QuadRoot")
    if quad_root is None:
        raise RuntimeError("QuadRoot not found in fpv_drone_sim.blend")

    # 1. Clear animation on QuadRoot & descendants and place QuadRoot cleanly at origin
    drone_objs = collect_descendants(quad_root)
    for obj in drone_objs:
        obj.animation_data_clear()
        obj.hide_viewport = False
        obj.hide_render = False
        obj.hide_set(False)

    quad_root.location = (0.0, 0.0, 0.0)
    quad_root.rotation_mode = "QUATERNION"
    quad_root.rotation_quaternion = (1.0, 0.0, 0.0, 0.0)
    quad_root.scale = (1.0, 1.0, 1.0)

    # 2. Delete everything NOT belonging to QuadRoot (terrain, trees, gates, helipad, lights, cameras)
    for obj in list(bpy.data.objects):
        if obj not in drone_objs:
            bpy.data.objects.remove(obj, do_unlink=True)

    # Remove any drone-attached camera/light/thrust-cone helpers if present
    for obj in list(bpy.data.objects):
        if obj.type in ("CAMERA", "LIGHT") or "Thrust" in obj.name or "Downwash" in obj.name:
            bpy.data.objects.remove(obj, do_unlink=True)

    # 3. Evaluate depsgraph so every child's matrix_world is exact
    bpy.context.view_layer.update()

    # 4. Convert all CURVE objects (motor phase leads, battery/ESC pigtails) to MESH
    bpy.ops.object.select_all(action="DESELECT")
    curve_objs = [o for o in bpy.data.objects if o.type == "CURVE"]
    if curve_objs:
        for c in curve_objs:
            c.select_set(True)
        bpy.context.view_layer.objects.active = curve_objs[0]
        bpy.ops.object.convert(target="MESH")
        bpy.ops.object.select_all(action="DESELECT")

    # 5. Snapshot matrix_world BEFORE unparenting or deleting EMPTYs (critical!)
    bpy.context.view_layer.update()
    world_mats = {obj.name: obj.matrix_world.copy() for obj in bpy.data.objects}

    for obj in list(bpy.data.objects):
        obj.parent = None
        obj.matrix_world = world_mats[obj.name]

    # Now safely delete EMPTY parent pivots
    for obj in list(bpy.data.objects):
        if obj.type != "MESH":
            bpy.data.objects.remove(obj, do_unlink=True)

    bpy.context.view_layer.update()

    # 6. Simplify all used materials for clean Sketchfab PBR rendering
    used_mats = set()
    for obj in bpy.data.objects:
        for slot in obj.material_slots:
            if slot.material:
                used_mats.add(slot.material)
    for mat in used_mats:
        simplify_material_for_gltf(mat)

    # Compute overall bounds & mesh stats
    min_co = [1e9, 1e9, 1e9]
    max_co = [-1e9, -1e9, -1e9]
    total_polys = 0
    for obj in bpy.data.objects:
        total_polys += len(obj.data.polygons)
        for corner in obj.bound_box:
            wc = obj.matrix_world @ mathutils.Vector(corner)
            for i in range(3):
                min_co[i] = min(min_co[i], wc[i])
                max_co[i] = max(max_co[i], wc[i])

    print(f"Exporting {len(bpy.data.objects)} meshes ({total_polys} polys), "
          f"bbox X=[{min_co[0]:.3f},{max_co[0]:.3f}] Y=[{min_co[1]:.3f},{max_co[1]:.3f}] Z=[{min_co[2]:.3f},{max_co[2]:.3f}]")

    # 7. Export pure uncompressed core glTF 2.0 (.glb) — zero Draco (Sketchfab-safe!)
    bpy.ops.export_scene.gltf(
        filepath=OUT_GLB,
        export_format="GLB",
        use_selection=False,
        export_apply=True,
        export_materials="EXPORT",
        export_texcoords=True,
        export_normals=True,
        export_tangents=False,
        export_draco_mesh_compression_enable=False,
        export_animations=False,
        export_cameras=False,
        export_lights=False,
    )
    print(f"Saved Sketchfab-safe GLB: {OUT_GLB} ({os.path.getsize(OUT_GLB):,} bytes)")


if __name__ == "__main__":
    main()
