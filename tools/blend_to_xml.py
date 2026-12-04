"""Export the open Blender scene to the CSE 461 ray tracer XML format.

Run inside Blender (scripts in the .blend stay disabled):
  blender -b scene.blend --disable-autoexec -P tools/blend_to_xml.py -- out.xml
          [--texture apple_paint] [--width 1280] [--skip drop,lamp]

- Objects with identical geometry (shared mesh data or same vertices) become ONE base <mesh>;
  the first object places it via the mesh's own <transformations>, the rest are <instance>s.
- A multi-material object is split into one base mesh per material (spec: one materialid per mesh).
- Blender is Z-up, the ray tracer is Y-up: everything is converted with C(x,y,z) = (x, z, -y).
- The renderer supports one texture image: --texture picks it (substring of the image name);
  materials using it get texturefactor 0.8, everything else uses its average color.
"""
import hashlib
import math
import os
import shutil
import sys

import bpy
import numpy as np
from mathutils import Matrix, Vector

C = Matrix(((1, 0, 0, 0), (0, 0, 1, 0), (0, -1, 0, 0), (0, 0, 0, 1)))  # Z-up -> Y-up
C3 = C.to_3x3()


def opt(name, default):
    args = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    return args[args.index(name) + 1] if name in args else default


def out_path():
    args = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    return next((a for a in args if a.endswith(".xml")), "scene.xml")


def fmt(v, n=5):
    return " ".join(f"{x:.{n}f}" for x in v)


_img_mean = {}


def resolve_image(img):
    """Find the image file: downloaded .blend files often keep the author's absolute paths, so also
    look next to the .blend by file name and by image name (minus Blender's '.001' suffix)."""
    blend_dir = os.path.dirname(bpy.data.filepath)
    base = os.path.basename(bpy.path.abspath(img.filepath).replace("\\", "/"))
    stem = img.name.rsplit(".", 1)[0] if img.name.rsplit(".", 1)[-1].isdigit() else img.name
    cands = [bpy.path.abspath(img.filepath), os.path.join(blend_dir, base)]
    cands += [os.path.join(blend_dir, stem + ext) for ext in ("", ".png", ".jpg", ".jpeg")]
    path = next((c for c in cands if c and os.path.isfile(c)), None)
    if path and len(img.pixels) == 0:
        img.filepath = path
        img.reload()
    return path


def image_mean(img):
    """Average linear RGB of an image (used as diffuse when the image itself can't be the texture)."""
    if img.name not in _img_mean:
        resolve_image(img)
        px = np.empty(len(img.pixels), dtype=np.float32)
        img.pixels.foreach_get(px)
        _img_mean[img.name] = px.reshape(-1, 4)[:, :3].mean(axis=0) if px.size else np.array([0.8] * 3)
    return _img_mean[img.name]


def upstream_image(node, seen=None):
    """First image texture feeding `node` (through color-adjust nodes like Hue/Sat, Bright/Contrast)."""
    seen = seen or set()
    if node.name in seen:
        return None
    seen.add(node.name)
    if node.type == 'TEX_IMAGE' and node.image:
        return node
    for inp in node.inputs:
        for l in inp.links:
            found = upstream_image(l.from_node, seen)
            if found:
                return found
    return None


def material_params(mat, tex_key):
    """Map a Principled BSDF material to (ambient, diffuse, specular, exponent, mirror, texfactor, uses_tex)."""
    base, rough, metal, trans, uses_tex = np.array([0.8, 0.8, 0.8]), 0.5, 0.0, 0.0, False
    bsdf = None
    if mat and mat.node_tree:
        bsdf = next((n for n in mat.node_tree.nodes if n.type == 'BSDF_PRINCIPLED'), None)
    if bsdf:
        bc = bsdf.inputs['Base Color']
        if bc.is_linked:
            img_node = upstream_image(bc.links[0].from_node)
            if img_node:
                base = image_mean(img_node.image)  # sRGB pixel values: already display-space
                uses_tex = tex_key and tex_key in img_node.image.name
        else:
            base = np.clip(np.array(bc.default_value[:3]) ** (1 / 2.2), 0, 1)  # linear -> display
        rough = bsdf.inputs['Roughness'].default_value
        metal = bsdf.inputs['Metallic'].default_value
        t = bsdf.inputs.get('Transmission Weight') or bsdf.inputs.get('Transmission')
        trans = t.default_value if t else 0.0
    spec = 0.1 + 0.6 * (1 - rough)
    exponent = max(4.0, min(256.0, 2.0 / max(rough, 0.05) ** 2))
    mirror = min(0.8, 0.6 * metal + 0.5 * trans)
    diffuse = base * (1 - 0.7 * trans)
    return 0.25 * diffuse, diffuse, [spec] * 3, exponent, [mirror] * 3, 0.8 if uses_tex else 0.0, uses_tex


def geometry_key(mesh):
    h = hashlib.sha1()
    co = np.empty(len(mesh.vertices) * 3, dtype=np.float32)
    mesh.vertices.foreach_get("co", co)
    h.update(np.round(co, 4).tobytes())
    h.update(str(len(mesh.polygons)).encode())
    return h.hexdigest()


def main():
    tex_key = opt("--texture", "apple_paint")
    width = int(opt("--width", "1280"))
    skip = [s for s in opt("--skip", "").split(",") if s]
    white_lights = "--white-lights" in sys.argv
    args = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    mat_override = {}
    for i, a in enumerate(args[:-1]):
        if a == "--mat":
            name, rgb = args[i + 1].split("=")
            mat_override[name] = [float(x) for x in rgb.split(",")]
    out = out_path()
    scene = bpy.context.scene
    dg = bpy.context.evaluated_depsgraph_get()

    V, UV, N = [], [], []
    uv_idx, n_idx = {}, {}

    def add_uv(uv):
        k = (round(uv[0], 5), round(uv[1], 5))
        if k not in uv_idx:
            uv_idx[k] = len(UV); UV.append(k)
        return uv_idx[k] + 1

    def add_n(n):
        k = (round(n[0], 4), round(n[1], 4), round(n[2], 4))
        if k not in n_idx:
            n_idx[k] = len(N); N.append(k)
        return n_idx[k] + 1

    materials, mat_ids = [], {}
    tex_path = None

    def mat_id(mat):
        nonlocal tex_path
        key = mat.name if mat else "__default__"
        if key not in mat_ids:
            p = material_params(mat, tex_key)
            if key in mat_override:  # --mat name=r,g,b: hand-picked diffuse for materials this renderer can't reproduce
                d = np.array(mat_override[key])
                p = (0.25 * d, d) + p[2:]
            mat_ids[key] = len(materials) + 1
            materials.append(p)
            if p[6] and tex_path is None:
                img = next(n.image for n in mat.node_tree.nodes if n.type == 'TEX_IMAGE' and n.image and tex_key in n.image.name)
                tex_path = resolve_image(img)
        return mat_ids[key]

    bases = {}      # (geometry key, material slot) -> base mesh dict
    placements = []  # (base key, Y-up world matrix)
    for obj in scene.objects:
        if obj.type != 'MESH' or not obj.visible_get() or any(s in obj.name for s in skip):
            continue
        ev = obj.evaluated_get(dg)
        mesh = ev.to_mesh()
        mesh.calc_loop_triangles()
        gkey = geometry_key(mesh)
        uv_layer = mesh.uv_layers.active
        cn = mesh.corner_normals
        slots = {}
        for tri in mesh.loop_triangles:
            slots.setdefault(tri.material_index, []).append(tri)
        for mi, tris in slots.items():
            key = (gkey, mi)
            if key not in bases:
                vbase = len(V)
                for v in mesh.vertices:
                    V.append(tuple(C3 @ v.co))
                faces = []
                for tri in tris:
                    toks = []
                    for li, vi in zip(tri.loops, tri.vertices):
                        t = add_uv(uv_layer.data[li].uv) if uv_layer else 0
                        n = add_n(tuple(C3 @ cn[li].vector))
                        toks.append(f"{vbase + vi + 1}/{t}/{n}" if t else f"{vbase + vi + 1}//{n}")
                    faces.append(" ".join(toks))
                mat = obj.material_slots[mi].material if mi < len(obj.material_slots) else None
                bases[key] = {"id": len(bases) + 1, "name": f"{obj.name}[{mi}]", "faces": faces,
                              "mat": mat_id(mat), "first": None}
            placements.append((key, C @ obj.matrix_world @ C.inverted()))
        ev.to_mesh_clear()

    # Transformations: decompose each placement into T * R * S (exact when the matrix has no shear)
    trans_xml, objects_xml, inst_id = [], [], len(bases) + 1
    for k, (key, M) in enumerate(placements, 1):
        loc, quat, scale = M.decompose()
        err = max(abs(a - b) for ra, rb in zip(M, Matrix.LocRotScale(loc, quat, scale)) for a, b in zip(ra, rb))
        if err > 1e-3:
            print(f"[warn] placement {k} has shear (err {err:.4f}); exported as nearest T*R*S")
        axis, ang = quat.to_axis_angle()
        trans_xml.append(f"<translation id=\"{k}\">{fmt(loc)}</translation>"
                         f"<rotation id=\"{k}\">{math.degrees(ang):.5f} {fmt(axis)}</rotation>"
                         f"<scaling id=\"{k}\">{fmt(scale)}</scaling>")
        b = bases[key]
        if b["first"] is None:
            b["first"] = k
        else:
            objects_xml.append(f"<instance id=\"{inst_id}\"><basemeshid>{b['id']}</basemeshid><materialid>{b['mat']}</materialid>"
                               f"<transformations>t{k} r{k} s{k}</transformations></instance>")
            inst_id += 1
    mesh_xml = [f"<!-- {b['name']} --><mesh id=\"{b['id']}\"><materialid>{b['mat']}</materialid>"
                f"<transformations>t{b['first']} r{b['first']} s{b['first']}</transformations>"
                f"<faces>\n" + "\n".join(b["faces"]) + "\n</faces></mesh>" for b in bases.values()]

    # Camera: Blender camera looks down its local -Z with local +Y up
    cam = scene.camera
    cm = C @ cam.matrix_world
    pos, gaze, up = cm.translation, (cm.to_3x3() @ Vector((0, 0, -1))), (cm.to_3x3() @ Vector((0, 1, 0)))
    rx, ry = scene.render.resolution_x, scene.render.resolution_y
    height = round(width * ry / rx)
    half_w = math.tan(cam.data.angle / 2) if rx >= ry else math.tan(cam.data.angle / 2) * rx / ry
    half_h = half_w * ry / rx

    # Lights: point/area/spot -> point light, sun -> triangular light. Intensities normalized so the
    # strongest light gives irradiance ~180 at the scene center (Blender watts don't map to [0,255]).
    center = sum((Vector(p[1].translation) for p in placements), Vector()) / max(1, len(placements))
    lights = [o for o in scene.objects if o.type == 'LIGHT' and o.visible_get()]
    pls, tls = [], []
    for o in lights:
        p = C @ o.matrix_world.translation
        if o.data.type == 'SUN':
            d = (C3 @ o.matrix_world.to_3x3() @ Vector((0, 0, -1))).normalized()
            w_ = d.orthogonal().normalized()
            u_ = w_.cross(d)  # (v1-v2)x(v1-v3) = u x w = d
            tls.append((p, p + u_, p + w_, o.data.energy))
        else:
            col = (1.0, 1.0, 1.0) if white_lights else tuple(o.data.color)
            pls.append((p, o.data.energy, (p - center).length_squared, col))
    peak = max([e / d2 for _, e, d2, _ in pls] + [1e-9])
    exposure = float(opt("--exposure", "110"))  # irradiance of the strongest light at the scene center
    amb = opt("--ambient", "25")
    lights_xml = [f"<ambientlight>{amb} {amb} {amb}</ambientlight>"]
    for i, (p, e, d2, col) in enumerate(pls, 1):
        inten = exposure * e / peak  # E = I/d^2 at center = exposure * (e/d2)/peak
        lights_xml.append(f"<pointlight id=\"{i}\"><position>{fmt(p)}</position>"
                          f"<intensity>{fmt([inten * c for c in col], 2)}</intensity></pointlight>")
    for i, (a, b, c, e) in enumerate(tls, len(pls) + 1):
        lights_xml.append(f"<triangularlight id=\"{i}\"><vertex1>{fmt(a)}</vertex1><vertex2>{fmt(b)}</vertex2>"
                          f"<vertex3>{fmt(c)}</vertex3><intensity>150 150 150</intensity></triangularlight>")

    w = ["<scene>\n<maxraytracedepth>3</maxraytracedepth>\n<background>20 22 28</background>\n",
         f"<camera><position>{fmt(pos)}</position><gaze>{fmt(gaze)}</gaze><up>{fmt(up)}</up>"
         f"<nearplane>{-half_w:.5f} {half_w:.5f} {-half_h:.5f} {half_h:.5f}</nearplane><neardistance>1</neardistance>"
         f"<imageresolution>{width} {height}</imageresolution></camera>\n",
         "<lights>" + "".join(lights_xml) + "</lights>\n<materials>\n"]
    for k, (am, di, sp, ex, mi, tf, _) in enumerate(materials, 1):
        w.append(f"<material id=\"{k}\"><ambient>{fmt(am, 3)}</ambient><diffuse>{fmt(di, 3)}</diffuse>"
                 f"<specular>{fmt(sp, 3)}</specular><phongexponent>{ex:.1f}</phongexponent>"
                 f"<mirrorreflectance>{fmt(mi, 3)}</mirrorreflectance><texturefactor>{tf}</texturefactor></material>\n")
    w.append("</materials>\n<transformations>\n" + "\n".join(trans_xml) + "\n</transformations>\n")
    w.append("<vertexdata>\n" + "\n".join(fmt(v) for v in V) + "\n</vertexdata>\n")
    w.append("<texturedata>\n" + "\n".join(fmt(u) for u in UV) + "\n</texturedata>\n")
    w.append("<normaldata>\n" + "\n".join(fmt(n, 4) for n in N) + "\n</normaldata>\n")
    if tex_path and os.path.isfile(tex_path):
        dst = os.path.join(os.path.dirname(os.path.abspath(out)), os.path.basename(tex_path))
        if os.path.abspath(tex_path) != dst:
            shutil.copyfile(tex_path, dst)
        w.append(f"<textureimage>{os.path.basename(tex_path)}</textureimage>\n")
    w.append("<objects>\n" + "\n".join(mesh_xml + objects_xml) + "\n</objects>\n</scene>\n")
    with open(out, "w", encoding="ascii") as fp:
        fp.writelines(w)

    unique = sum(len(b["faces"]) for b in bases.values())
    total = sum(len(bases[k]["faces"]) for k, _ in placements)
    print(f"EXPORT {out}: {len(bases)} base meshes ({unique:,} unique tris), "
          f"{len(placements) - len(bases)} instances, {total:,} rendered tris, {len(materials)} materials, "
          f"{len(pls)} point + {len(tls)} triangular lights, texture={os.path.basename(tex_path) if tex_path else None}")


main()
