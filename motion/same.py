"""Finds pictures that look exactly like the one before, so that motion/render.py does not have to calculate them again."""
import hashlib
import bpy
import numpy as np

def fingerprint():
    """Everything that can change from picture to picture: places, what is hidden, words, lines, meshes, materials, lights and the camera."""
    h = hashlib.blake2b(digest_size=16); add = lambda *v: h.update(repr(v).encode()); seen = set()
    def many(c, name, n): a = np.zeros(len(c) * n, np.float32); c.foreach_get(name, a); h.update(a.tobytes())
    for o in bpy.context.scene.objects:
        add(o.name, o.hide_render)
        if o.hide_render: continue
        h.update(np.array(o.matrix_world, np.float32).tobytes()); d = o.data
        if d is None or d.name_full + o.type in seen: continue
        seen.add(d.name_full + o.type)
        if o.type == "FONT": add(d.body, d.size, d.offset)
        elif o.type == "CURVE": add(d.bevel_depth, d.bevel_factor_start, d.bevel_factor_end); [many(s.points, "co", 4) for s in d.splines if s.type != "BEZIER"]; [(many(s.bezier_points, "co", 3), many(s.bezier_points, "handle_left", 3), many(s.bezier_points, "handle_right", 3)) for s in d.splines if s.type == "BEZIER"]
        elif o.type == "MESH":
            many(d.vertices, "co", 3)
            for a in d.attributes:
                if a.data_type == "FLOAT_COLOR": many(a.data, "color", 4)
        elif o.type == "LIGHT": add(d.energy, tuple(d.color))
        elif o.type == "CAMERA": add(d.lens, d.shift_x, d.shift_y, d.clip_start)
        for m in getattr(d, "materials", []):
            if m is None or m.name_full in seen: continue
            seen.add(m.name_full)
            for n in m.node_tree.nodes:
                for i in n.inputs:
                    if hasattr(i, "default_value") and not i.is_linked: v = i.default_value; add(tuple(v) if hasattr(v, "__len__") and not isinstance(v, str) else v)
    return h.digest()
