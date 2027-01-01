"""blender -b --factory-startup -P motion/render.py -- joints/revolute.py <out folder> [--look dark|light] [--still 2.5] [--part 0/2] [--size 1920x1080] [--samples 32]

Renders one round of a film as numbered pictures, or a single picture at one moment. Pictures that are there already are kept. When nothing has changed since the last picture, it is used again."""
import argparse, importlib.util, os, sys, time
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import bpy
from motion.look import Film
from motion.same import fingerprint

FPS = 25
a = argparse.ArgumentParser(); a.add_argument("film"); a.add_argument("out"); a.add_argument("--look", default="dark"); a.add_argument("--still", type=float); a.add_argument("--part", default="0/1"); a.add_argument("--size", default="1920x1080"); a.add_argument("--samples", type=int, default=32)
o = a.parse_args(sys.argv[sys.argv.index("--") + 1:]); s = importlib.util.spec_from_file_location("film", o.film); m = importlib.util.module_from_spec(s); s.loader.exec_module(m)
f = Film(o.look); pose = m.build(f); f.camera_ready(o.samples, tuple(map(int, o.size.split("x")))); os.makedirs(o.out, exist_ok=True); k, n = map(int, o.part.split("/")); name = os.path.splitext(os.path.basename(o.film))[0]
def ready(t): pose(t); [u(t) for u in f.updates]; bpy.context.view_layer.update()
def picture(t, path):
    ready(t); f.scene.render.filepath = os.path.abspath(path); bpy.ops.render.render(write_still=True)
if o.still is not None: picture(o.still, f"{o.out}/{name}-{o.look}-{o.still:g}.png"); print("OK", name)
else:
    if tuple(map(int, o.part.split("/")))[1] <= 2: open(f"{o.out}/number.txt", "w").write(str(round(f.seconds * FPS)))      # motion/film.sh compares it with the pictures
    last = before = None; again = 0
    for i in range(k, round(f.seconds * FPS), n):
        p = f"{o.out}/{i:05d}.png"
        if os.path.exists(p): continue
        t0 = time.time(); ready(i / FPS); now = fingerprint()
        if now == last: os.link(before, p); again += 1; continue
        picture(i / FPS, p[:-4] + ".part.png"); os.replace(p[:-4] + ".part.png", p); last, before = now, p; print(f"OK {name} {i} {time.time() - t0:.1f} s", flush=True)
    print(f"OK {name}: {again} pictures used again", flush=True)
