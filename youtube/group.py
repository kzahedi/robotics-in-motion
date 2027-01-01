"""Joins the short films of one sensor into one longer film, with a short fade between the parts.

python3 youtube/group.py youtube/sensor_groups.json [name ...]     makes films/groups/<name>.mp4 (needs ffmpeg)
python3 youtube/group.py youtube/sensor_groups.json --texts        only writes the descriptions with the chapters into the list

The parts and their texts come from youtube/sensors.json, the parts with voice from films/voice. The finished list works with youtube/upload.py."""
import json, os, subprocess, sys
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); FADE = .24; GROUND = "0x242628"
END = "Robotics in Motion shows the core concepts of robotics in short films."
def part(n): return os.path.join(ROOT, f"films/voice/{n}-af_heart.mp4")
def long(path): return float(subprocess.check_output(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", path]))

def texts(group, films):
    """Introduction, chapters, then the text of each part."""
    t, chapters, body = 0., [], []
    for n, title in group["parts"]:
        chapters.append(f"{int(t + .5) // 60}:{int(t + .5) % 60:02d} {title}"); t += long(part(n)); text = films[n]["description"].split(END)[0].strip(); body.append(f"{title.upper()}\n{text}")
    rest = END + films[group["parts"][0][0]]["description"].split(END)[1].replace(" The film loops without a jump.", "")
    sources = ["Sources and further reading:\n" + "\n".join(group["sources"])] if "sources" in group else []
    d = "\n\n".join([group["intro"], "\n".join(chapters), *body, *sources, rest])
    if len(d.encode()) > 5000 or "<" in d or ">" in d: sys.exit(f"{group['film']}: YouTube does not take this description ({len(d.encode())} bytes, at most 5000, no < or >).")
    return d

def join(group):
    names = [n for n, _ in group["parts"]]; chain = []; out = os.path.join(ROOT, group["film"]); os.makedirs(os.path.dirname(out), exist_ok=True)
    for i, n in enumerate(names):
        end = long(part(n)); v = f"[{i}:v]setpts=PTS-STARTPTS"
        if i: v += f",fade=t=in:st=0:d={FADE}:color={GROUND}"
        if i < len(names) - 1: v += f",fade=t=out:st={end - FADE}:d={FADE}:color={GROUND}"
        chain.append(f"{v}[v{i}];[{i}:a]asetpts=PTS-STARTPTS,apad,atrim=0:{end}[a{i}]")
    both = "".join(f"[v{i}][a{i}]" for i in range(len(names)))
    subprocess.run(["ffmpeg", "-v", "error", "-y", *[x for n in names for x in ("-i", part(n))], "-filter_complex", ";".join(chain) + f";{both}concat=n={len(names)}:v=1:a=1[v][a]", "-map", "[v]", "-map", "[a]", "-c:v", "libx264", "-preset", "slow", "-crf", "15", "-pix_fmt", "yuv420p", "-r", "25", "-c:a", "aac", "-b:a", "192k", "-movflags", "+faststart", out], check=True)
    print(f"{group['film']}   {long(out):.1f} s, {len(names)} parts")

if __name__ == "__main__":
    path, *names = sys.argv[1:]; groups = json.load(open(path)); films = {os.path.splitext(os.path.basename(f["film"]))[0]: f for f in json.load(open(os.path.join(ROOT, "youtube/sensors.json")))}
    for g in groups: g["description"] = texts(g, films)
    with open(path, "w") as f: json.dump(groups, f, indent=1, ensure_ascii=False); f.write("\n")
    for g in groups:
        if "--texts" not in names and (not names or os.path.splitext(os.path.basename(g["film"]))[0] in names): join(g)
