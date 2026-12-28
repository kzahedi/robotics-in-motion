"""Adds a spoken explanation to a film: reads "voice" from a list such as youtube/joints.json and repeats the film's loop until the text is over.

python youtube/voice.py youtube/joints.json revolute [--voice af_heart] [--speed 0.95]     makes films/voice/<name>-<voice>.mp4

Needs ffmpeg and the packages kokoro-onnx and soundfile. The two model files (kokoro-v1.0.onnx, voices-v1.0.bin) come from
https://github.com/thewh1teagle/kokoro-onnx and are looked for in $KOKORO or ~/.cache/robotics-in-motion/kokoro."""
import argparse, json, math, os, re, subprocess
import numpy as np, soundfile
from kokoro_onnx import Kokoro
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); MODEL = os.environ.get("KOKORO", os.path.expanduser("~/.cache/robotics-in-motion/kokoro")); START, PAUSE, END = .8, .38, 1.2      # seconds of silence

def trim(s, rate):
    loud = np.flatnonzero(np.abs(s) > .004); return s[max(0, loud[0] - rate // 50):loud[-1] + rate // 12]
def speak(model, text, voice, speed):
    parts = []; lang = "en-gb" if voice[0] == "b" else "en-us"
    for t in re.split(r"(?<=[.!?])\s+", text): s, rate = model.create(t, voice=voice, speed=speed, lang=lang); parts += [trim(s, rate), np.zeros(int(PAUSE * rate))]
    return np.concatenate([np.zeros(int(START * rate)), *parts[:-1]]).astype(np.float32), rate

if __name__ == "__main__":
    a = argparse.ArgumentParser(); a.add_argument("list"); a.add_argument("name"); a.add_argument("--voice", default="af_heart"); a.add_argument("--speed", type=float, default=.95); o = a.parse_args()
    film = next(f for f in json.load(open(o.list)) if os.path.splitext(os.path.basename(f["film"]))[0] == o.name); source = os.path.join(ROOT, "films", o.name + ".mp4"); out = os.path.join(ROOT, "films/voice"); os.makedirs(out, exist_ok=True); base = f"{out}/{o.name}-{o.voice}"
    s, rate = speak(Kokoro(f"{MODEL}/kokoro-v1.0.onnx", f"{MODEL}/voices-v1.0.bin"), film["voice"], o.voice, o.speed); soundfile.write(base + ".wav", s, rate)
    loop = float(subprocess.check_output(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", source])); n = math.ceil((len(s) / rate + END) / loop)
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-stream_loop", str(n - 1), "-i", source, "-i", base + ".wav", "-map", "0:v", "-map", "1:a", "-c:v", "copy", "-af", "loudnorm=I=-16:TP=-1.5:LRA=11,apad", "-ar", "48000", "-ac", "2", "-c:a", "aac", "-b:a", "192k", "-t", str(n * loop), "-movflags", "+faststart", base + ".mp4"], check=True); print(f"{base}.mp4   speech {len(s) / rate:.1f} s, film {n * loop:.0f} s ({n} rounds)")
