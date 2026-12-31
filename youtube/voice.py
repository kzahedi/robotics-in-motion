"""Adds a spoken explanation to a film: reads "voice" from a list such as youtube/joints.json and repeats the film's loop until the text is over.
A film with several cases has a list of texts in "voice" and the second at which each one starts in "at".

python youtube/voice.py youtube/joints.json revolute [--voice af_heart] [--speed 1.0]     makes films/voice/<name>-<voice>.mp4

Needs ffmpeg and the packages kokoro-onnx and soundfile. The two model files (kokoro-v1.0.onnx, voices-v1.0.bin) come from
https://github.com/thewh1teagle/kokoro-onnx and are looked for in $KOKORO or ~/.cache/robotics-in-motion/kokoro."""
import argparse, json, math, os, re, subprocess
import numpy as np, soundfile
from kokoro_onnx import Kokoro
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); MODEL = os.environ.get("KOKORO", os.path.expanduser("~/.cache/robotics-in-motion/kokoro")); START, PAUSE, END = .8, .38, 1.2      # seconds of silence

def trim(s, rate):
    loud = np.flatnonzero(np.abs(s) > .004); return s[max(0, loud[0] - rate // 50):loud[-1] + rate // 12]
SAY = {r"\b[Kk]inematics\b": "kˌɪnəmˈæɾɪks", r"\ba homogeneous\b": "ɐ hˌoʊmədʒˈiːniəs", r"(?<!\ba )\b[Hh]omogeneous\b": "hˌoʊmədʒˈiːniəs", r"\bA(?= (?:one|two|three|times|B)\b)|(?<=times )A\b": "ˈeɪ"}      # words that the voice reads wrongly by itself; A as the name of a matrix
def sounds(model, text, lang):
    """The text in phonetic letters, with the words from SAY put right."""
    out, at = "", 0
    for m in sorted((m for p in SAY for m in re.finditer(p, text)), key=lambda m: m.start()): p = next(p for p in SAY if re.fullmatch(p, m.group()) or p.startswith(r"\bA") and m.group() == "A"); b = text[at:m.start()]; out += (model.tokenizer.phonemize(b, lang) if b.strip() else "") + " " + SAY[p] + " "; at = m.end()
    b = text[at:]; b = model.tokenizer.phonemize(b, lang) if re.search(r"\w", b) else b; return re.sub(r"\s+([.,:;?!])", r"\1", re.sub(r"\s+", " ", out + b)).strip()
def speak(model, text, voice, speed):
    parts = []; lang = "en-gb" if voice[0] == "b" else "en-us"
    for t in re.split(r"(?<=[.!?])\s+", text):
        own = any(re.search(p, t) for p in SAY); s, rate = model.create(sounds(model, t, lang) if own else t, voice=voice, speed=speed, lang=lang, is_phonemes=own); parts += [trim(s, rate), np.zeros(int(PAUSE * rate))]
    return np.concatenate([np.zeros(int(START * rate)), *parts[:-1]]).astype(np.float32), rate

def speak_at(model, texts, starts, end, voice, speed):
    """Each text at its own time. Stops if one runs into the next."""
    parts = [speak(model, t, voice, speed) for t in texts]; rate = parts[0][1]; out = np.zeros(int(end * rate), np.float32)
    for (s, _), a, b, t in zip(parts, starts, [*starts[1:], end], texts):
        s = s[int((START - .3) * rate):]; left = b - a - len(s) / rate; print(f"  {left:4.1f} s left after: {t[:50]}")
        if left < .1: raise SystemExit("This text is too long.")
        out[int(a * rate):int(a * rate) + len(s)] = s
    return out, rate

if __name__ == "__main__":
    a = argparse.ArgumentParser(); a.add_argument("list"); a.add_argument("name"); a.add_argument("--voice", default="af_heart"); a.add_argument("--speed", type=float, default=1.0); o = a.parse_args()
    film = next(f for f in json.load(open(o.list)) if os.path.splitext(os.path.basename(f["film"]))[0] == o.name); source = os.path.join(ROOT, "films", o.name + ".mp4"); out = os.path.join(ROOT, "films/voice"); os.makedirs(out, exist_ok=True); base = f"{out}/{o.name}-{o.voice}"
    model = Kokoro(f"{MODEL}/kokoro-v1.0.onnx", f"{MODEL}/voices-v1.0.bin"); loop = float(subprocess.check_output(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", source]))
    if "at" in film: (s, rate), n = speak_at(model, film["voice"], film["at"], loop, o.voice, o.speed), 1
    else: s, rate = speak(model, film["voice"], o.voice, o.speed); n = math.ceil((len(s) / rate + END) / loop)
    soundfile.write(base + ".wav", s, rate)
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-stream_loop", str(n - 1), "-i", source, "-i", base + ".wav", "-map", "0:v", "-map", "1:a", "-c:v", "copy", "-af", "loudnorm=I=-16:TP=-1.5:LRA=11,apad", "-ar", "48000", "-ac", "2", "-c:a", "aac", "-b:a", "192k", "-t", str(n * loop), "-movflags", "+faststart", base + ".mp4"], check=True); print(f"{base}.mp4   speech {len(s) / rate:.1f} s, film {n * loop:.0f} s ({n} rounds)")
