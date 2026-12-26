"""Records a scene's draft voice lines from the wording in the scene file.

    pip install kokoro-onnx soundfile          (and ffmpeg)
    python v3/scenes/make_voice.py <model folder> print        one line, or several, by id

The model folder holds kokoro-v1.0.int8.onnx and voices-v1.0.bin, from
https://github.com/thewh1teagle/kokoro-onnx/releases/tag/model-files-v1.0

To change a line: edit its "text" in video1.json, then run this for its id. The voice settings were
matched by measurement to the first lines, whose own settings were not written down.
"""
import json
import os
import subprocess
import sys
import tempfile

import soundfile as sf
from kokoro_onnx import Kokoro

VOICE, SPEED, PITCH, TEMPO = "af_bella", 0.95, 1.22, 0.905
HERE = os.path.dirname(os.path.abspath(__file__))
V3 = os.path.dirname(HERE)

if len(sys.argv) < 3: sys.exit(__doc__)
models, ids = sys.argv[1], sys.argv[2:]
lines = json.load(open(os.path.join(HERE, "video1.json"), encoding="utf-8"))["lines"]
k = Kokoro(os.path.join(models, "kokoro-v1.0.int8.onnx"), os.path.join(models, "voices-v1.0.bin"))
for i in ids:
    x, rate = k.create(lines[i]["text"], voice=VOICE, speed=SPEED, lang="en-us")
    x = x * (0.78 / abs(x).max())                   # about -2 dB, like the other lines
    with tempfile.TemporaryDirectory() as d:
        wav = os.path.join(d, "a.wav"); sf.write(wav, x, rate)
        out = os.path.join(V3, lines[i]["file"])
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", wav, "-af",
                        f"asetrate={rate * PITCH:.0f},aresample=44100,atempo={TEMPO}",
                        "-ac", "1", "-ar", "44100", "-b:a", "80k", out], check=True)
    print(out, lines[i]["text"])
