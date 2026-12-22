"""Board-side WeNet recognition. No actuator access."""
import subprocess
import json
import sys
import wave
from pathlib import Path

import numpy as np
import torch
import torchaudio
from ais_bench.infer.interface import InferSession

torch.set_num_threads(2)
root = Path(__file__).resolve().parent
vocab = {int(i): token for token, i in
         (line.rsplit(None, 1) for line in (root / "vocab.txt").read_text().splitlines())}
session = InferSession(0, str(root / "offline_encoder.om"))


def recognize(pcm, rate=16000):
    audio = torch.from_numpy(np.frombuffer(pcm, dtype="<i2").astype(np.float32))[None, :]
    if rate != 16000:
        audio = torchaudio.functional.resample(audio, rate, 16000)
    feats = torchaudio.compliance.kaldi.fbank(audio, num_mel_bins=80, dither=0,
                                             sample_frequency=16000, energy_floor=0)
    n = min(1478, len(feats))
    batch = np.zeros((1, 1478, 80), np.float32)
    batch[0, :n] = feats.numpy()[:n]
    _, lengths, _, scores, ids = session.infer([batch, np.array([n], np.int32)])
    prev, words, probs = None, [], []
    for frame in range(int(lengths.flat[0])):
        token = int(ids[0, frame, 0])
        if token != prev and token != 0:
            words.append(vocab[token])
            probs.append(round(float(np.exp(scores[0, frame, 0])), 4))
        prev = token
    return dict(text="".join(words), scores=probs)


def listen_once():
    # Select the board USB microphone by ALSA name, independent of card order.
    audio = subprocess.run(
        ["arecord", "-q", "-D", "plughw:CARD=Device,DEV=0", "-t", "raw",
         "-f", "S16_LE", "-c", "1", "-r", "16000", "-d", "3"],
        stdout=subprocess.PIPE, check=True, timeout=5).stdout
    if len(audio) != 96000:
        raise OSError("Incomplete board microphone capture")
    return recognize(audio)


if __name__ == "__main__":
    for name in sys.argv[1:]:
        with wave.open(name) as f:
            print(recognize(f.readframes(f.getnframes()), f.getframerate()), flush=True)
    print("VOICE_READY", flush=True)
    for line in sys.stdin:
        try:
            result = listen_once() if line.strip() == "LISTEN" else {"error": "无效指令"}
        except (OSError, subprocess.SubprocessError):
            result = {"error": "主板麦克风不可用，请检查 USB 音频设备"}
        except Exception:
            result = {"error": "语音识别失败"}
        print("VOICE_RESULT " + json.dumps(result), flush=True)
