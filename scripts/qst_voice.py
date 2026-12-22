"""One isolated Mandarin command per cycle. Audio stays in board RAM."""
import json
from collections import deque
from pathlib import Path
import subprocess
import sys
import time

import numpy as np

PAUSE = Path("/run/qst-voice.pause")
STATE = Path("/run/qst-voice.json")
LOCK = "/run/lock/garbage-sort.lock"
MIC = ["arecord", "-q", "-D", "plughw:CARD=Device,DEV=0",
       "-t", "raw", "-f", "S16_LE", "-c", "1", "-r", "16000"]


class Utterance:
    """40 ms chunks. Require quiet before and after, reject long speech whole."""
    def __init__(self):
        self.history = deque(maxlen=8)
        self.frames = []
        self.quiet = 0
        self.noise = 220
        self.hits = 0
        self.blocked = False

    def feed(self, data):
        samples = np.frombuffer(data, dtype="<i2")
        rms = float(samples.std())
        loud = rms > max(260, self.noise * 2.6)
        if not self.frames and not loud:
            self.noise = .94*self.noise + .06*min(rms, 1500)
        if self.blocked:
            self.quiet = 0 if loud else self.quiet+1
            if self.quiet >= 14:
                self.blocked = False
                self.history.clear()
            return
        if not self.frames:
            self.history.append(data)
            if not loud:
                self.quiet += 1
                return
            if self.quiet < 6:
                self.blocked = True
                self.quiet = 0
                return
            self.frames = list(self.history)
            self.history.clear()
        else:
            self.frames.append(data)
        self.hits += int(loud)
        self.quiet = 0 if loud else self.quiet+1
        if len(self.frames) > 82:
            self.blocked = True
            self.frames = []
            self.hits = 0
        elif self.quiet >= 13:
            pcm = b"".join(self.frames) if self.hits >= 4 else None
            self.frames = []
            self.hits = 0
            return pcm


def matches(result):
    scores = result.get("scores", [])
    return (result.get("text") == "分类" and len(scores) == 2
            and all(.80 <= score <= 1 for score in scores))


def busy():
    import fcntl
    with open(LOCK, "a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return True
    return False


def status(mode, message):
    tmp = STATE.with_suffix(".tmp")
    tmp.write_text(json.dumps(dict(mode=mode, message=message)))
    tmp.replace(STATE)


def listen(recognize):
    gate = Utterance()
    with subprocess.Popen(MIC, stdout=subprocess.PIPE) as mic:
        try:
            status("listening", "主板监听中，请清空活动范围后说“分类”")
            while not PAUSE.exists() and not busy():
                data = mic.stdout.read(1280)
                if len(data) != 1280:
                    raise OSError("microphone unavailable")
                utterance = gate.feed(data)
                if utterance and matches(recognize(utterance)):
                    return True
        finally:
            mic.terminate()


def main():
    status("loading", "主板正在加载语音模型")
    from wenet_voice import recognize
    while True:
        if PAUSE.exists() or busy():
            status("paused" if PAUSE.exists() else "busy",
                   "主板监听已暂停" if PAUSE.exists() else "机械臂忙，暂停监听")
            time.sleep(.4)
            continue
        try:
            if not listen(recognize) or PAUSE.exists() or busy():
                continue
        except Exception:
            status("error", "麦克风或识别异常，稍后重试")
            time.sleep(3)
            continue
        status("sorting", "听到“分类”，正在执行一次分拣")
        result = subprocess.run(["/root/qst", "sort"], stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, text=True)
        last = next((s for s in reversed(result.stdout.splitlines())
                     if s.startswith(("本轮停止", "已松爪并回"))), "任务已结束，请核对现场")
        status("cooldown", last)
        print(last, flush=True)
        time.sleep(3)


if __name__ == "__main__":
    if sys.argv[1:] != ["--listen"]:
        raise SystemExit("Use --listen to start voice sorting")
    main()
