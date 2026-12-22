"""Voice logic only. No microphone, SSH, WeNet or physical movement."""
import unittest

import numpy as np

from scripts.qst_voice import Utterance, matches


class VoiceTests(unittest.TestCase):
    def test_exact_command(self):
        self.assertTrue(matches(dict(text="分类", scores=[.98, .9])))
        for text in ("不要分类", "分类分类", "分拣", ""):
            self.assertFalse(matches(dict(text=text, scores=[.98, .99])))
        self.assertFalse(matches(dict(text="分类", scores=[.79, .99])))
        self.assertFalse(matches(dict(text="分类", scores=[.99])))

    def count_segments(self, loud_frames):
        gate = Utterance()
        silence = bytes(1280)
        loud = np.tile(np.array([-1200, 1200], dtype="<i2"), 320).tobytes()
        chunks = [silence]*15 + [loud]*loud_frames + [silence]*25
        return sum(gate.feed(chunk) is not None for chunk in chunks)

    def test_single_utterance(self):
        self.assertEqual(self.count_segments(16), 1)

    def test_reject_silence_transients_and_long_speech(self):
        for n in (0, 2, 100):
            self.assertEqual(self.count_segments(n), 0)
