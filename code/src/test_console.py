#!/usr/bin/env python3

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import laptop_console as lc


def never(_id, _since):
    return False


class MarkerTrackTest(unittest.TestCase):
    def test_needs_stable_frames(self):
        t = lc.MarkerTrack(stable_frames=3, gap_s=1.0, resend_s=0.3)
        self.assertIsNone(t.consider(5, 0.0, never))
        self.assertIsNone(t.consider(5, 0.1, never))
        self.assertEqual(t.consider(5, 0.2, never), "send")

    def test_flicker_resets_streak(self):
        t = lc.MarkerTrack(stable_frames=3, gap_s=1.0, resend_s=0.3)
        t.consider(5, 0.0, never)
        t.consider(5, 0.1, never)
        self.assertIsNone(t.consider(6, 0.2, never))
        self.assertIsNone(t.consider(5, 0.3, never))

    def test_resends_until_reply(self):
        t = lc.MarkerTrack(stable_frames=1, gap_s=1.0, resend_s=0.3)
        self.assertEqual(t.consider(5, 0.0, never), "send")
        self.assertIsNone(t.consider(5, 0.1, never))
        self.assertEqual(t.consider(5, 0.35, never), "send")
        replied = {}

        def reply(marker_id, since):
            return replied.get(marker_id, -1) >= since

        replied[5] = 0.4
        self.assertIsNone(t.consider(5, 0.8, reply))
        self.assertIsNone(t.consider(5, 2.0, reply))

    def test_old_reply_does_not_count(self):
        t = lc.MarkerTrack(stable_frames=1, gap_s=1.0, resend_s=0.3)

        def reply(marker_id, since):
            return marker_id == 5 and 0.1 >= since

        self.assertIsNone(t.consider(5, 0.0, reply))
        t.consider(None, 0.5, reply)
        t.consider(None, 1.6, reply)
        self.assertEqual(t.consider(5, 2.0, reply), "send")

    def test_short_gap_keeps_sighting(self):
        t = lc.MarkerTrack(stable_frames=1, gap_s=1.0, resend_s=0.3)
        replied = {5: 0.05}

        def reply(marker_id, since):
            return replied.get(marker_id, -1) >= since

        t.consider(5, 0.0, reply)
        t.consider(5, 0.1, reply)
        t.consider(None, 0.5, reply)
        self.assertIsNone(t.consider(5, 0.8, reply))

    def test_new_id_starts_new_sighting(self):
        t = lc.MarkerTrack(stable_frames=1, gap_s=1.0, resend_s=0.3)

        def reply(marker_id, _since):
            return marker_id == 5

        self.assertIsNone(t.consider(5, 0.0, reply))
        self.assertEqual(t.consider(6, 0.1, reply), "send")


class ProtocolTest(unittest.TestCase):
    def test_marker_reply(self):
        self.assertEqual(lc.parse_marker_reply("ACK:3"), 3)
        self.assertEqual(lc.parse_marker_reply("SKIP:12:REPEAT"), 12)
        self.assertIsNone(lc.parse_marker_reply("LOG:INFO:ACK:3"))
        self.assertIsNone(lc.parse_marker_reply("ACK:x"))

    def test_describe_hb(self):
        text = lc.describe_hb(["RUNNING", "2", "1", "1", "-"])
        self.assertEqual(text, "RUNNING markers=2 last=1 flash=on")
        self.assertIn("flash=off", lc.describe_hb(["MANUAL", "0", "-1", "0", "armed"]))
        self.assertIn("(LINE_LOST)", lc.describe_hb(["ERROR", "0", "-1", "0", "LINE_LOST"]))

    def test_mjpeg_split(self):
        part = b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: 4\r\n\r\nABCD\r\n"
        frames, rest = lc.pop_mjpeg_frames(part + part[:20])
        self.assertEqual(frames, [b"ABCD"])
        frames, rest = lc.pop_mjpeg_frames(rest + part[20:])
        self.assertEqual(frames, [b"ABCD"])


if __name__ == "__main__":
    unittest.main()
