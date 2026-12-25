import unittest, json
import cv2
import numpy as np
from apa.contracts import BirdView, GridSpec
from apa.perception.slots import Slot, StripeDetector, SlotTracker
from apa.evaluation.slots import evaluate
from apa.storage import read, ROOT


class SlotTests(unittest.TestCase):
    def setUp(self):
        self.grid = GridSpec(500, 500, 0.04)
        self.params = json.loads(read(ROOT / "config/slots.json"))
        self.detector = StripeDetector(self.grid, self.params)
        self.q = np.array([[-1.3, 2.5], [1.3, 2.5], [1.3, 7.5], [-1.3, 7.5]])
        self.view = BirdView(
            1, np.zeros((500, 500, 3), np.uint8), np.ones((500, 500), bool), 0.04
        )

    def paint(self, q):
        cv2.polylines(
            self.view.bgr,
            [self.grid.pixels(q[[0, 3, 2, 1]])],
            False,
            (240, 240, 240),
            5,
        )

    def test_mirrored(self):
        for side in [1, -1]:
            self.paint(self.q * [1, side])
        hits = self.detector(self.view)
        self.assertEqual(len(hits), 2)
        for slot in hits:
            self.assertAlmostEqual(abs(slot.center[1]), 5, delta=0.15)
            self.assertEqual(slot.record()["occupancy"], "unknown")
            self.assertGreater(slot.center[1] * slot.axis[1], 0)
        self.view.valid[:] = False
        self.assertEqual(self.detector(self.view), [])

    def test_bad_width(self):
        self.paint(self.q * [1.6, 1])
        self.assertFalse(self.detector(self.view))

    def test_tracker(self):
        t = SlotTracker(self.params)
        s = Slot(self.q, 0.9)

        def step(f, slots, session="x"):
            return [x.track_id for x in t.update(session, f, f * 0.05, slots)]

        self.assertEqual(step(1, [s]), [1])
        self.assertEqual(step(2, []), [])
        self.assertEqual(step(3, [s, s]), [1, 2])
        self.assertEqual(step(5, [s]), [3])
        self.assertEqual(step(6, [s], "y"), [4])

    def test_scoring(self):
        rows = [dict(frame=i, x=0, y=0, yaw_deg=0) for i in [1, 2]]
        preds = [
            dict(frame=i, slots=[Slot(self.q, 0.9, i).record()] * 2) for i in [1, 2]
        ]
        refs = [
            dict(id="a", corners_world_m=self.q),
            dict(id="b", corners_world_m=self.q + 30),
        ]
        report, _ = evaluate(rows, preds, self.grid, refs, 0.65)
        self.assertEqual(report["eligible"], 2)
        self.assertEqual(report["hits"], 2)
        self.assertEqual(report["id_switches"], 1)
        self.assertEqual(report["unmatched_unscored"], 2)
