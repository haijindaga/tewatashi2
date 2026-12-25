"""Non-motion checkpoints, including a late click after stop."""
import threading
import unittest

from tewatashi_task.steps import StepGate


class StepTest(unittest.TestCase):
    def test_advance_once_per_checkpoint(self):
        gate = StepGate()
        seen = []

        def notify():
            status = gate.status()
            self.assertEqual(status["label"], "filter")
            if seen:
                self.assertFalse(gate.advance(seen[-1]))
            seen.append(status["id"])
            self.assertTrue(gate.advance(seen[-1]))
            self.assertFalse(gate.advance(seen[-1]))

        self.assertFalse(gate.advance(""))
        for _ in range(2):
            self.assertTrue(gate.wait("filter", notify, lambda: False))
            self.assertIsNone(gate.status())
        self.assertNotEqual(*seen)

    def test_stop_and_late_click(self):
        gate = StepGate()
        waiting, stop = threading.Event(), threading.Event()
        results = []
        th = threading.Thread(target=lambda: results.append(
            gate.wait("plan", waiting.set, stop.is_set)), daemon=True)
        th.start()
        self.assertTrue(waiting.wait(2))
        old = gate.status()["id"]
        stop.set()
        th.join(2)
        self.assertEqual(results, [False])
        self.assertIsNone(gate.status())
        self.assertFalse(gate.advance(old))

    def test_cancel_wins_over_next(self):
        gate = StepGate()
        stop = threading.Event()

        def notify():
            gate.advance(gate.status()["id"])
            stop.set()

        self.assertFalse(gate.wait("plan", notify, stop.is_set))
        self.assertFalse(gate.wait("plan", self.fail, stop.is_set))
        self.assertIsNone(gate.status())
