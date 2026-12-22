"""Headless regression checks for the public demo."""
import unittest
from pathlib import Path
from itertools import product

from streamlit.testing.v1 import AppTest

from simulation.cycle import ARMS, MODES, simulate


class DemoTests(unittest.TestCase):
    def test_all_controller_pairs(self):
        for arm, mode in product(ARMS, MODES):
            with self.subTest(arm=arm, mode=mode):
                result, replay = simulate(arm, mode)
                self.assertEqual(result["Outcome"], "Complete", result)
                self.assertEqual((result["Arm"], result["Cooling"]), (arm, mode))
                frames = replay["frames"]
                self.assertEqual(frames[-1]["state"], "COMPLETE")
                self.assertLessEqual(max(frames[-1]["temp"]), 35)
                self.assertLessEqual(result["Gap (°C)"], 3)
                self.assertGreater(result["Est. Wh"], 0)
                self.assertTrue(all(f["permit"] or f["u"] == 0 for f in frames))
                for zone in (1, 2):
                    self.assertTrue(any(f["state"] == f"COOL · Zone {zone}" for f in frames))

    def test_timeout_inhibits_fan(self):
        row, replay = simulate(ARMS[0], next(iter(MODES)), timeout=30)
        self.assertEqual(row["Outcome"], "Incomplete")
        self.assertEqual(row["Reason"], "Cycle timeout")
        self.assertEqual(replay["frames"][-1]["u"], 0)

    def test_session_history_and_reset(self):
        app = AppTest.from_file(str(Path(__file__).resolve().parents[1] / "app.py"), default_timeout=90).run()
        self.assertFalse(app.exception)
        self.assertEqual(len(app.tabs), 3)
        app.selectbox[1].select("Thermostat")
        for action in ("Run Cycle", "Reset"):
            next(b for b in app.button if b.label == action).click().run()
            self.assertFalse(app.exception)
            self.assertEqual(len(app.dataframe[0].value), 1)
        self.assertEqual(app.selectbox[1].value, "Fixed Linear MPC")
        self.assertFalse(app.session_state["show_result"])
        self.assertFalse(AppTest.from_file(str(Path(__file__).resolve().parents[1] / "app.py"), default_timeout=90).run().session_state["history"])
