"""Synthetic regression tests for timing, units and evidence boundaries."""

import json
import unittest
from pathlib import Path

from compare_hardware import compare


class HardwareComparison(unittest.TestCase):
    def setUp(self):
        self.trial = json.loads(Path(__file__).with_name("hardware.template.json").read_bytes())
        self.trial.update(source="synthetic", trial="fixture", model_sha256="a"*64,
                          setup="synthetic", instrument="none", raw_recording="generated",
                          trigger_time=200, rise_uncertainty=0.1, time_uncertainty=1,
                          samples=[{"time": 200+t, "height": 30+t/5} for t in (0, 2, 500)])
        self.archive = dict(schema="tcad.accuracy/1", errors=[], model_sha256="a"*64,
                            armTraces=[dict(name="arm_cycle", solverIterations=8, stepHz=hz,
                                            rise_mm=[200*i/hz for i in range(1, hz//2+1)])
                                       for hz in (240, 480)])

    def test_trigger_and_substep_interpolation(self):
        report = compare(self.archive, self.trial)
        self.assertEqual(report["source"], "synthetic")
        self.assertFalse(report["engineering_verification"])
        for r in report["comparisons"]:
            self.assertLess(r["rmse_m"], 1e-12)
            self.assertEqual(len(r["samples"]), 2)
        self.trial["samples"][1]["height"] += 0.25
        self.trial["samples"][2]["height"] += 1
        for r in compare(self.archive, self.trial)["comparisons"]:
            self.assertEqual(r["outside_bounds"], 1)
            self.assertAlmostEqual(r["max_abs_m"], 0.001)
            self.assertAlmostEqual(r["bias_m"], -0.000625)

    def test_refuse_incomplete_or_unmatched_evidence(self):
        for override in (dict(source=None), dict(model_sha256="b"*64), dict(trigger_time=201),
                         dict(samples=[]), dict(time_unit="minutes"), dict(rise_uncertainty=-1)):
            with self.assertRaises((ValueError, KeyError)):
                compare(self.archive, {**self.trial, **override})
        self.archive["armTraces"].pop()
        with self.assertRaises(ValueError):
            compare(self.archive, self.trial)


if __name__ == "__main__":
    unittest.main()
