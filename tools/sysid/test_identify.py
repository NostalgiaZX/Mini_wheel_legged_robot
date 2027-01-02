import tempfile
import unittest
from pathlib import Path

import numpy as np
import torch

from identify import DEFAULT_FIT, DEFAULT_MODEL, Forward, fit, load_frames, split, windows


A, B = [Path(__file__).parent / "examples" / f"sim_{k}.wid3" for k in "AB"]


class IdentificationTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        torch.set_num_threads(2)
        cls.model = Forward(DEFAULT_MODEL)

    def test_capture(self):
        x, a, bad = load_frames(A)
        self.assertEqual(x.shape, (400, 21))
        self.assertEqual(a.shape, (400, 7))
        self.assertFalse(bad.any())
        self.assertTrue((a[:, 4] == 0).all())
        self.assertAlmostEqual(a[0, 0].item(), -11/30, places=5)
        train, val = split([A])
        self.assertEqual((len(train[0]), len(val[0])), (303, 63))
        self.assertTrue(torch.equal(train[0][-1, -1], x[319]))
        self.assertTrue(torch.equal(val[0][0, 0], x[321]))

    def test_slew_log_versions(self):
        with self.assertRaises(ValueError):
            load_frames(A, version=4)
        x, a, _ = load_frames(A)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"test.npz"
            np.savez(path, policy_layout=4, dt_s=.01, time_s=np.arange(400)*.01,
                     obs=x.numpy(), action_applied=a.numpy(), action_raw=np.zeros_like(a.numpy()))
            torch.testing.assert_close(load_frames(path, version=4)[1], a)
            with self.assertRaises(ValueError):
                load_frames(path, version=3)

    def test_invalid_and_gaps(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"test.wid3"
            for data in (A.read_bytes()[:-1], A.read_bytes()[:4] + bytes(4) + A.read_bytes()[8:]):
                path.write_bytes(data)
                with self.assertRaises(ValueError):
                    load_frames(path)
            x, a, bad = load_frames(B)
            tick = np.arange(400)*.01
            tick[200:] += .01
            bad[80] = True
            path = path.with_suffix(".npz")
            np.savez(path, policy_layout=3, dt_s=.01, time_s=tick, obs=x.numpy(),
                     action_raw=a.numpy(), disturbed=bad.numpy())
            self.assertEqual(len(windows(load_frames(path))[0]), 383-34)

    def test_holdout_and_bounds(self):
        train, val = split([A, B])
        report = fit(self.model, train, val, DEFAULT_FIT, 80)
        self.assertLess(report["validation"]["fit"], report["validation"]["midpoint"])
        for item in report["parameters"].values():
            lo, hi = item["bounds"]
            self.assertTrue(lo <= item["candidate"] <= hi)
            self.assertGreater(item["sigma_uncalibrated"], 0)
        self.assertFalse(report["calibrated"])
        self.assertIn("sub_sample_delay", report["parameters"]["wheel_delay_ms"]["flags"])

    def test_reject_bad_fit(self):
        train, val = split([A])
        with self.assertRaises(ValueError):
            fit(self.model, train, val, ["level_kp"])
        with self.assertRaises(ValueError):
            fit(self.model, train, val, DEFAULT_FIT, fixed={"base_mass_kg": 3.0})
        with self.assertRaises(ValueError):
            fit(self.model, (train[0], torch.zeros_like(train[1])), val, DEFAULT_FIT)


if __name__ == "__main__":
    unittest.main()
