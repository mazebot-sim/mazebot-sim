"""The real firmware through firmware/sim_api.c."""
import unittest

from mazesim import firmware as fw


def adc_for(channel, cm):
    """The ADC value Sensormodul reads as cm (falling ADC for rising cm)."""
    return next(a for a in range(1023, -1, -1) if fw.linearise(channel, a) >= cm)


NONE = (0, 0, 0, 0, 0)                     # every IR sensor: nothing in range
CORRIDOR = (adc_for(fw.RIGHT, 12), adc_for(fw.LEFT, 12), 0, 0, 0)   # walls 12 cm each side


def calibrate(f, ir=NONE):
    """Power-on: 2 s standing still while Sensormodul measures the gyro's bias."""
    for _ in range(100):
        f.sens_step(ir, 0)
        f.forward()


class TestFirmware(unittest.TestCase):
    def test_linearisation(self):
        self.assertEqual(fw.linearise(fw.LEFT, 240), 10)          # the calibration table
        self.assertEqual(fw.linearise(fw.LEFT, 0), fw.DIST_NONE)
        self.assertEqual(fw.linearise(fw.FRONT_RIGHT, 512), 20)

    def test_telemetry_from_adc(self):
        f = fw.Firmware()
        ir = (adc_for(fw.RIGHT, 15), adc_for(fw.LEFT, 8), 0, 0, adc_for(fw.REAR, 20))
        for _ in range(4):                                         # fill the moving average
            f.sens_step(ir, 0)
        t = f.telemetry()
        self.assertEqual((t.right, t.left, t.rear), (15, 8, 20))
        self.assertEqual(t.front, fw.DIST_NONE)

    def test_gyro_heading_after_calibration(self):
        f = fw.Firmware()
        calibrate(f)
        for _ in range(50):
            f.sens_step(NONE, 320)                                 # 320 raw = 0.1 degree per tick
        self.assertEqual(f.telemetry().heading_ddeg, 50)

    def test_tape(self):
        f = fw.Firmware()
        high, low = 900, 100
        f.sens_step(NONE, 0, [high if i == 7 else low for i in range(11)])
        self.assertEqual(f.telemetry().tape, 20)                   # two detectors right of centre
        f.sens_step(NONE, 0, [high] * 6 + [low] * 5)
        self.assertEqual(f.telemetry().tape, fw.TAPE_GOAL)         # a cross line

    def test_idle_until_start(self):
        f = fw.Firmware()
        calibrate(f, CORRIDOR)
        out = f.step()
        self.assertEqual(out.phase, fw.PHASE_IDLE)
        self.assertEqual((out.left_pwm, out.right_pwm), (0, 0))
        self.assertFalse(out.lifted)
        self.assertEqual(out.fork_us, fw.GRIPPER_LOWERED_US)

    def test_start_drives_forward_in_a_corridor(self):
        f = fw.Firmware()
        calibrate(f, CORRIDOR)
        f.start(speed=90, profile=fw.PROFILE_SAFE)
        out = None
        for ms in range(0, 1000, 5):                               # the boards' own rates
            if ms % 20 == 0:
                f.sens_step(CORRIDOR, 0)
                f.forward()
            if ms % 25 == 0:
                out = f.step()
        self.assertEqual(out.phase, fw.PHASE_SEARCH)
        self.assertEqual((out.left_dir, out.right_dir), (fw.DIR_FORWARD, fw.DIR_FORWARD))
        self.assertGreater(min(out.left_pwm, out.right_pwm), 50)

    def test_route_starts_empty(self):
        f = fw.Firmware()
        f.start()
        self.assertEqual(f.route(), "")

    def test_robots_are_independent(self):
        a, b = fw.Firmware(), fw.Firmware()
        calibrate(a)
        calibrate(b)
        for _ in range(10):
            a.sens_step(NONE, 3200)
        b.sens_step(NONE, 0)
        self.assertEqual(a.telemetry().heading_ddeg, 100)
        self.assertEqual(b.telemetry().heading_ddeg, 0)


if __name__ == "__main__":
    unittest.main()


class TestBuild(unittest.TestCase):
    """make rebuilds the library whenever DEFS change, however close in time
    (make 3.81, macOS's, counts whole seconds)."""

    def test_defs_change_rebuilds_at_once(self):
        import hashlib
        import os
        import shutil
        import subprocess
        import tempfile

        def build(tmp, defs):
            subprocess.run(["make", "-s", "-C", tmp, f"DEFS={defs}"], check=True)
            with open(os.path.join(tmp, os.path.relpath(fw.LIBRARY, fw.FIRMWARE_DIR)), "rb") as f:
                return hashlib.sha256(f.read()).hexdigest()

        with tempfile.TemporaryDirectory() as tmp:
            for part in ("vendor", "patches", "policy", "Makefile", "sim_api.c"):
                src = os.path.join(fw.FIRMWARE_DIR, part)
                (shutil.copytree if os.path.isdir(src) else shutil.copy)(src, os.path.join(tmp, part))
            own = build(tmp, "")
            changed = build(tmp, "-DSM_HEADING_FOLLOW_DIV=32")
            self.assertNotEqual(own, changed)
            self.assertEqual(build(tmp, ""), own)          # straight after: back to its own values
