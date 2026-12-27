#!/usr/bin/env python3
"""Unit tests for CmdVelArbiter (stdlib unittest, no ROS/pytest dependency)."""

import math
from pathlib import Path
import sys
import unittest

WS = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(WS / "src/aid_robot_py"))

from aid_robot_py.cmd_vel_arbiter import CmdVelArbiter  # noqa: E402


class TestCmdVelArbiter(unittest.TestCase):
    def test_priority_order_strict_descending(self):
        arb = CmdVelArbiter(require_chassis_stop_clear=False)
        sources = ["nav", "follow_pid", "reloc", "dock", "diag", "handle_op", "remote_ctrl"]
        t = 10.0
        for idx, src in enumerate(sources):
            self.assertTrue(arb.update_command(src, 0.05 * (idx + 1), 0.0, t))
            res = arb.step(t)
            self.assertEqual(res.active_source, src)
            t += 0.05

    def test_remote_ctrl_cap_accel_ramp_and_silence_ramp_down(self):
        arb = CmdVelArbiter(require_chassis_stop_clear=False)
        t = 1.0
        # Request exceeds remote caps (0.30 m/s, 0.50 rad/s)
        arb.update_command("remote_ctrl", 0.80, -1.20, t)

        # First tick at dt=0.05 s: accel caps are 0.50*0.05=0.025 m/s and 1.00*0.05=0.05 rad/s
        r1 = arb.step(t)
        self.assertEqual(r1.active_source, "remote_ctrl")
        self.assertAlmostEqual(r1.arbiter_out[0], 0.025, places=6)
        self.assertAlmostEqual(r1.arbiter_out[1], -0.05, places=6)

        # Ramp up to steady capped velocity (12 steps * 0.025 = 0.30 m/s)
        last = r1
        for k in range(1, 15):
            t_k = 1.0 + k * 0.05
            if k % 5 == 0:
                arb.update_command("remote_ctrl", 0.80, -1.20, t_k)
            last = arb.step(t_k)
        self.assertAlmostEqual(last.arbiter_out[0], 0.30, places=6)
        self.assertAlmostEqual(last.arbiter_out[1], -0.50, places=6)

        # Lower channel preserves Nav2 0.50 m/s ceiling when remote_ctrl is inactive
        arb_nav = CmdVelArbiter(require_chassis_stop_clear=False)
        arb_nav.update_command("nav", 0.50, 0.80, 2.0)
        arb_nav.update_monitored(0.50, 0.80, 2.0)
        r_nav = arb_nav.step(2.0)
        self.assertEqual(r_nav.active_source, "nav")
        self.assertAlmostEqual(r_nav.arbiter_out[0], 0.50, places=6)
        self.assertAlmostEqual(r_nav.safe_cmd[0], 0.50, places=6)

        # Silence on remote_ctrl (> 0.5s channel timeout) ramps down to zero cleanly before idle
        last_rx = 1.0 + 10 * 0.05  # 1.50 s
        # At 2.05 s (> 1.50 + 0.50 = 2.00 s), channel expired -> enters ramp-down
        r_down = arb.step(2.05)
        self.assertEqual(r_down.active_source, "remote_ctrl")
        self.assertLess(r_down.arbiter_out[0], 0.30)
        self.assertGreater(r_down.arbiter_out[0], 0.0)

        # Continue stepping until remote_ctrl finishes ramping down and yields to idle with zero flush
        saw_idle_flush = False
        for step_idx in range(1, 25):
            r = arb.step(2.05 + step_idx * 0.05)
            if r.active_source == "idle" and r.source_changed:
                self.assertEqual(r.arbiter_out, (0.0, 0.0))
                self.assertEqual(r.safe_cmd, (0.0, 0.0))
                saw_idle_flush = True
                break
        self.assertTrue(saw_idle_flush)

    def test_zero_flush_on_every_owner_transition(self):
        arb = CmdVelArbiter(require_chassis_stop_clear=False)
        arb.update_command("nav", 0.40, 0.0, 1.0)
        arb.update_monitored(0.40, 0.0, 1.0)
        r1 = arb.step(1.0)
        self.assertEqual(r1.active_source, "nav")
        self.assertEqual(r1.safe_cmd, (0.40, 0.0))

        # Preempt nav with dock -> transition tick MUST emit (0.0, 0.0)
        arb.update_command("dock", -0.10, 0.0, 1.1)
        arb.update_monitored(-0.10, 0.0, 1.1)
        r2 = arb.step(1.1)
        self.assertEqual(r2.active_source, "dock")
        self.assertTrue(r2.source_changed)
        self.assertEqual(r2.arbiter_out, (0.0, 0.0))
        self.assertEqual(r2.safe_cmd, (0.0, 0.0))

        # Next tick forwards dock command
        r3 = arb.step(1.15)
        self.assertEqual(r3.arbiter_out, (-0.10, 0.0))

        # Expire dock while nav is refreshed -> transition tick MUST emit (0.0, 0.0)
        arb.update_command("nav", 0.35, 0.1, 1.65)
        r4 = arb.step(1.70)
        self.assertEqual(r4.active_source, "nav")
        self.assertTrue(r4.source_changed)
        self.assertEqual(r4.arbiter_out, (0.0, 0.0))
        self.assertEqual(r4.safe_cmd, (0.0, 0.0))

    def test_nonfinite_rejection(self):
        arb = CmdVelArbiter(require_chassis_stop_clear=False)
        self.assertFalse(arb.update_command("nav", math.nan, 0.0, 1.0))
        self.assertFalse(arb.update_command("nav", 0.2, math.inf, 1.0))
        self.assertFalse(arb.update_monitored(-math.inf, 0.0, 1.0))

        # If an active source receives NaN, it clears to zero instead of replaying stale velocity
        arb.update_command("dock", -0.10, 0.0, 2.0)
        arb.update_monitored(-0.10, 0.0, 2.0)
        self.assertEqual(arb.step(2.0).arbiter_out, (-0.10, 0.0))
        self.assertFalse(arb.update_command("dock", float("nan"), 0.0, 2.05))
        r = arb.step(2.05)
        self.assertEqual(r.arbiter_out, (0.0, 0.0))

    def test_terminal_dock_passthrough_and_gates(self):
        arb = CmdVelArbiter(require_chassis_stop_clear=True)
        # Default /chassis_stop is -1 (unknown) -> terminal passthrough AND safe_cmd blocked
        arb.update_command("dock", -0.12, 0.20, 1.0)
        arb.update_docking_terminal_mode(True, 1.0)
        r_unknown = arb.step(1.0)
        self.assertFalse(r_unknown.terminal_dock_active)
        self.assertEqual(r_unknown.safe_cmd, (0.0, 0.0))

        # Explicit /chassis_stop == 0 unlocks terminal passthrough and zeros arbiter_out
        arb.update_chassis_stop(0)
        r_ok = arb.step(1.05)
        self.assertTrue(r_ok.terminal_dock_active)
        self.assertEqual(r_ok.arbiter_out, (0.0, 0.0))
        self.assertEqual(r_ok.safe_cmd, (-0.12, 0.20))

        # Non-zero /chassis_stop blocks terminal passthrough immediately
        arb.update_chassis_stop(1)
        r_estop = arb.step(1.10)
        self.assertFalse(r_estop.terminal_dock_active)
        self.assertEqual(r_estop.safe_cmd, (0.0, 0.0))
        arb.update_chassis_stop(0)

        # Exceeding terminal bounds (|vx| > 0.145 or |wz| > 0.36) blocks passthrough
        arb.update_command("dock", -0.20, 0.0, 1.15)
        r_fast = arb.step(1.15)
        self.assertFalse(r_fast.terminal_dock_active)
        self.assertAlmostEqual(r_fast.arbiter_out[0], -0.20, places=6)

        # Back within bounds, then stale terminal_mode TTL (> 0.5 s) blocks passthrough
        arb.update_command("dock", -0.10, 0.10, 1.55)
        r_stale = arb.step(1.55)  # terminal stamp was 1.0 -> age 0.55 > 0.50
        self.assertFalse(r_stale.terminal_dock_active)

        # Refresh terminal mode, then higher priority handle_op preempts dock
        arb.update_docking_terminal_mode(True, 1.60)
        arb.update_command("handle_op", 0.10, 0.0, 1.60)
        r_preempt = arb.step(1.60)
        self.assertEqual(r_preempt.active_source, "handle_op")
        self.assertFalse(r_preempt.terminal_dock_active)
        self.assertEqual(r_preempt.safe_cmd, (0.0, 0.0))

    def test_idle_zero_hold_followed_by_silence(self):
        arb = CmdVelArbiter(idle_zero_duration_s=0.5, require_chassis_stop_clear=False)
        arb.update_command("nav", 0.25, 0.0, 1.0)
        arb.update_monitored(0.25, 0.0, 1.0)
        arb.step(1.0)

        # Expire nav at 1.55 -> transition to idle, publishes zero for 0.5 s [1.55, 2.05)
        r_flush = arb.step(1.55)
        self.assertEqual(r_flush.active_source, "idle")
        self.assertTrue(r_flush.publish_safe)
        self.assertEqual(r_flush.safe_cmd, (0.0, 0.0))

        r_hold = arb.step(1.90)
        self.assertTrue(r_hold.publish_safe)
        self.assertTrue(r_hold.publish_arbiter_out)
        self.assertEqual(r_hold.safe_cmd, (0.0, 0.0))

        # After 0.5 s zero hold -> silence (allows chassis park_hold / >1.0s zero-hold)
        r_silent = arb.step(2.06)
        self.assertFalse(r_silent.publish_arbiter_out)
        self.assertFalse(r_silent.publish_safe)


if __name__ == "__main__":
    unittest.main()
