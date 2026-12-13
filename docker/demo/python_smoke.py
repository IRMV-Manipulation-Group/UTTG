#!/usr/bin/env python3
"""Smoke test of the UTTG Python binding (UTTG_interface_py).

Streams a short ramp of joint targets at 30 Hz through servoToPoint without a
send callback and polls queryCurrentCommand, as in the upstream README Python
example. Passes if the generated command moves from the start configuration
to the final target.

Usage: python3 -u python_smoke.py <config_dir>
"""
import math
import os
import sys
import time

from UTTG_interface_py import ArmServoModeInterface, ServoInterfaceParameters

READY = [0.0, -math.pi / 4, 0.0, -3 * math.pi / 4, 0.0, math.pi / 2, math.pi / 4]


def main():
    cfg = sys.argv[1] if len(sys.argv) > 1 else "."
    servo = ArmServoModeInterface()
    code, msg = servo.init(os.path.join(cfg, "servo.yml"), lambda: list(READY))
    print("[py] init -> %d %s" % (code, msg))
    if code != 0:
        return 1
    params = ServoInterfaceParameters()
    params.servo_rate = 30
    params.desired_rate = 200
    params.considerLimits = True
    servo.setServoParams(params)

    target = [q + 0.2 for q in READY]
    steps = 60
    for k in range(steps + 45):
        s = min(1.0, k / steps)
        servo.servoToPoint([a + s * (b - a) for a, b in zip(READY, target)])
        time.sleep(1.0 / 30)
        if k % 15 == 0:
            cmd = servo.queryCurrentCommand()
            print("[py] t=%.2f s  q1 cmd=%.4f" % (k / 30.0, cmd[0] if cmd else float("nan")))
    cmd = servo.queryCurrentCommand()
    err = max(abs(a - b) for a, b in zip(cmd, target))
    print("[py] final command error vs target: %.2e rad" % err)
    ok = err < 1e-3
    # Stop streaming and let the UTTG watchdog (3 missed periods) end servo
    # mode before the object is destroyed: destroying it while its servo
    # thread still runs aborts with "pure virtual method called".
    time.sleep(0.5)
    del servo
    print("[py] RESULT: %s" % ("PASS" if ok else "FAIL"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
