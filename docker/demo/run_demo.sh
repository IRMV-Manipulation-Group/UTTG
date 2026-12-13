#!/usr/bin/env bash
# UTTG replication demo: C++ teleoperation stream test + Python binding smoke test.
# Prints "[demo] RESULT: PASS|FAIL" at the end.
set -u
CFG_DIR="${UTTG_CONFIG_DIR:-/opt/UTTG/docker/config}"
DEMO_BIN="${UTTG_DEMO_BIN:-/opt/uttg_demo/uttg_teleop_demo}"
NOISE="${UTTG_DEMO_NOISE:-0.001}"

echo "[demo] UTTG teleoperation demo (config: ${CFG_DIR})"
timeout 120 "${DEMO_BIN}" "${CFG_DIR}" "${NOISE}"
cpp_rc=$?

echo "[demo] Python binding smoke test"
timeout 60 python3 -u /opt/UTTG/docker/demo/python_smoke.py "${CFG_DIR}"
py_rc=$?

echo "[demo] cpp_demo_rc=${cpp_rc} python_smoke_rc=${py_rc}"
if [ "${cpp_rc}" -eq 0 ] && [ "${py_rc}" -eq 0 ]; then
  echo "[demo] RESULT: PASS"
  exit 0
fi
echo "[demo] RESULT: FAIL"
exit 1
