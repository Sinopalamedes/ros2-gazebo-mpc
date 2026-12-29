#!/usr/bin/env bash
# Finish the frozen list even if normal acceptance fails. No hidden retries.
set -u
cd "$(dirname "$0")/.."
out=reports/speed-envelope-20261026
if test "${1:-}" = --remaining-faults-only; then
  # An earlier fail-fast compatibility run can leave these checks unexecuted.
  # Never retry an existing fault report, nor rerun normal failed scenarios.
  for fault in mpc_pause bridge_pause; do
    if test -d "reports/speed-envelope-20261026-$fault"; then exit 2; fi
    if ROS_DOMAIN_ID=79 VEHICLE_CONTROLLER_CONFIG="$PWD/configs/baseline-envelope.json" \
      bash scripts/with_ros.sh python3 scripts/control_fault_probe.py --case "$fault" \
      --label "speed-envelope-20261026-$fault" --expect-protected-stop \
      > "$out/$fault-console.log" 2>&1; then
      printf '0\n' > "$out/$fault-exit-code.txt"
    else
      printf '%s\n' "$?" > "$out/$fault-exit-code.txt"
    fi
  done
  python3 scripts/check_processes.py > "$out/process-audit.txt"
  python3 scripts/review_speed_envelope.py
  exit $?
fi
if test -e "$out/remaining-validation-started"; then exit 2; fi
touch "$out/remaining-validation-started"
if python3 scripts/accept_desired_speed.py --plan configs/exit-recovery-acceptance.json \
  --settings configs/baseline-envelope.json --label speed-envelope-20261026-recovery --domain 89 \
  > "$out/recovery-console.log" 2>&1; then
  printf '0\n' > "$out/recovery-exit-code.txt"
else
  printf '%s\n' "$?" > "$out/recovery-exit-code.txt"
fi
if bash scripts/finalize_speed_validation.sh speed-envelope-20261026 configs/baseline-envelope.json; then
  printf '0\n' > "$out/compatibility-exit-code.txt"
else
  printf '%s\n' "$?" > "$out/compatibility-exit-code.txt"
fi
python3 scripts/review_speed_envelope.py
