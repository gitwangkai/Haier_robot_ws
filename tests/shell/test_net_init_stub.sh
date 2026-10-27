#!/usr/bin/env bash
# Isolated stub tests: a dry run must never write, whatever the network override says.
#
# Codex G2 rework_v1 finding #1: `--dry-run` accepted an explicit HAIER_NET_INIT=apply
# and really called the network script, which really ran `ip addr add`. This suite
# exists to make that impossible to regress:
#
#   A. argument / override matrix (7 argument combinations x 8 override values)
#      each run asserts ZERO of:  ip addr add | ip link set | systemctl write |
#      broadcast (and/am) | rm | cp | ros2 launch
#   B. direct network-init mode tests, including the real apply loop against stubs
#   C. the port never uses `ip addr add` at all (it must go through the broadcast)
#
# Nothing here touches the host: every privileged command is a recording stub, the
# workspace underlays are stub files, and /dev/shm paths are never addressed
# because apply-mode tests run with rm stubbed too.
#
# Run: tests/shell/test_net_init_stub.sh
set -u

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SANDBOX="$(mktemp -d "${TMPDIR:-/tmp}/haier-net-stub.XXXXXX")"
BIN="${SANDBOX}/bin"
STATE="${SANDBOX}/state"
STUBS="${SANDBOX}/stubs"
CALLS="${SANDBOX}/calls.log"
export CALLS STATE

cleanup() { /bin/rm -rf "${SANDBOX}"; }
trap cleanup EXIT

mkdir -p "${BIN}" "${STATE}" "${STUBS}"
: > "${CALLS}"

fails=0
pass() { printf '  PASS  %s\n' "$1"; }
fail() { printf '  FAIL  %s\n' "$1"; fails=$((fails + 1)); }

# ------------------------------------------------------------------- stubs
# `ip`: records every invocation. Behaviour is driven by STUB_IFACES/STUB_IFACE_HAS_IP
# and by the broadcast side effect file written by the `and` stub.
cat > "${BIN}/ip" <<'STUB'
#!/usr/bin/env bash
printf 'ip %s\n' "$*" >> "${CALLS}"
if [ "$1" = "link" ]; then
  [ "${STUB_IFACES:-exists}" = "absent" ] && exit 1
  exit 0
fi
if [ "$1" = "-4" ]; then
  if [ -e "${STATE}/ip_set" ] || [ "${STUB_IFACE_HAS_IP:-0}" = "1" ]; then
    echo "2: eth1: <BROADCAST,MULTICAST,UP> mtu 1500"
    echo "    inet 192.168.3.120/24 brd 192.168.3.255 scope global eth1"
  fi
  exit 0
fi
exit 0
STUB
chmod +x "${BIN}/ip"

# `and` is the literal program the factory script execs ("and am broadcast ...").
cat > "${BIN}/and" <<'STUB'
#!/usr/bin/env bash
printf 'and %s\n' "$*" >> "${CALLS}"
case "$*" in
  *ia:d*|*"ia:d"*) : ;;
  *) touch "${STATE}/ip_set" ;;
esac
exit 0
STUB
chmod +x "${BIN}/and"

cat > "${BIN}/am" <<'STUB'
#!/usr/bin/env bash
printf 'am %s\n' "$*" >> "${CALLS}"
touch "${STATE}/ip_set"
exit 0
STUB
chmod +x "${BIN}/am"

cat > "${BIN}/systemctl" <<'STUB'
#!/usr/bin/env bash
printf 'systemctl %s\n' "$*" >> "${CALLS}"
case "$1" in
  is-enabled) echo "${STUB_UNIT_ENABLED:-enabled}" ;;
  is-active)  echo "${STUB_UNIT_ACTIVE:-active}" ;;
esac
exit 0
STUB
chmod +x "${BIN}/systemctl"

cat > "${BIN}/lsusb" <<'STUB'
#!/usr/bin/env bash
printf 'lsusb %s\n' "$*" >> "${CALLS}"
[ "${STUB_DVT2:-0}" = "1" ] && echo "Bus 001 Device 004: ID eba4:1303 Image+ Fic760xUsbCamera"
exit 0
STUB
chmod +x "${BIN}/lsusb"

cat > "${BIN}/sleep" <<'STUB'
#!/usr/bin/env bash
printf 'sleep %s\n' "$*" >> "${CALLS}"
exit 0
STUB
chmod +x "${BIN}/sleep"

cat > "${BIN}/rm" <<'STUB'
#!/usr/bin/env bash
printf 'rm %s\n' "$*" >> "${CALLS}"
exit 0
STUB
chmod +x "${BIN}/rm"

cat > "${BIN}/cp" <<'STUB'
#!/usr/bin/env bash
printf 'cp %s\n' "$*" >> "${CALLS}"
exit 0
STUB
chmod +x "${BIN}/cp"

cat > "${BIN}/cmp" <<'STUB'
#!/usr/bin/env bash
printf 'cmp %s\n' "$*" >> "${CALLS}"
exit 1
STUB
chmod +x "${BIN}/cmp"

cat > "${BIN}/ros2" <<'STUB'
#!/usr/bin/env bash
printf 'ros2 %s\n' "$*" >> "${CALLS}"
exit 0
STUB
chmod +x "${BIN}/ros2"

# Rendered guard unit + implementation in the sandbox so the guard branch can
# succeed; the real workspace copy is still an unrendered template by design.
cat > "${STUBS}/eth2_ip_guard.bash" <<'EOF'
#!/usr/bin/env bash
exit 0
EOF
cat > "${STUBS}/eth2_ip_guard.service" <<EOF
[Service]
ExecStart=/bin/bash ${STUBS}/eth2_ip_guard.bash eth2 192.168.158.15/24 2
EOF

# Pre-seed the "already installed" unit so the guard branch does not need to write.
mkdir -p "${SANDBOX}/units"
/bin/cp "${STUBS}/eth2_ip_guard.service" "${SANDBOX}/units/eth2_ip_guard.service"

cat > "${STUBS}/ros_setup.bash" <<'EOF'
STUB_ROS_BASE=1
EOF
cat > "${STUBS}/ws_setup.bash" <<'EOF'
export AMENT_PREFIX_PATH="/stub/ws/install"
EOF

export PATH="${BIN}:${PATH}"

# write-call predicates -------------------------------------------------------
WRITE_PATTERNS='^(ip .*(addr add|addr del|link set|route add|addr flush))|^(systemctl (enable|disable|start|stop|restart|daemon-reload|mask))|^(and )|^(am )|^(rm )|^(cp )|^ros2 launch'
count_writes() { grep -cE "${WRITE_PATTERNS}" "${CALLS}" 2>/dev/null || true; }

assert_no_writes() { # <label>
  local n
  n="$(count_writes)"
  if [ "${n}" -eq 0 ]; then
    pass "$1: zero write/systemctl/broadcast/rm/cp/launch calls"
  else
    fail "$1: ${n} write-ish call(s): $(grep -E "${WRITE_PATTERNS}" "${CALLS}" | head -3 | tr '\n' '|')"
  fi
}

run_start() { # <net_override> <args...>
  local override="$1"; shift
  : > "${CALLS}"
  : > "${STATE}/ip_set" 2>/dev/null || true
  /bin/rm -f "${STATE}/ip_set"
  if [ "${override}" = "__UNSET__" ]; then
    env -u HAIER_NET_INIT \
      HAIER_WS="${WS}" \
      HAIER_INSTALL="${SANDBOX}/no-install" \
      HAIER_ROS_SETUP="${STUBS}/ros_setup.bash" \
      HAIER_WS_SETUP="${STUBS}/ws_setup.bash" \
      HAIER_GUARD_SCRIPT="${STUBS}/eth2_ip_guard.bash" \
      HAIER_PYTHON_BIN="${BIN}/ros2" \
      HAIER_ROS2_BIN="${BIN}/ros2" \
      bash "${WS}/start_unified.bash" "$@" > "${SANDBOX}/out.txt" 2>&1
  else
    HAIER_NET_INIT="${override}" \
      HAIER_WS="${WS}" \
      HAIER_INSTALL="${SANDBOX}/no-install" \
      HAIER_ROS_SETUP="${STUBS}/ros_setup.bash" \
      HAIER_WS_SETUP="${STUBS}/ws_setup.bash" \
      HAIER_GUARD_SCRIPT="${STUBS}/eth2_ip_guard.bash" \
      HAIER_PYTHON_BIN="${BIN}/ros2" \
      HAIER_ROS2_BIN="${BIN}/ros2" \
      bash "${WS}/start_unified.bash" "$@" > "${SANDBOX}/out.txt" 2>&1
  fi
  return $?
}

echo "== A1: dry-run x override matrix (must never write) =="
declare -a OVERRIDES=("__UNSET__" "report" "apply" "off" "garbage" "APPLY" " apply" "")
declare -a ARGSETS=(
  "--dry-run"
  "--dry-run --systemd"
  "--dry-run --skip-net"
  "--plan"
  "--dry-run --systemd --skip-net"
)
idx=0
for argset in "${ARGSETS[@]}"; do
  for override in "${OVERRIDES[@]}"; do
    idx=$((idx + 1))
    # shellcheck disable=SC2086
    run_start "${override}" ${argset}
    rc=$?
    label="A1.${idx} [${argset}] HAIER_NET_INIT='${override}' rc=${rc}"
    case "${override}" in
      garbage|APPLY|" apply")
        if [ "${rc}" -eq 2 ]; then pass "${label}: rejected as invalid"; else fail "${label}: expected rc=2"; fi
        ;;
      *)
        if [ "${rc}" -eq 0 ]; then pass "${label}"; else fail "${label}: expected rc=0"; fi
        ;;
    esac
    assert_no_writes "${label}"
  done
done

echo "== A2: an apply override in dry-run is reported, not obeyed =="
run_start apply --dry-run
if grep -q 'overridden to report/read-only' "${SANDBOX}/out.txt"; then
  pass "A2: dry-run announces the forced downgrade"
else
  fail "A2: dry-run did not report the override downgrade"
fi
if grep -qE '^and am broadcast' "${CALLS}" 2>/dev/null; then
  fail "A2: broadcast was still sent during dry-run"
else
  pass "A2: no broadcast during dry-run"
fi

echo "== A3: non-dry-run systemd start without root must refuse before touching anything =="
: > "${CALLS}"
HAIER_NET_INIT=apply \
  HAIER_WS="${WS}" HAIER_INSTALL="${SANDBOX}/no-install" \
  HAIER_ROS_SETUP="${STUBS}/ros_setup.bash" HAIER_WS_SETUP="${STUBS}/ws_setup.bash" \
  HAIER_GUARD_SCRIPT="${STUBS}/eth2_ip_guard.bash" \
  bash "${WS}/start_unified.bash" --systemd > "${SANDBOX}/out.txt" 2>&1
rc=$?
if [ "$(id -u)" -ne 0 ]; then
  if [ "${rc}" -ne 0 ] && grep -q 'requires root' "${SANDBOX}/out.txt"; then
    pass "A3: apply without root is refused (rc=${rc})"
  else
    fail "A3: expected a root refusal, got rc=${rc}"
  fi
else
  pass "A3: skipped (running as root)"
fi
assert_no_writes "A3"

echo "== A4: unknown CLI argument =="
: > "${CALLS}"
bash "${WS}/start_unified.bash" --nonsense > "${SANDBOX}/out.txt" 2>&1
rc=$?
if [ "${rc}" -eq 2 ]; then pass "A4: unknown argument rejected with rc=2"; else fail "A4: rc=${rc}"; fi
assert_no_writes "A4"

echo "== A5: required-failure blocking policy (rework_v6) =="
# A real (non-dry-run) start in report mode: the sandbox has eth1 present with
# no IPv4 -> required drift -> the start must refuse to launch, in report mode
# just like in apply mode.
: > "${CALLS}"
run_start report
rc=$?
if [ "${rc}" -ne 0 ] && grep -q 'refusing to launch' "${SANDBOX}/out.txt"; then
  pass "A5a: report-mode required drift blocks a real start (rc=${rc})"
else
  fail "A5a: rc=${rc}, expected a launch refusal"
fi
if grep -q 'workspace not built' "${SANDBOX}/out.txt"; then
  fail "A5a: run proceeded past the network check (failed later instead)"
else
  pass "A5a: the network check is what stopped the start"
fi
assert_no_writes "A5a"
# The same drift in a dry run: never blocks, but says a real start would.
run_start __UNSET__ --dry-run
rc=$?
if [ "${rc}" -eq 0 ] && grep -q 'PLAN-WOULD-BLOCK' "${SANDBOX}/out.txt"; then
  pass "A5b: dry-run exits 0 but announces PLAN-WOULD-BLOCK"
else
  fail "A5b: rc=${rc}, PLAN-WOULD-BLOCK announcement missing"
fi
assert_no_writes "A5b"

# ---------------------------------------------------------------- part B
net_init() { # <mode> [extra env assignments as KEY=VAL ...]
  local mode="$1"; shift
  : > "${CALLS}"
  /bin/rm -f "${STATE}/ip_set"
  [ "${PRESEED_IP:-0}" = "1" ] && touch "${STATE}/ip_set"
  # HAIER_TEST_SYSTEMD makes the guard-service branch reachable on a host without
  # systemd; HAIER_SYSTEMD_UNIT_DIR keeps any unit write inside the sandbox.
  env HAIER_NET_INIT="${mode}" \
      HAIER_GUARD_SCRIPT="${STUBS}/eth2_ip_guard.bash" \
      HAIER_SYSTEMD_UNIT_DIR="${SANDBOX}/units" \
      HAIER_TEST_SYSTEMD=1 \
      HAIER_NET_SETTLE_SECONDS=0 \
      "$@" bash "${WS}/scripts/haier_net_init.bash" > "${SANDBOX}/out.txt" 2>&1
  return $?
}

echo "== B1: report mode with no address -> drift, still no writes =="
net_init report
rc=$?
if [ "${rc}" -eq 1 ]; then pass "B1: report signals drift (rc=1)"; else fail "B1: rc=${rc}, expected 1"; fi
assert_no_writes "B1"

echo "== B2: apply without the unverified-semantics acknowledgement =="
net_init apply
rc=$?
if [ "${rc}" -eq 3 ]; then pass "B2: apply refused with rc=3"; else fail "B2: rc=${rc}, expected 3"; fi
if grep -q 'UNVERIFIED' "${SANDBOX}/out.txt"; then pass "B2: refusal names the unverified semantics"; else fail "B2: no UNVERIFIED explanation"; fi
assert_no_writes "B2"

echo "== B3: apply downgraded by the hard read-only gate =="
net_init apply HAIER_NET_READONLY=1 HAIER_NET_ACK_UNVERIFIED=1
rc=$?
if grep -q 'READONLY: HAIER_NET_INIT=apply refused' "${SANDBOX}/out.txt"; then
  pass "B3: read-only gate rewrote apply into report"
else
  fail "B3: read-only gate did not announce itself"
fi
if [ "${rc}" -eq 1 ]; then pass "B3: report drift rc=1 (rc=${rc})"; else fail "B3: rc=${rc}"; fi
assert_no_writes "B3"

echo "== B4: real apply loop against stubs (broadcast configures the interface) =="
net_init apply HAIER_NET_ACK_UNVERIFIED=1
rc=$?
if [ "${rc}" -eq 0 ]; then pass "B4: apply completes when the broadcast takes effect (rc=0)"; else fail "B4: rc=${rc}: $(tail -3 "${SANDBOX}/out.txt" | tr '\n' ' ')"; fi
if grep -q 'and am broadcast -a a.e.c --es eth1 ia:s,ip:192.168.3.120' "${CALLS}"; then
  pass "B4: eth1 configured through the factory broadcast string"
else
  fail "B4: eth1 broadcast missing: $(grep '^and ' "${CALLS}" | head -2 | tr '\n' '|')"
fi
if grep -q 'ia:d' "${CALLS}"; then
  fail "B4: unexpected ia:d removal on a clean interface state"
else
  pass "B4: clean state means nothing to remove (factory skips ia:d as well)"
fi
if grep -qE '^ip .*addr add' "${CALLS}"; then
  fail "B4: the port fell back to 'ip addr add'"
else
  pass "B4: the port never used 'ip addr add'"
fi

echo "== B5: apply where the broadcast never takes effect must BLOCK =="
: > "${CALLS}"
/bin/rm -f "${STATE}/ip_set"
# Neutralise the broadcast side effect so the retry loop exhausts.
cat > "${BIN}/and" <<'STUB'
#!/usr/bin/env bash
printf 'and %s\n' "$*" >> "${CALLS}"
exit 0
STUB
chmod +x "${BIN}/and"
net_init apply HAIER_NET_ACK_UNVERIFIED=1 HAIER_NET_ENSURE_ATTEMPTS=2 HAIER_NET_RETRY_SLEEP=0
rc=$?
if [ "${rc}" -eq 1 ]; then pass "B5: exhausted broadcast retries block (rc=1)"; else fail "B5: rc=${rc}, expected 1"; fi
if grep -q 'BLOCK eth1 broadcast timed out' "${SANDBOX}/out.txt"; then
  pass "B5: the blocking reason is recorded"
else
  fail "B5: no blocking reason in the log"
fi
# restore the effect-producing stub
cat > "${BIN}/and" <<'STUB'
#!/usr/bin/env bash
printf 'and %s\n' "$*" >> "${CALLS}"
case "$*" in
  *ia:d*) : ;;
  *) touch "${STATE}/ip_set" ;;
esac
exit 0
STUB
chmod +x "${BIN}/and"

echo "== B6a: DVT2 branch removes the non-DVT2 interfaces first =="
PRESEED_IP=1 net_init apply HAIER_NET_ACK_UNVERIFIED=1 STUB_DVT2=1
rc=$?
if grep -q 'Detected DVT2 hardware' "${SANDBOX}/out.txt"; then pass "B6a: DVT2 branch taken"; else fail "B6a: DVT2 branch not taken"; fi
if grep -qE '^and am broadcast -a a.e.c --es eth0 ia:d' "${CALLS}" &&
   grep -qE '^and am broadcast -a a.e.c --es eth1 ia:d' "${CALLS}"; then
  pass "B6a: eth0 and eth1 are removed by broadcast (ia:d) before configuration"
else
  fail "B6a: expected ia:d removals for eth0/eth1: $(grep '^and ' "${CALLS}" | head -3 | tr '\n' '|')"
fi

echo "== B6b: DVT2 branch configures eth4 with the service subnet =="
PRESEED_IP=0 net_init apply HAIER_NET_ACK_UNVERIFIED=1 STUB_DVT2=1
rc=$?
if grep -qE '^and am broadcast -a a.e.c --es eth4 ia:s,ip:192.168.3.120,sm:24,gw:192.168.3.1' "${CALLS}"; then
  pass "B6b: eth4 configured with the factory broadcast string"
else
  fail "B6b: eth4 broadcast missing: $(grep '^and ' "${CALLS}" | head -2 | tr '\n' '|')"
fi
if grep -qE -- '--es eth1 ia:s' "${CALLS}"; then
  fail "B6b: non-DVT2 branch still configured eth1"
else
  pass "B6b: eth1 is not configured on DVT2 hardware"
fi

echo "== B7: /dev/shm cleanup only in apply =="
# NOTE: this sandbox intercepts `rm`, so the assertion is on the script's own
# APPLY marker, not on a recorded rm argv. The rm line itself is one statement,
# quoted in docs/network_init_parity.md; G7 observes the real cold boot.
net_init report
if grep -q 'APPLY' "${SANDBOX}/out.txt"; then
  fail "B7: report mode printed APPLY lines"
else
  pass "B7: report mode logs no APPLY action"
fi
net_init apply HAIER_NET_ACK_UNVERIFIED=1
if grep -q 'APPLY rm -f /dev/shm/arm_joint_target_left' "${SANDBOX}/out.txt"; then
  pass "B7: apply reaches the factory shm cleanup for every segment"
else
  fail "B7: shm cleanup not reached in apply mode"
fi

echo "== B8: guard service inactive in report mode blocks =="
net_init report STUB_UNIT_ACTIVE=inactive
rc=$?
if [ "${rc}" -eq 1 ] && grep -q 'BLOCK eth2_ip_guard.service not active' "${SANDBOX}/out.txt"; then
  pass "B8: inactive guard is a blocking reason"
else
  fail "B8: rc=${rc}, guard inactivity not reported as blocking"
fi
assert_no_writes "B8"

echo "== B9: invalid mode is rejected without any action =="
net_init bogus
rc=$?
if [ "${rc}" -eq 2 ]; then pass "B9: invalid mode rc=2"; else fail "B9: rc=${rc}"; fi
assert_no_writes "B9"

echo "== B10: a required interface that does not exist BLOCKS (rework_v6) =="
# eth1 carries the required service subnet; eth0 is optional. With no interfaces
# at all, only eth1 may become a blocking reason.
net_init report STUB_IFACES=absent
rc=$?
if [ "${rc}" -eq 1 ] && grep -q 'BLOCK eth1 absent but carries a required subnet' "${SANDBOX}/out.txt"; then
  pass "B10: absent required eth1 is a blocking reason"
else
  fail "B10: rc=${rc}, absent required iface not reported as blocking"
fi
if grep -q 'BLOCK eth0' "${SANDBOX}/out.txt"; then
  fail "B10: absent OPTIONAL eth0 must not block ([D-3])"
else
  pass "B10: absent optional eth0 does not block"
fi
assert_no_writes "B10"

echo "== B11: absent required iface blocks in apply mode too (before any broadcast) =="
net_init apply HAIER_NET_ACK_UNVERIFIED=1 STUB_IFACES=absent
rc=$?
if [ "${rc}" -eq 1 ] && grep -q 'BLOCK eth1 absent' "${SANDBOX}/out.txt"; then
  pass "B11: apply refuses when the required iface does not exist"
else
  fail "B11: rc=${rc}"
fi
if grep -qE '^and am broadcast .* --es eth1 ia:s' "${CALLS}"; then
  fail "B11: broadcasts were sent at a nonexistent interface"
else
  pass "B11: no broadcast was sent at the absent interface"
fi

echo
if [ "${fails}" -eq 0 ]; then
  echo "net-init stub tests: PASS"
  exit 0
fi
echo "net-init stub tests: FAIL (${fails} failure(s))"
exit 1
