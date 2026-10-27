#!/usr/bin/env python3
"""Broadcast-transport parity: the port must invoke the factory byte-for-byte.

The cold-boot network write path is the Android broadcast
    and am broadcast -a a.e.c --es <iface> "<raw>"
The port may restructure *when* and *whether* it sends, but every string it
would send must be extractable from, and identical to, the factory script
(src/robot_bringup/script/ros2_robot_start.bash). This test parses BOTH files
so that a change on either side silently diverging fails here.

It also proves the negative half of "不得假设 ip 命令等价", scoped precisely:
  - the BROADCAST-path functions (ensure/remove_iface_via_raw_broadcast) in
    BOTH scripts contain no `ip addr add` / `ip link set`;
  - the factory's `ip addr add` helper (ensure_iface_ip) is dead code — zero
    call sites in the cold-boot chain (eth2's guard script is a separate,
    factory-unchanged systemd path and legitimately uses `ip addr add`);
  - both scripts READ interface state with `ip -4 addr show` / `ip link show`
    (reads only — identical to the factory, not an assumption).

Run: python3 tests/shell/test_broadcast_parity.py
"""
import re
import sys
from pathlib import Path

WS = Path(__file__).resolve().parents[2]
FACTORY = WS / "src/robot_bringup/script/ros2_robot_start.bash"
PORT = WS / "scripts/haier_net_init.bash"

fails = []


def check(name, ok, detail=""):
    print(("  PASS  " if ok else "  FAIL  ") + name + ("" if ok else f": {detail}"))
    if not ok:
        fails.append(name)


def parse_factory(text):
    """iface -> raw string for every ensure call in the factory script."""
    out = {}
    rx = re.compile(
        r'ensure_iface_via_raw_broadcast\s+"(eth\d)"\s+"([^"]+)"'
    )
    for m in rx.finditer(text):
        out[m.group(1)] = m.group(2)
    return out


def parse_port(text):
    """iface -> raw string for every ensure call in the port (2-line form)."""
    out = {}
    rx = re.compile(
        r'ensure_iface_via_raw_broadcast\s+"(eth\d)"\s*\\\n\s*"([^"]+)"\s+(required|optional)'
    )
    for m in rx.finditer(text):
        out[m.group(1)] = m.group(2)
    return out


factory = FACTORY.read_text()
port = PORT.read_text()

print("== C1: broadcast strings identical, factory vs port ==")
f_map = parse_factory(factory)
p_map = parse_port(port)
check("factory declares 4 ensure calls", len(f_map) == 4, str(sorted(f_map)))
check("port declares 4 ensure calls", len(p_map) == 4, str(sorted(p_map)))
check("same interface set", set(f_map) == set(p_map),
      f"factory={sorted(f_map)} port={sorted(p_map)}")
for iface in sorted(set(f_map) & set(p_map)):
    check(f"{iface} broadcast string byte-identical", f_map[iface] == p_map[iface],
          f"factory={f_map[iface]!r} port={p_map[iface]!r}")

print("== C2: the broadcast invocation template is verbatim ==")
# Factory: and am broadcast -a a.e.c --es "${iface}" "${raw_string}"
check("factory template present",
      'and am broadcast -a a.e.c --es "${iface}" "${raw_string}"' in factory)
# Port: the prefix is parameterised but the default is the literal `and`, and
# the action/type/key layout is byte-identical.
check("port action string present", '-a a.e.c --es "$1" "$2"' in port)
check("port default prefix is the literal 'and'",
      'BROADCAST_PREFIX="${HAIER_NET_BROADCAST_PREFIX-and}"' in port)

print("== C3: the broadcast write path uses no ip mutation; the dead factory helper stays dead ==")
WRITE_RX = re.compile(r"ip (addr add|addr del|link set|addr flush|route add)")
port_code = "\n".join(ln.split("#", 1)[0] for ln in port.splitlines())


def func_body(text, name):
    """Extract a shell function body by brace matching from its definition."""
    m = re.search(rf"^{name}\(\) \{{", text, re.M)
    if not m:
        return None
    depth, i = 1, m.end()
    while depth and i < len(text):
        if text[i] == "{":
            depth += 1
        elif text[i] == "}":
            depth -= 1
        i += 1
    return text[m.start():i]


for fname, ftext in (("factory", factory), ("port", port)):
    for fn in ("ensure_iface_via_raw_broadcast", "remove_iface_via_raw_broadcast"):
        body = func_body(ftext, fn)
        check(f"{fname}:{fn} contains no ip mutation",
              body is not None and not WRITE_RX.search(body),
              str(WRITE_RX.findall(body or "")))
# The factory also defines ensure_iface_ip() with ip addr add — DEAD in the
# cold-boot chain (zero call sites in the factory script). If someone wires it
# back in, this test must fail.
check("factory defines ensure_iface_ip",
      re.search(r"^ensure_iface_ip\(\) \{", factory, re.M) is not None)
check("factory ensure_iface_ip has zero call sites",
      len(re.findall(r"(?<![_\w])ensure_iface_ip(?![\w(])", factory)) == 0,
      "unexpected call site(s) found")
# Scope note: src/robot_bringup/script/eth2_ip_guard.bash legitimately uses
# `ip addr add` for eth2 (192.168.158.15/24) and the factory cold boot relies
# on it via the systemd unit — that path is installed unchanged, not ported.

print("== C4: both scripts read state the same way (no assumed equivalence) ==")
for name, txt in (("factory", factory), ("port", port_code)):
    check(f"{name} reads with 'ip -4 addr show'", "ip -4 addr show" in txt)
    check(f"{name} reads with 'ip link show'", "ip link show" in txt)
# The factory mentions ifconfig only in a comment (L210); no live ifconfig call.
factory_code = "\n".join(ln.split("#", 1)[0] for ln in factory.splitlines())
check("factory has no live ifconfig call", "ifconfig" not in factory_code)

print("== C5: retry budgets identical ==")
check("factory ensure budget 15", re.search(r'local timeout_s="\$\{3:-15\}"', factory) is not None)
check("port ensure budget default 15", 'HAIER_NET_ENSURE_ATTEMPTS:-15' in port)
check("factory remove budget 10", re.search(r'local timeout_s="\$\{2:-10\}"', factory) is not None)
check("port remove budget default 10", 'HAIER_NET_REMOVE_ATTEMPTS:-10' in port)
check("both sleep 3 between attempts", 'sleep 3' in factory and 'RETRY_SLEEP:-3' in port)

print()
if fails:
    print(f"broadcast parity tests: FAIL ({len(fails)} failure(s))")
    sys.exit(1)
print("broadcast parity tests: PASS")
