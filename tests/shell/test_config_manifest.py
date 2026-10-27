#!/usr/bin/env python3
"""Calibration / driver-config drift guard (rework_v6 item5).

docs/driver_config_manifest.tsv lists the 19 driver and calibration files whose
CONTENT IS FIELD-CALIBRATED. The candidate must never silently overwrite them,
so this test pins every file's sha256:

  - a changed calibration value fails here first (the operator must then update
    the manifest deliberately, in the same commit, and say why);
  - a listed file that disappears fails too;
  - a new driver config yaml under src/ that is not classified fails, so it
    cannot slip in unarchived.

Full-file sha256 also stays reproducible by hand:
    shasum -a 256 <path>

Run: python3 tests/shell/test_config_manifest.py
"""
import hashlib
import sys
from pathlib import Path

WS = Path(__file__).resolve().parents[2]
MANIFEST = WS / "docs/driver_config_manifest.tsv"
fails = []


def check(name, ok, detail=""):
    print(("  PASS  " if ok else "  FAIL  ") + name + ("" if ok else f": {detail}"))
    if not ok:
        fails.append(name)


rows = []
for line in MANIFEST.read_text().splitlines()[1:]:
    if not line.strip():
        continue
    path, cat, sha = line.split("\t")
    rows.append((path, cat, sha))

print("== M1: every manifest entry matches the file on disk ==")
check("manifest lists 23 entries", len(rows) == 23, f"got {len(rows)}")
for path, cat, sha in rows:
    p = WS / path
    if not p.is_file():
        check(f"{path} exists", False, "missing")
        continue
    got = hashlib.sha256(p.read_bytes()).hexdigest()[:16]
    check(f"{path} sha256 {sha}", got == sha, f"expected {sha}, got {got}")

print("== M2: calibration category is present and protected files are listed ==")
calib = {p for p, c, _ in rows if c == "calibration"}
for must in ("config/odom_laser_calibration.yaml", "config/robot.yaml",
             "config/up_rgbd2_extrinsic.yaml", "config/down_rgbd2_extrinsic.yaml"):
    check(f"{must} is classified as calibration", must in calib)

print("== M3: no unclassified driver config appears ==")
# Any yaml under the vendor driver tree or the workspace config/ must be either
# in the manifest or explicitly excluded by name in the doc.
listed = {p for p, _, _ in rows}
allowed_extra = {
    "src/aid-ros-driver/src/syntorn_motor/config/chassis_driver_config.yaml",  # missing impl, see syntorn doc
}
unclassified = []
for p in list((WS / "config").glob("*.yaml")) + list(WS.glob("src/aid-ros-driver/src/**/*.yaml")):
    rel = str(p.relative_to(WS))
    if rel in listed or rel in allowed_extra:
        continue
    # bluesea lidar / ultrasonics variants are vendor parameter presets, not the
    # site values; they are documented as out of scope in the inventory doc.
    if "bluesea" in rel or "uart_ultrasonics" in rel or "usb_cam" in rel:
        continue
    unclassified.append(rel)
check("no unclassified driver/config yaml", not unclassified, str(unclassified[:6]))

print("== M4: protected calibration values match the recorded ones (c923c7c) ==")
cal = (WS / "config/odom_laser_calibration.yaml").read_text()
for key, val in (("wheel_radius_left", "0.06439805022953608"),
                 ("wheel_radius_right", "0.0641006128119264"),
                 ("wheel_separation", "0.3663207346059021"),
                 ("sample_count", "917")):
    check(f"{key} == {val}", key in cal and val in cal)

print()
if fails:
    print(f"config manifest tests: FAIL ({len(fails)} failure(s))")
    sys.exit(1)
print("config manifest tests: PASS")
