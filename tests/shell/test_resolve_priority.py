#!/usr/bin/env python3
"""Isolated test: candidate vs vendor package resolution priority.

Builds throw-away prefixes that mirror the real layout (ament index markers in the
candidate install, share-only trees in vendor_1_0_52) and asserts:

  C1  candidate-first order wins for every safety package               -> OK
  C2  vendor-first order does not silently shadow when vendor has no
      ament index markers (documents WHY the position matters or not)   -> observed
  C3  a safety package exposed by vendor with a marker and absent from
      the candidate install                                             -> BLOCK
  C4  a safety package missing everywhere                                -> BLOCK
  C5  the real vendor layout duplicates the seven packages this
      workspace builds, and carries no ament index markers             -> observed

No ROS is required: scripts/haier_resolve_check.py models the ament_index lookup
(prefix order, first marker wins). The model is stated in that file and repeated
in the evidence; ament_index_python is not installed on the audit host.

Run: tests/shell/test_resolve_priority.py [--vendor-layout PATH]
"""
import argparse
import os
import shutil
import subprocess
import sys
import tempfile

WS = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
CHECKER = os.path.join(WS, 'scripts', 'haier_resolve_check.py')

SAFETY = [
    'robot_bringup',
    'aid_pure_pursuit_shim_controller',
    'opennav_docking',
    'opennav_docking_core',
    'aid_navigation2',
    'zlac8015d_ros2',
    'dm_motor',
    'ros2socketcan_bridge',
]
# Packages vendor_1_0_52 exposes. Verified against
# workbuddy/G2/release/layout/vendor_1_0_52 (share/ and lib/) and against the live
# listing recorded in G1 execution_v5 targets_v5.json.
#   share/ -> 6 packages
#   lib/   -> the same 6 plus python3.10 on the local layout copy
# On the robot the lib layer additionally carries zlac8015d_ros2 and
# ros2socketcan_bridge (see targets_v5.json); the local layout copy does not,
# so those two are recorded as PRODUCTION_ONLY and never asserted here.
VENDOR_SHARE_PACKAGES = [
    'bluesea2',
    'deptrum-ros-driver-aurora930',
    'haier_opt_driver',
    'hair_arm_control',
    'hipnuc_imu',
    'rgbd_calibration',
]
VENDOR_LIB_EXTRA_LOCAL = ['python3.10']
PRODUCTION_ONLY_LIB = ['zlac8015d_ros2', 'ros2socketcan_bridge']

fails = 0


def check(ok, label, detail=''):
    global fails
    if ok:
        print('  PASS  %s%s' % (label, (' :: ' + detail) if detail else ''))
    else:
        print('  FAIL  %s%s' % (label, (' :: ' + detail) if detail else ''))
        fails += 1


def make_prefix(root, packages, with_index=True, with_lib=True):
    for name in packages:
        if with_index:
            marker = os.path.join(root, 'share', 'ament_index', 'resource_index', 'packages', name)
            os.makedirs(os.path.dirname(marker), exist_ok=True)
            open(marker, 'w').close()
        share = os.path.join(root, 'share', name)
        os.makedirs(share, exist_ok=True)
        with open(os.path.join(share, 'package.xml'), 'w') as handle:
            handle.write('<package><name>%s</name></package>\n' % name)
        if with_lib:
            libdir = os.path.join(root, 'lib', name)
            os.makedirs(libdir, exist_ok=True)
            exe = os.path.join(libdir, 'node_%s' % name)
            with open(exe, 'w') as handle:
                handle.write('#!/bin/sh\nexit 0\n')
            os.chmod(exe, 0o755)
    return root


def run_checker(prefixes, candidate, strict=True, packages=None, compare_production=False):
    cmd = [sys.executable, CHECKER, '--prefixes', ':'.join(prefixes), '--json']
    if compare_production:
        cmd += ['--compare-production']
    if candidate:
        cmd += ['--candidate', candidate]
    if packages:
        cmd += ['--packages', ','.join(packages)]
    if strict:
        cmd += ['--strict-safety']
    proc = subprocess.run(cmd, capture_output=True, text=True)
    import json
    try:
        report = json.loads(proc.stdout)
    except Exception:
        report = {'verdict': 'PARSE_ERROR', 'raw': proc.stdout + proc.stderr}
    report['rc'] = proc.returncode
    return report


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--vendor-layout', default=os.environ.get('HAIER_VENDOR_LAYOUT', ''),
                        help='real vendor_1_0_52 tree to audit (optional)')
    args = parser.parse_args()

    sandbox = tempfile.mkdtemp(prefix='haier-resolve-')
    try:
        candidate = make_prefix(os.path.join(sandbox, 'cand', 'install'),
                                SAFETY + VENDOR_SHARE_PACKAGES)
        vendor = make_prefix(os.path.join(sandbox, 'vendor_1_0_52'), VENDOR_SHARE_PACKAGES,
                             with_index=False)
        rrt = make_prefix(os.path.join(sandbox, 'rrt', 'install'), ['yolo_bringup'])
        ros = make_prefix(os.path.join(sandbox, 'opt_ros'), ['rclcpp'])

        print('== C1: candidate first, vendor last (the merged order) ==')
        report = run_checker([candidate, ros, rrt, vendor], candidate)
        check(report['rc'] == 0 and report['verdict'] == 'OK',
              'C1: verdict OK with the merged prefix order', report['verdict'])
        for result in report['results']:
            if result['package'] in SAFETY:
                check(result['winner'] == candidate,
                      'C1: %s resolves to the candidate install' % result['package'],
                      str(result['winner']))

        print('== C2: vendor first (the production order) is not silently fatal ==')
        report = run_checker([vendor, candidate, ros, rrt], candidate, packages=VENDOR_SHARE_PACKAGES)
        vendor_wins = [r['package'] for r in report['results']
                       if r['package'] in SAFETY and r['winner'] == vendor]
        check(not vendor_wins,
              'C2: a marker-less vendor prefix cannot shadow the candidate',
              'vendor wins for: %s' % (vendor_wins or 'none'))
        check(report['verdict'] == 'OK',
              'C2: verdict stays OK, so the risk is in share/lib resolution not the index',
              report['verdict'])
        dupes = sorted(set(report['duplicated_packages']) & set(VENDOR_SHARE_PACKAGES))
        check(set(VENDOR_SHARE_PACKAGES).issubset(set(dupes)),
              'C2: every vendor share package is reported as duplicated',
              'duplicates=%s' % dupes)

        print('== C3: vendor exposes a safety package the candidate lacks ==')
        broken = make_prefix(os.path.join(sandbox, 'cand2', 'install'),
                             [p for p in SAFETY if p != 'robot_bringup'])
        vendor2 = make_prefix(os.path.join(sandbox, 'vendor2'), ['robot_bringup'])
        report = run_checker([broken, ros, vendor2], broken)
        problems = [p['package'] for p in report.get('problems', [])]
        check(report['rc'] != 0 and report['verdict'] == 'BLOCK',
              'C3: safety package resolving to vendor is a BLOCK', report['verdict'])
        check('robot_bringup' in problems,
              'C3: the blocked package is named', str(problems))

        print('== C4: safety package missing everywhere ==')
        missing = make_prefix(os.path.join(sandbox, 'cand3', 'install'),
                              [p for p in SAFETY if p != 'opennav_docking'])
        report = run_checker([missing, ros], missing)
        problems = ['%s:%s' % (p['package'], p['issue']) for p in report.get('problems', [])]
        check(report['verdict'] == 'BLOCK',
              'C4: an unresolvable safety package is a BLOCK', report['verdict'])
        check(any(item.startswith('opennav_docking:') for item in problems),
              'C4: the missing package is named', str(problems))

        print('== C5: the real vendor layout ==')
        if args.vendor_layout and os.path.isdir(args.vendor_layout):
            share_root = os.path.join(args.vendor_layout, 'share')
            present = sorted(os.listdir(share_root)) if os.path.isdir(share_root) else []
            lib_root = os.path.join(args.vendor_layout, 'lib')
            libs = sorted(os.listdir(lib_root)) if os.path.isdir(lib_root) else []
            marker_root = os.path.join(args.vendor_layout, 'share', 'ament_index')
            check(set(present) == set(VENDOR_SHARE_PACKAGES),
                  'C5: real vendor share/ holds exactly the six package trees', str(present))
            check(set(libs) == set(VENDOR_SHARE_PACKAGES) | set(VENDOR_LIB_EXTRA_LOCAL),
                  'C5: real vendor lib/ holds the same six packages plus python3.10', str(libs))
            check(not (set(PRODUCTION_ONLY_LIB) & set(libs)),
                  'C5: the layout copy omits the production-only lib entries',
                  'production-only: %s' % PRODUCTION_ONLY_LIB)
            check(not os.path.exists(marker_root),
                  'C5: real vendor has no share/ament_index, so the index lookup skips it',
                  marker_root)
            report = run_checker([args.vendor_layout, candidate, ros], candidate, packages=VENDOR_SHARE_PACKAGES)
            dupes = sorted(set(report['duplicated_packages']) & set(VENDOR_SHARE_PACKAGES))
            check(len(dupes) >= 6,
                  'C5: real vendor duplicates are detected against a candidate install',
                  'dupes=%s' % dupes)
        else:
            print('  SKIP  C5: no --vendor-layout given')
    finally:
        shutil.rmtree(sandbox, ignore_errors=True)

    # ---- D: production order (vendor FIRST) vs candidate order (vendor LAST) ----
    # The archived production entry does, verbatim:
    #   export AMENT_PREFIX_PATH="${HAIER_WS}/vendor_1_0_52:${AMENT_PREFIX_PATH}"
    # Two cases matter and they give different answers:
    #   D-a  vendor as it actually ships: a link layer WITHOUT
    #        share/ament_index/resource_index -> the index cannot resolve through it,
    #        so ament_index-based lookup is not shadowed at all;
    #   D-b  a vendor that was built by colcon and therefore does carry markers ->
    #        every duplicated package would resolve to v1.0.52.
    print('== D: production (vendor first) vs candidate (vendor last) ==')

    def order_delta(vendor_with_index, label):
        sandbox = tempfile.mkdtemp(prefix='haier-resolve-order-')
        try:
            cand = make_prefix(os.path.join(sandbox, 'ws', 'install'),
                               SAFETY + VENDOR_SHARE_PACKAGES)
            vend = make_prefix(os.path.join(sandbox, 'vendor_1_0_52'),
                               VENDOR_SHARE_PACKAGES, with_index=vendor_with_index)
            ros = make_prefix(os.path.join(sandbox, 'opt', 'ros', 'humble'), [])
            report = run_checker([cand, ros, vend], cand,
                                 packages=VENDOR_SHARE_PACKAGES, compare_production=True)
            comp = report.get('production_order_comparison') or {}
            return cand, vend, comp, (comp.get('packages_whose_implementation_changes') or [])
        finally:
            shutil.rmtree(sandbox, ignore_errors=True)

    # D-a: the real shape (no markers).
    cand, vend, comp, changes = order_delta(False, 'real')
    check(comp.get('production_prefix_order', [None])[0] == vend,
          'D1: the comparison really moves vendor to position 1',
          str(comp.get('production_prefix_order'))[:120])
    check(comp.get('count') == 0,
          'D2: with the real vendor (no share/ament_index) the order changes nothing',
          'count=%s' % comp.get('count'))

    # D-b: a vendor that carries index markers.
    cand, vend, comp, changes = order_delta(True, 'colcon-built')
    by_pkg = {c['package']: c for c in changes}
    check(comp.get('count') == len(VENDOR_SHARE_PACKAGES),
          'D3: a marker-carrying vendor at position 1 would take over all six packages',
          'count=%s' % comp.get('count'))
    check(set(by_pkg) == set(VENDOR_SHARE_PACKAGES),
          'D4: the delta names exactly the six duplicated packages',
          str(sorted(by_pkg)))
    wrong = [n for n, c in by_pkg.items()
             if os.path.realpath(c['production_order_winner']) != os.path.realpath(vend)]
    check(not wrong,
          'D5: under the production order each winner is the vendor prefix',
          'unexpected=%s' % wrong)
    wrong = [n for n, c in by_pkg.items()
             if os.path.realpath(c['candidate_order_winner']) != os.path.realpath(cand)]
    check(not wrong,
          'D6: with vendor last each winner is the workspace prefix',
          'unexpected=%s' % wrong)

    # The real vendor layout is measured again in C5 when --vendor-layout is given;
    # this is the same fact stated where it changes an answer.
    if args.vendor_layout:
        marker = os.path.join(args.vendor_layout, 'share', 'ament_index')
        check(not os.path.exists(marker),
              'D7: the archived real vendor has no ament_index, so D2 is the applicable case',
              marker)
    print()
    if fails == 0:
        print('resolve priority tests: PASS')
        return 0
    print('resolve priority tests: FAIL (%d failure(s))' % fails)
    return 1


if __name__ == '__main__':
    sys.exit(main())
