#!/usr/bin/env python3
"""Package resolution audit for the merged Haier workspace.

Why this exists
---------------
The merged layout keeps `vendor_1_0_52/` as an external underlay. That directory
duplicates six package *share* trees and seven package *lib* trees:

    bluesea2, deptrum-ros-driver-aurora930, haier_opt_driver, hair_arm_control,
    hipnuc_imu, rgbd_calibration, zlac8015d_ros2

Every one of those is also built from source in this workspace. Position on
AMENT_PREFIX_PATH therefore decides which copy runs. This tool makes that
decision explicit and executable instead of leaving it to a comment.

What it models
--------------
ament_index resolution, as used by `get_package_share_directory` and `ros2 run`:
iterate the prefixes of AMENT_PREFIX_PATH **in order** and take the first one
that contains

    <prefix>/share/ament_index/resource_index/packages/<package>

`ament_index_python` is not installed on the audit host (no ROS on macOS), so this
is a *model* of that lookup, not a call into the real library. The model is
stated here on purpose; real-library confirmation is a G3/G4 item.

Two extra signals are reported because they change real behaviour even when the
index marker is absent:

  share_only  <prefix>/share/<pkg>/package.xml exists but no index marker
  libentry    <prefix>/lib/<pkg>/ contains executables

Exit codes
  0  every safety package resolves to the candidate install (or was not present
     anywhere and is therefore not shadowed)
  1  a safety package resolves outside the candidate install -> BLOCK
  2  usage error
"""
import argparse
import json
import os
import sys

# Packages whose shadowing would change a safety decision. Keep this list short
# and justified: E-stop policy, docking, navigation, chassis/CAN, bringup.
SAFETY_PACKAGES = [
    'robot_bringup',
    'aid_pure_pursuit_shim_controller',
    'opennav_docking',
    'opennav_docking_core',
    'aid_navigation2',
    'zlac8015d_ros2',
    'dm_motor',
    'ros2socketcan_bridge',
]

MARKER_DIR = os.path.join('share', 'ament_index', 'resource_index', 'packages')


def index_marker(prefix, package):
    return os.path.isfile(os.path.join(prefix, MARKER_DIR, package))


def share_dir(prefix, package):
    path = os.path.join(prefix, 'share', package)
    return path if os.path.isdir(path) else None


def lib_entry(prefix, package):
    path = os.path.join(prefix, 'lib', package)
    if not os.path.isdir(path):
        return False
    for name in os.listdir(path):
        full = os.path.join(path, name)
        if os.path.isfile(full) and os.access(full, os.X_OK):
            return True
    return False


def resolve(package, prefixes):
    """Return the ordered list of prefixes that expose this package, plus a verdict."""
    hits = []
    for prefix in prefixes:
        marker = index_marker(prefix, package)
        share = share_dir(prefix, package)
        if marker or share:
            hits.append({
                'prefix': prefix,
                'index_marker': marker,
                'share_dir': share,
                'lib_entry': lib_entry(prefix, package),
            })
    # ament_index semantics: first prefix with a marker wins. Without any marker
    # nothing resolves through the index; the share-only hits are listed so the
    # caller can see the latent conflict.
    winner = None
    for hit in hits:
        if hit['index_marker']:
            winner = hit['prefix']
            break
    mode = 'index'
    if winner is None and hits:
        winner = hits[0]['prefix']
        mode = 'share_only_fallback'
    return {'package': package, 'hits': hits, 'winner': winner, 'mode': mode}


def discover_packages(prefix, limit=400):
    """Enumerate packages exposed by one prefix (index markers, else share dirs)."""
    names = set()
    marker_root = os.path.join(prefix, MARKER_DIR)
    if os.path.isdir(marker_root):
        names.update(os.listdir(marker_root))
    share_root = os.path.join(prefix, 'share')
    if os.path.isdir(share_root):
        for name in os.listdir(share_root):
            if os.path.isfile(os.path.join(share_root, name, 'package.xml')):
                names.add(name)
    return sorted(names)[:limit]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--prefixes', default=os.environ.get('AMENT_PREFIX_PATH', ''),
                        help='colon-separated prefix list, in search order')
    parser.add_argument('--candidate', default=None,
                        help='candidate install prefix that must win for safety packages')
    parser.add_argument('--packages', default='', help='extra package names to audit')
    parser.add_argument('--discover-from', default=None,
                        help='audit every package found in this prefix')
    parser.add_argument('--strict-safety', action='store_true',
                        help='exit 1 when a safety package resolves outside --candidate')
    parser.add_argument('--json', action='store_true', help='machine-readable output')
    parser.add_argument('--compare-production', action='store_true',
                        help='also resolve with the production prefix order (vendor FIRST) and '
                             'report which packages would change implementation')
    args = parser.parse_args(argv)

    prefixes = [p for p in args.prefixes.split(':') if p]
    if not prefixes:
        print('resolve_check: empty prefix list', file=sys.stderr)
        return 2

    packages = [p.strip() for p in args.packages.split(',') if p.strip()]
    if args.discover_from:
        packages.extend(discover_packages(args.discover_from))
    for name in SAFETY_PACKAGES:
        if name not in packages:
            packages.append(name)
    seen = set()
    packages = [p for p in packages if not (p in seen or seen.add(p))]

    results = [resolve(p, prefixes) for p in packages]
    duplicates = [r for r in results if len(r['hits']) > 1]

    verdict = 'OK'
    problems = []
    if args.candidate:
        for result in results:
            if result['package'] not in SAFETY_PACKAGES:
                continue
            if result['winner'] is None:
                problems.append({
                    'package': result['package'],
                    'issue': 'not resolvable in this prefix list',
                })
                continue
            if os.path.realpath(result['winner']) != os.path.realpath(args.candidate):
                problems.append({
                    'package': result['package'],
                    'issue': 'resolves outside the candidate install',
                    'winner': result['winner'],
                })
    if problems and args.strict_safety:
        verdict = 'BLOCK'

    production_delta = None
    if args.compare_production:
        vendor_idx = [i for i, p in enumerate(prefixes) if 'vendor_1_0_52' in p]
        if not vendor_idx:
            production_delta = {'error': 'no vendor_1_0_52 prefix in the list'}
        else:
            # Archived production entry does exactly this, once:
            #   export AMENT_PREFIX_PATH="${HAIER_WS}/vendor_1_0_52:${AMENT_PREFIX_PATH}"
            prod_prefixes = [prefixes[vendor_idx[0]]] + [
                p for i, p in enumerate(prefixes) if i != vendor_idx[0]]
            prod_results = [resolve(p, prod_prefixes) for p in packages]
            changes = []
            for cand, prod in zip(results, prod_results):
                cand_winner = os.path.realpath(cand['winner']) if cand['winner'] else None
                prod_winner = os.path.realpath(prod['winner']) if prod['winner'] else None
                if cand_winner != prod_winner:
                    changes.append({
                        'package': cand['package'],
                        'candidate_order_winner': cand['winner'],
                        'production_order_winner': prod['winner'],
                        'is_safety_package': cand['package'] in SAFETY_PACKAGES,
                    })
            production_delta = {
                'production_prefix_order': prod_prefixes,
                'packages_whose_implementation_changes': changes,
                'count': len(changes),
            }

    report = {
        'prefix_order': prefixes,
        'candidate': args.candidate,
        'packages_audited': len(packages),
        'duplicated_packages': [r['package'] for r in duplicates],
        'safety_packages': SAFETY_PACKAGES,
        'problems': problems,
        'verdict': verdict,
        'production_order_comparison': production_delta,
        'results': results,
    }

    if args.json:
        print(json.dumps(report, indent=1, ensure_ascii=False))
    else:
        print('prefix order (search first -> last):')
        for i, prefix in enumerate(prefixes, 1):
            tag = ' <- candidate' if args.candidate and os.path.realpath(prefix) == os.path.realpath(args.candidate) else ''
            print('  %d. %s%s' % (i, prefix, tag))
        print('packages audited: %d, duplicated in >1 prefix: %d'
              % (len(packages), len(duplicates)))
        if duplicates:
            print('duplicated packages:')
            for result in duplicates:
                print('  %-34s winner=%s (mode=%s, copies=%d)'
                      % (result['package'], result['winner'], result['mode'], len(result['hits'])))
                for hit in result['hits']:
                    print('      marker=%-5s lib=%-5s %s'
                          % (hit['index_marker'], hit['lib_entry'], hit['prefix']))
        print('safety packages:')
        for result in results:
            if result['package'] not in SAFETY_PACKAGES:
                continue
            mark = 'OK  '
            if args.candidate and result['winner']:
                if os.path.realpath(result['winner']) != os.path.realpath(args.candidate):
                    mark = 'BLOCK'
            elif result['winner'] is None:
                mark = 'MISS'
            print('  %-5s %-30s -> %s' % (mark, result['package'], result['winner']))
        for problem in problems:
            print('  problem: %s: %s (%s)'
                  % (problem['package'], problem['issue'], problem.get('winner', '-')))
        if production_delta is not None:
            print('production order comparison (vendor first, as in start_codeup.bash):')
            if 'error' in production_delta:
                print('  unavailable: %s' % production_delta['error'])
            else:
                print('  packages whose implementation would change: %d'
                      % production_delta['count'])
                for change in production_delta['packages_whose_implementation_changes']:
                    print('   %s %-32s candidate=%s' % (
                        'SAFETY' if change['is_safety_package'] else '      ',
                        change['package'], change['candidate_order_winner']))
                    print('          production=%s' % change['production_order_winner'])
        print('verdict: %s' % verdict)

    return 0 if verdict == 'OK' else 1


if __name__ == '__main__':
    sys.exit(main())
