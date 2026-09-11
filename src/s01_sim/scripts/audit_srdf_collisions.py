#!/usr/bin/env python3
"""Audit s01.srdf collision exclusions against URDF topology.

Strict Topological Criteria:
1. All pairs with collision geometry connected directly by a URDF joint (parent-child).
2. All pairs with collision geometry in the same rigid subassembly connected by fixed joints (Union-Find).

No other pairs may be disabled.
Uses pure ElementTree + xacro + Union-Find without numpy, mesh reading, FK, or AABB overlap.
"""

from pathlib import Path
import sys
import xml.etree.ElementTree as ET


# These are model-specific adjacent housings proven to overlap at the deployed
# home pose by MoveIt's self-collision check.  They are deliberately kept as a
# small named allow-list instead of weakening the topology rule globally.
EXPLICIT_ADJACENT_EXCEPTIONS = frozenset({
    tuple(sorted(('left_arm_J5_Link', 'left_arm_J6_wrist_1_Link'))),
    tuple(sorted(('left_arm_J5_Link', 'rohand_l_base_link'))),
})


class UnionFind:
    """Disjoint Set Union (DSU) with path compression."""

    def __init__(self):
        self.parent = {}

    def find(self, x):
        self.parent.setdefault(x, x)
        if self.parent[x] != x:
            self.parent[x] = self.find(self.parent[x])
        return self.parent[x]

    def union(self, x, y):
        rx, ry = self.find(x), self.find(y)
        if rx != ry:
            self.parent[rx] = ry


def compute_allowed_collision_pairs(urdf_root):
    """Compute strictly allowed collision exclusion pairs using URDF topology and fixed-joint Union-Find.

    Allowed pairs:
    - Direct parent-child pairs between collision links (via any joint).
    - Pairs between collision links in the same rigid subassembly (connected by fixed joints).
    """
    # 1. Filter links with at least one collision geometry
    col_links = {link.attrib['name'] for link in urdf_root.findall('link') if link.find('collision') is not None}

    # 2. Extract parent-child pairs and fixed edges
    parent_child_pairs = set()
    fixed_edges = []
    for j in urdf_root.findall('joint'):
        p = j.find('parent').attrib['link']
        c = j.find('child').attrib['link']
        jtype = j.attrib.get('type', 'fixed')
        if p in col_links and c in col_links:
            parent_child_pairs.add(tuple(sorted([p, c])))
        if jtype == 'fixed':
            fixed_edges.append((p, c))

    # 3. Union-Find on fixed joints to discover rigid subassemblies
    uf = UnionFind()
    for p, c in fixed_edges:
        uf.union(p, c)

    components = {}
    for l in col_links:
        r = uf.find(l)
        components.setdefault(r, []).append(l)

    fixed_subassembly_pairs = set()
    for r, links in components.items():
        if len(links) > 1:
            sorted_links = sorted(links)
            for i in range(len(sorted_links)):
                for k in range(i + 1, len(sorted_links)):
                    fixed_subassembly_pairs.add(tuple(sorted([sorted_links[i], sorted_links[k]])))

    allowed_set = parent_child_pairs | fixed_subassembly_pairs
    return allowed_set, parent_child_pairs, fixed_subassembly_pairs, col_links


def audit_srdf(pkg_dir=None):
    """Audit s01.srdf against topology plus documented adjacency exceptions."""
    if pkg_dir is None:
        pkg_dir = Path(__file__).resolve().parent.parent

    # Try importing xacro
    try:
        import xacro
    except ImportError:
        sys.path.insert(0, '/private/tmp/s01-audit-deps')
        import xacro

    xacro_path = pkg_dir / 'urdf/s01.urdf.xacro'
    srdf_path = pkg_dir / 'config/s01.srdf'
    assert srdf_path.is_file(), f'SRDF file not found: {srdf_path}'

    doc = xacro.process_file(str(xacro_path), mappings={'backend': 'fortress', 'sim_wrist_camera_mount': 'true'})
    urdf_root = ET.fromstring(doc.toxml())

    allowed_set, parent_child_pairs, fixed_subassembly_pairs, col_links = compute_allowed_collision_pairs(urdf_root)

    # Parse SRDF disable_collisions
    srdf_root = ET.parse(srdf_path).getroot()
    disable_entries = srdf_root.findall('disable_collisions')
    srdf_pairs = set()
    for d in disable_entries:
        pair = tuple(sorted([d.get('link1'), d.get('link2')]))
        srdf_pairs.add(pair)

    expected_pairs = allowed_set | EXPLICIT_ADJACENT_EXCEPTIONS

    # Strict Assertions: topology-derived pairs plus the two named physical
    # adjacency exceptions are the entire approved exclusion set.
    unjustified = srdf_pairs - expected_pairs
    missing = expected_pairs - srdf_pairs
    assert len(srdf_pairs) == len(disable_entries), 'SRDF contains duplicate disable_collisions pairs'
    assert not unjustified, f'Unjustified pairs found in SRDF ({len(unjustified)}): {unjustified}'
    assert not missing, f'Allowed pairs missing from SRDF ({len(missing)}): {missing}'
    assert srdf_pairs == expected_pairs, 'SRDF pairs do not match expected set exactly'

    # 2. Strict safety assertion: Cross-arm collisions (left moving vs right moving) must NOT be disabled
    left_moving = {l for l in col_links if ('left_arm' in l or 'rohand_l' in l) and l != 'left_arm_base_Link'}
    right_moving = {l for l in col_links if ('right_arm' in l or 'rohand_r' in l) and l != 'right_arm_base_Link'}
    for la in left_moving:
        for ra in right_moving:
            pair = tuple(sorted([la, ra]))
            assert pair not in srdf_pairs, f'Cross-arm moving pair {pair} must NOT be disabled!'

    # 3. Strict safety assertion: Moving arm links vs body / wheels / screen must NOT be disabled
    moving_arm_links = {
        'left_arm_J1_link', 'left_arm_J2_link', 'left_arm_J3_link', 'left_arm_J4_Link',
        'left_arm_J5_Link', 'left_arm_J6_wrist_2_Link', 'left_arm_J6_wrist_1_Link', 'rohand_l_base_link',
        'right_arm_J1_link', 'right_arm_J2_link', 'right_arm_J3_link', 'right_arm_J4_link',
        'right_arm_J5_link', 'right_arm_J6_wrist_2_Link', 'right_arm_J6_wrist_1_Link', 'rohand_r_base_link',
    }
    body_links = {'base_link', 'wheel_left_link', 'wheel_right_link', 'pingmu_Link'}
    for a in moving_arm_links:
        for b in body_links:
            pair = tuple(sorted([a, b]))
            assert pair not in srdf_pairs, f'Moving arm vs body pair {pair} must NOT be disabled!'

    return {
        'total_collision_links': len(col_links),
        'total_srdf_pairs': len(srdf_pairs),
        'allowed_pairs_count': len(allowed_set),
        'explicit_adjacent_exceptions': len(EXPLICIT_ADJACENT_EXCEPTIONS),
        'parent_child_pairs': len(parent_child_pairs),
        'fixed_subassembly_pairs': len(fixed_subassembly_pairs),
        'unjustified_pairs': len(unjustified),
        'missing_pairs': len(missing),
        'duplicate_pairs': len(disable_entries) - len(srdf_pairs),
        'is_exact_match': srdf_pairs == expected_pairs,
    }


if __name__ == '__main__':
    res = audit_srdf()
    print('SRDF Collision Matrix Audit PASSED (ElementTree + xacro + Union-Find):')
    for k, v in res.items():
        print(f'  {k}: {v}')
