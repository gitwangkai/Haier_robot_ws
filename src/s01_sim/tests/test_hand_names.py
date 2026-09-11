"""Gazebo frame-name regression without ROS or xacro dependencies."""
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET


class HandNameTests(unittest.TestCase):
    def test_link_and_joint_names_are_disjoint(self):
        root = ET.parse(Path(__file__).resolve().parents[1] / 'urdf/hands.xacro')
        links = [e.attrib['name'] for e in root.findall('.//link')]
        joints = [e.attrib['name'] for e in root.findall('.//joint')]
        self.assertEqual(len(links), 52)
        self.assertEqual(len(joints), 52)
        self.assertEqual(len(set(links + joints)), 104,
                         f'Gazebo frame name collisions: {sorted(set(links) & set(joints))}')


if __name__ == '__main__':
    unittest.main()
