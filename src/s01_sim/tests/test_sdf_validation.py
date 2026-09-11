"""Converted SDF must contain a model and unique frame names per scope."""
import importlib.util
from pathlib import Path
import unittest


class SdfValidationTests(unittest.TestCase):
    def test_conversion_rejects_collisions_and_malformed_output(self):
        path = Path(__file__).resolve().parents[1] / 'scripts/validate_sdf.py'
        spec = importlib.util.spec_from_file_location('validate_sdf', path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        module.validate('<sdf version="1.7"><model name="s01"><link name="hand"/>'
                        '<joint name="hand_joint"/></model></sdf>')
        for invalid in (
            '<sdf', '<sdf version="1.7"/>',
            '<sdf><model name="s01"><link name="hand"/><joint name="hand"/></model></sdf>',
        ):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                module.validate(invalid)


if __name__ == '__main__':
    unittest.main()
