"""Geometry integration tests using the bundled Gloria embodiment."""
import json
from pathlib import Path
import shutil
import tempfile
import unittest

try:
    from manipulation_tools.preprocessing.gloria import prepare, register, inspect_source, sha256
except ModuleNotFoundError:
    prepare = None

SOURCE = Path(__file__).resolve().parents[1] / 'assets/grippers/gloria_m'


@unittest.skipUnless(prepare is not None, 'Requires optional geometry dependencies')
class GloriaTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temporary = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.temporary.cleanup)
        cls.root = Path(cls.temporary.name)
        cls.source = cls.root/'embodiments/grippers/gloria_m'
        shutil.copytree(SOURCE, cls.source)
        cls.output = cls.root/'generated/gloria_m'
        cls.metadata = prepare(cls.source, cls.output)

    def test_repeat_is_unchanged_and_source_is_preserved(self):
        before = (self.output/'registration.json').stat().st_mtime_ns
        self.assertEqual(prepare(self.source, self.output), self.metadata)
        self.assertEqual(before, (self.output/'registration.json').stat().st_mtime_ns)
        for name, digest in self.metadata['source_hashes'].items():
            self.assertEqual(sha256(self.source/name), digest)

    def test_geometry_and_frames(self):
        import importlib.util
        path = Path(__file__).resolve().parents[1]/'scripts/validate_gloria_m.py'
        spec = importlib.util.spec_from_file_location('validate_gloria', path)
        validation = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(validation)
        manifest = json.loads((self.output/'manifest.json').read_text())
        self.assertLess(validation.check_frames(self.output, manifest), 1e-8)
        self.assertTrue(validation.check_geometry(self.output)['inner_boxes_collision_free'])
        config = json.loads((self.output/'config.json').read_text())
        self.assertAlmostEqual(config['sweep_volume']['extents'][0], .1, places=7)
        self.assertAlmostEqual(config['sweep_volume']['extents2'][0], .05, places=7)
        self.assertAlmostEqual(self.metadata['geometry']['closed_gap_m'], 0., places=7)

    def test_rejects_user_edits(self):
        output = self.root/'edited'
        shutil.copytree(self.output, output)
        (output/'config.json').write_text('user work')
        with self.assertRaisesRegex(ValueError, 'edited or removed'):
            prepare(self.source, output)
        self.assertEqual((output/'config.json').read_text(), 'user work')

    def test_rejects_unmanaged_output(self):
        output = self.root/'unmanaged'
        output.mkdir()
        with self.assertRaisesRegex(ValueError, 'unmanaged'):
            prepare(self.source, output)

    def test_stale_rebuild_and_unknown_file_protection(self):
        output = self.root/'stale'
        shutil.copytree(self.output, output)
        metadata = json.loads((output/'registration.json').read_text())
        metadata['fingerprint'] = 'old-preprocessor'
        (output/'registration.json').write_text(json.dumps(metadata))
        (output/'user.txt').write_text('keep')
        with self.assertRaisesRegex(ValueError, 'unrecognized files'):
            prepare(self.source, output)
        (output/'user.txt').unlink()
        regenerated = prepare(self.source, output)
        self.assertEqual(regenerated['fingerprint'], self.metadata['fingerprint'])

    def test_joint_validation(self):
        manifest_path = self.source/'manifest.json'
        original = manifest_path.read_text()
        try:
            bad = json.loads(original)
            bad['grip']['closed']['left_jaw'] = -.5
            manifest_path.write_text(json.dumps(bad))
            with self.assertRaisesRegex(ValueError, 'outside joint limits'):
                inspect_source(self.source)
        finally:
            manifest_path.write_text(original)

    def test_registration_preserves_standard_and_existing_gloria(self):
        native = self.root/'native'
        standard = native/'gripper_descriptions/assets/x_grippers/franka_panda'
        standard.mkdir(parents=True)
        (standard/'config.json').write_text('standard')
        registry = self.root/'registry.json'
        register(self.output, native, registry)
        register(self.output, native, registry)
        self.assertEqual((standard/'config.json').read_text(), 'standard')
        with self.assertRaisesRegex(ValueError, 'already exists elsewhere'):
            register(self.root/'other-gloria', native, registry)
