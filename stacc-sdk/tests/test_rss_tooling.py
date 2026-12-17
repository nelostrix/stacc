"""Source tooling and CLI safety contracts."""

import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from stacc.rss.tooling import format_source, preview_migration, tooling_request


class ToolingTests(unittest.TestCase):
    def test_format_preserves_comments_literals_and_is_idempotent(self):
        source = '// header\r\nrobot r {\r\nlink base { // link\r\nmass: 2kg;\r\n}\r\n}\r\n'
        formatted = format_source(source)
        self.assertIn('    link base { // link\r\n        mass: 2kg;', formatted)
        self.assertEqual(format_source(formatted), formatted)
        multiline = 'robot r {\n note: "first  \n  second  ";\n}\n'
        self.assertIn('"first  \n  second  "', format_source(multiline))
        self.assertFalse(tooling_request({'operation': 'format', 'source': 'robot {'})['ok'])

    def test_migration_requires_explicit_units(self):
        source = 'robot r { link base { mass: 2; } }'
        blocked = preview_migration(source)
        self.assertFalse(blocked.ready)
        self.assertEqual(blocked.diagnostics[0]['code'], 'RSS-MODEL')
        self.assertEqual(blocked.diagnostics[0]['rule'], 'RSS-UNIT')
        preview = preview_migration(source, units={'mass': 'kg'})
        self.assertTrue(preview.ready, preview.diagnostics)
        self.assertIn('mass: 2kg', preview.candidate)
        self.assertIn('rss_version: "2.0"', preview.diff())
        self.assertEqual(source, 'robot r { link base { mass: 2; } }')
        self.assertFalse(tooling_request({'operation': 'migrate', 'source': source, 'units': {'mass': 'mm'}})['ok'])
        self.assertFalse(tooling_request({'operation': 'migrate', 'source': source, 'units': {'typo': 'kg'}})['ok'])

    def test_legacy_shorthand_requires_manual_conversion(self):
        preview = preview_migration('robot r { chassis { shape: box; } }')
        self.assertFalse(preview.ready)
        self.assertEqual(preview.diagnostics[0]['code'], 'RSS-MIGRATION-MANUAL')

    def test_version_and_request_contract(self):
        self.assertFalse(tooling_request({'operation': 'format', 'source': 'rss_version: "9.0"; robot r {}'})['ok'])
        self.assertFalse(tooling_request({'operation': 'migrate', 'source': 'rss_version: "2.0"; robot r {}'})['ok'])
        result = tooling_request({'operation': 'format', 'source': 'robot r {}'})
        self.assertTrue(result['ok'])
        self.assertEqual(result['text'], 'robot r {}')

    def test_cli_preview_apply_and_backup(self):
        sdk = Path(__file__).resolve().parents[1]
        env = dict(os.environ, PYTHONPATH=str(sdk))
        def cli(*args):
            return subprocess.run([sys.executable, '-m', 'stacc.cli', 'rss', *args],
                                  env=env, capture_output=True, text=True, timeout=30)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'r.rss'
            original = 'robot r { link base { mass: 2; } }'
            path.write_text(original)
            preview = cli('migrate', str(path), '--unit', 'mass=kg', '--json')
            self.assertEqual(preview.returncode, 0, preview.stderr + preview.stdout)
            self.assertTrue(json.loads(preview.stdout)['ready'])
            self.assertEqual(path.read_text(), original)
            applied = cli('migrate', str(path), '--unit', 'mass=kg', '--apply')
            self.assertEqual(applied.returncode, 0, applied.stderr + applied.stdout)
            self.assertEqual(path.with_name('r.rss.bak').read_text(), original)
            self.assertEqual(cli('validate', str(path), '--json').returncode, 0)
            before = path.read_text()
            # Existing backups must never be overwritten.
            from stacc.rss.tooling_cli import _replace_with_backup
            with self.assertRaises(FileExistsError):
                _replace_with_backup(path, before, 'changed')
            self.assertEqual(path.read_text(), before)

    def test_cli_extension_provenance(self):
        sdk = Path(__file__).resolve().parents[1]
        env = dict(os.environ, PYTHONPATH=str(sdk))
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            source = root / 'r.rss'
            source.write_text('rss_version: "2.0"; robot r { link base {} example::range probe { distance: 2mm; } }')
            schema = root / 'schema.json'
            record = {'schema_id': 'example.range', 'version': '1', 'block_kind': 'example::range',
                      'fields': {'distance': {'kind': 'number', 'dimension': [1, 0, 0, 0, 0, 0]}},
                      'provenance': 'example vendor'}
            schema.write_text(json.dumps(record))
            command = [sys.executable, '-m', 'stacc.cli', 'rss', 'model-check', str(source), '--schema', str(schema)]
            valid = subprocess.run(command, env=env, capture_output=True, text=True, timeout=30)
            self.assertEqual(valid.returncode, 0, valid.stdout + valid.stderr)
            record['provenance'] = 3
            schema.write_text(json.dumps(record))
            invalid = subprocess.run(command, env=env, capture_output=True, text=True, timeout=30)
            self.assertNotEqual(invalid.returncode, 0)


if __name__ == '__main__':
    unittest.main()
