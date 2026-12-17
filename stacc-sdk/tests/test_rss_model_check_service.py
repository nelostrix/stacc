"""Exercise the service without starting a physical or simulated runtime."""

import os
from pathlib import Path
import subprocess
import sys
import unittest


class ModelCheckServiceTests(unittest.TestCase):
    def test_model_check_without_runtime(self):
        root = Path(__file__).resolve().parents[2]
        env = dict(os.environ, PYTHONPATH=str(root / "stacc-sdk"))
        script = """
import sys
sys.modules['stacc.server'] = None
import stacc_server
assert not stacc_server.STACC_SDK_AVAILABLE
result = stacc_server.rss_model_check({'source': 'rss_version: "2.0"; robot r { link base { mass: 1kg; } }'})
assert result['ok'], result
assert result['model']['rss_version'] == '2.0'
bad = stacc_server.rss_model_check({'source': 'rss_version: "2.0"; robot r { link base { mass: 1; } }'})
assert not bad['ok'] and bad['diagnostics'][0]['code'] == 'RSS-MODEL', bad
assert not stacc_server.rss_model_check({'source': 1})['ok']
"""
        result = subprocess.run([sys.executable, "-c", script], cwd=root, env=env,
                                capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)


if __name__ == "__main__":
    unittest.main()
