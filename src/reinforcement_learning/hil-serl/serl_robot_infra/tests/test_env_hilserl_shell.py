import os
import subprocess
import unittest
from pathlib import Path


HILSERL_ROOT = Path(__file__).resolve().parents[2]
ENV_SCRIPT = HILSERL_ROOT / "env_hilserl.sh"


class EnvHilserlShellTest(unittest.TestCase):
    def test_source_is_nounset_safe_and_restores_caller_option(self):
        environment = os.environ.copy()
        environment.pop("AMENT_TRACE_SETUP_FILES", None)
        result = subprocess.run(
            [
                "/bin/bash",
                "-c",
                f"set -u; source {ENV_SCRIPT}; [[ $- == *u* ]]",
            ],
            cwd=HILSERL_ROOT,
            env=environment,
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            check=False,
        )
        self.assertEqual(result.returncode, 0, result.stdout)
        self.assertIn("[env_hilserl] hilserl + ROS ready", result.stdout)


if __name__ == "__main__":
    unittest.main()
