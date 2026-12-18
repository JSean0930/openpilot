#!/usr/bin/env python3
"""dp - ALKA: lay the panda_tici safety overrides over a copy of opendbc and run its safety tests plus ours."""
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]

with tempfile.TemporaryDirectory() as tmp:
  odbc = Path(tmp) / "opendbc_repo"
  shutil.copytree(ROOT / "opendbc_repo", odbc, ignore=shutil.ignore_patterns(".git", "*.so", "*.os"))
  shutil.copytree(HERE / "opendbc", odbc / "opendbc", dirs_exist_ok=True)
  shutil.copy(HERE / "tests/test_alka.py", odbc / "opendbc/safety/tests/test_alka.py")
  cmd = [sys.executable, "-m", "pytest", "-q", "-p", "no:cacheprovider", "opendbc/safety/tests",
         "--ignore=opendbc/safety/tests/misra", *sys.argv[1:]]
  sys.exit(subprocess.call(cmd, cwd=odbc))
