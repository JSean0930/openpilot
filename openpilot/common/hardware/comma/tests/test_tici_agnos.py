import json
import os
import subprocess
import tempfile
from unittest import mock

from openpilot.common.basedir import BASEDIR
from openpilot.common.hardware.comma import agnos
from openpilot.common.test import OpenpilotTestCase

COMMA_DIR = os.path.join(BASEDIR, "openpilot/common/hardware/comma")
MANIFEST = os.path.join(COMMA_DIR, "agnos.json")
TICI_MANIFEST = os.path.join(COMMA_DIR, "agnos-tici.json")


class TestTiciAgnos(OpenpilotTestCase):
  """Flashing the bootloader of a newer AGNOS bricks the comma three, and the other way around"""

  def load(self, model: str, manifest: str):
    with mock.patch.object(agnos, "get_device_model", return_value=model):
      return agnos.load_manifest(manifest)

  def test_manifest_matches_device(self):
    assert len(self.load("tici", TICI_MANIFEST)) == 7
    for model in ("tizi", "mici"):
      assert self.load(model, MANIFEST)

  def test_wrong_manifest(self):
    for model, manifest in (("tici", MANIFEST), ("tizi", TICI_MANIFEST), ("mici", TICI_MANIFEST), ("", MANIFEST), ("", TICI_MANIFEST), ("xyz", MANIFEST)):
      with self.subTest(model=model, manifest=manifest), self.assertRaises(RuntimeError):
        self.load(model, manifest)

  def test_entry_points_refuse(self):
    # nothing may be touched before the check
    with mock.patch.object(agnos, "get_device_model", return_value="tici"), \
         mock.patch.object(agnos, "flash_partition") as flash, mock.patch.object(agnos.subprocess, "check_output") as cmd:
      for fn in (agnos.swap, agnos.flash_agnos_update):
        with self.assertRaises(RuntimeError):
          fn(MANIFEST, 1, mock.Mock())
      with self.assertRaises(RuntimeError):
        agnos.verify_agnos_update(MANIFEST, 1)
      flash.assert_not_called()
      cmd.assert_not_called()

  def test_device_model(self):
    for raw, expected in ((b"comma tici\x00", "tici"), (b"comma tizi\x00", "tizi"), (b"comma mici\x00", "mici")):
      with mock.patch("builtins.open", mock.mock_open(read_data=raw.decode())):
        assert agnos.get_device_model() == expected

  def test_launch_env(self):
    with open(os.path.join(BASEDIR, "launch_env.sh")) as f:
      script = f.read()
    tmp = tempfile.mkdtemp()
    for model, is_agnos, expected in (("comma tici", True, "19.8-carrot-bt1"), ("comma tizi", True, "20.8"), ("comma mici", True, "20.8"),
                                      ("something", True, ""), (None, True, ""), (None, False, "20.8")):
      with self.subTest(model=model, is_agnos=is_agnos):
        model_path, agnos_path = os.path.join(tmp, "model"), os.path.join(tmp, "AGNOS")
        for path, exists, content in ((model_path, model is not None, f"{model}\x00"), (agnos_path, is_agnos, "")):
          if os.path.exists(path):
            os.remove(path)
          if exists:
            with open(path, "w") as f:
              f.write(content)
        s = script.replace("/sys/firmware/devicetree/base/model", model_path).replace("/AGNOS ]", f"{agnos_path} ]")
        out = subprocess.check_output(["bash", "-c", s + '\necho -n "$AGNOS_VERSION"'], env={"PATH": os.environ["PATH"]}, text=True)
        assert out == expected

  def test_requirements(self):
    # must match uv.lock, which is what the other devices' AGNOS is built from
    with open(os.path.join(BASEDIR, "uv.lock")) as f:
      lock = f.read()
    with open(os.path.join(COMMA_DIR, "tici_requirements.txt")) as f:
      reqs = [l.split() for l in f if not l.startswith("#")]
    assert len(reqs)
    for spec, *hashes in reqs:
      name, version = spec.split("==")
      assert f'name = "{name}"\nversion = "{version}"' in lock
      assert len(hashes) and all(h.removeprefix("--hash=") in lock for h in hashes)

  def test_no_shared_boot_chain(self):
    def hashes(fn):
      with open(fn) as f:
        return {p["name"]: p["hash_raw"] for p in json.load(f)}
    assert hashes(TICI_MANIFEST)["abl"] == agnos.TICI_ABL_HASH != hashes(MANIFEST)["abl"]

  def test_no_legacy_manifest(self):
    # updaters from before the openpilot/ move flash this path without checking the device, e.g. dragonpilot 0.11.1
    # would mix it with its own comma three boot image. without the file they stop before touching a partition
    for d in ("system", "openpilot/system"):
      assert not os.path.lexists(os.path.join(BASEDIR, d, "hardware/tici/agnos.json"))

  def test_pydeps_check(self):
    # uv can exit with 0 without installing anything, that must not count as done
    with open(os.path.join(BASEDIR, "launch_chffrplus.sh")) as f:
      script = f.read()
    function = script[script.index("function tici_pydeps_ok"):]
    function = function[:function.index("\n}\n") + 3]
    reqs = os.path.join(COMMA_DIR, "tici_requirements.txt")
    with open(reqs) as f:
      packages = [line.split()[0].split("==") for line in f if "==" in line and not line.startswith("#")]
    assert len(packages) == 11

    target = tempfile.mkdtemp()
    def check():
      return subprocess.run(["bash", "-c", f'{function}\ntici_pydeps_ok "$1" "$2"', "bash", target, reqs], capture_output=True).returncode == 0

    for name, version in packages:
      assert not check()
      info = os.path.join(target, f"{name.replace('-', '_')}-{version}.dist-info")
      os.mkdir(info)
      with open(os.path.join(info, "METADATA"), "w") as f:
        f.write(f"Metadata-Version: 2.1\nName: {name}\nVersion: {version}\n")
    assert check()
