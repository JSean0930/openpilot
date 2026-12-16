#!/usr/bin/env python3
# pandad wrapper for the comma three (tici), updates the panda first.
# its internal panda (DOS, STM32F4) is connected over USB and not supported by panda/ anymore, so it uses panda_tici/
import glob
import os
import signal
import subprocess
import time
from pathlib import Path

from panda_tici import Panda, PandaDFU, McuType
from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params
from openpilot.common.hardware import HARDWARE
from openpilot.common.swaglog import cloudlog


def wait_for(fn, timeout: float):
  t = time.monotonic()
  while not (ret := fn()) and (time.monotonic() - t) < timeout:
    time.sleep(0.1)
  return ret


def waiting_for_udev() -> bool:
  """Is there a panda that udev didn't make accessible yet? This takes seconds during boot, and a panda that can't be opened gets reflashed"""
  for path in glob.glob("/sys/bus/usb/devices/*/idVendor"):
    try:
      if int(Path(path).read_text(), 16) in Panda.USB_VIDS:
        bus, dev = (int(Path(path).with_name(name).read_text()) for name in ("busnum", "devnum"))
        if not os.access(f"/dev/bus/usb/{bus:03d}/{dev:03d}", os.R_OK | os.W_OK):
          return True
    except (OSError, ValueError):  # unplugged while looking
      pass
  return False


def get_internal_panda(timeout: float = 5) -> str | None:
  """Serial of the internal panda. External USB pandas aren't supported"""
  wait_for(lambda: not waiting_for_udev(), 60)
  for serial in wait_for(lambda: Panda.list(usb_only=True), timeout):
    with Panda(serial, cli=False) as p:
      if p.is_internal() and p.get_mcu_type() == McuType.F4:
        return serial
      cloudlog.error(f"ignoring unsupported panda {serial}, type {p.get_type()}")
  return None


def panda_ready() -> str | None:
  """Is the panda up and running the firmware we ship? Returns its serial"""
  try:
    if (serial := get_internal_panda()) is None:
      cloudlog.warning("no panda found")
      return None
    with Panda(serial, cli=False) as p:
      if p.bootstub:
        cloudlog.warning(f"panda stuck in bootstub, version {p.get_version()}")
        return None
      if not p.up_to_date():
        cloudlog.warning(f"panda firmware out of date, version {p.get_version()}")
        return None
      return serial
  except Exception:
    cloudlog.exception("pandad.panda_check_failed")
    return None


def flash_panda() -> None:
  # the app can be updated through a working bootstub. only use the ST bootloader if that doesn't work,
  # since an interrupted bootstub flash needs another recovery
  cloudlog.warning("flashing panda")
  try:
    if (serial := get_internal_panda()) is not None:
      with Panda(serial, cli=False) as p:
        p.flash()
      if panda_ready():
        cloudlog.warning("done flashing panda")
        return
  except Exception:
    cloudlog.exception("pandad.flash_failed")

  cloudlog.warning("recovering panda from the ST bootloader")
  HARDWARE.recover_internal_panda()
  dfu_serials = wait_for(PandaDFU.list, timeout=5)
  assert len(dfu_serials) == 1, f"expected one panda in DFU, got {dfu_serials}"
  PandaDFU(dfu_serials[0]).recover()

  serial = get_internal_panda(timeout=10)
  assert serial is not None, "panda didn't boot into bootstub"
  with Panda(serial, cli=False) as p:
    p.flash()
  cloudlog.warning("done flashing panda")


def main() -> None:
  # signal pandad to close the relay and exit
  def signal_handler(signum, frame):
    cloudlog.info(f"Caught signal {signum}, exiting")
    nonlocal do_exit
    do_exit = True
    if process is not None:
      process.send_signal(signal.SIGINT)

  process = None
  do_exit = False
  signal.signal(signal.SIGINT, signal_handler)

  # check health for lost heartbeat
  try:
    if (serial := get_internal_panda()) is not None:
      with Panda(serial, cli=False) as p:
        health = p.health()
        if health["heartbeat_lost"]:
          Params().put_bool("PandaHeartbeatLost", True, block=True)
          cloudlog.event("heartbeat lost", deviceState=health)
  except Exception:
    cloudlog.exception("pandad.uncaught_exception")

  count = 0
  while not do_exit:
    try:
      cloudlog.event("pandad.flash_and_connect", count=count)
      count += 1

      HARDWARE.reset_internal_panda()
      time.sleep(1)  # let the old USB device disappear
      if (serial := panda_ready()) is None:
        flash_panda()
        serial = panda_ready()
        assert serial is not None, "panda not ready after flashing"

      # run real pandad
      os.environ['MANAGER_DAEMON'] = 'pandad'
      process = subprocess.Popen(["./pandad", serial], cwd=os.path.join(BASEDIR, "openpilot/selfdrive/pandad_tici"))
      process.wait()
    except Exception:
      cloudlog.exception("pandad.uncaught_exception")


if __name__ == "__main__":
  main()
