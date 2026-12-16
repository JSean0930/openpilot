#!/usr/bin/env bash

DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" >/dev/null && pwd )"

source "$DIR/launch_env.sh"

function is_tici {
  [ "$(tr -d '\0' 2>/dev/null < /sys/firmware/devicetree/base/model)" = "comma tici" ]
}

# things newer AGNOS versions do for the other devices
function tici_init {
  # udev does this, but sometimes we startup faster
  sudo chgrp gpu /dev/adsprpc-smd /dev/ion /dev/kgsl-3d0
  sudo chmod 660 /dev/adsprpc-smd /dev/ion /dev/kgsl-3d0
  sudo chgrp audio /dev/snd/*C*
  sudo chmod 660 /dev/snd/*C*

  # the internal panda is a USB device, AGNOS only has a rule for its old vendor ID
  sudo mkdir -p /run/udev/rules.d
  echo 'SUBSYSTEM=="usb", ATTRS{idVendor}=="3801", MODE="0666"' | sudo tee /run/udev/rules.d/98-panda-tici.rules > /dev/null
  sudo udevadm control --reload
  sudo udevadm trigger --subsystem-match=usb --action=add

  # optional NVMe drive for routes
  if [ -b /dev/nvme0n1p1 ] && ! mountpoint -q /data/media/0/realdata; then
    mkdir -p /data/media/0/realdata
    sudo mount /dev/nvme0n1p1 /data/media/0/realdata && sudo chown comma:comma /data/media/0/realdata
  fi
}

# python packages that are missing or too old in the comma three's AGNOS
function tici_pydeps {
  local reqs="$DIR/openpilot/common/hardware/comma/tici_requirements.txt"
  # the comma three can't show the UI with the raylib from comma-deps, see the README there
  local raylib="$DIR/openpilot/common/hardware/comma/tici_raylib/_raylib_comma.cpython-312-aarch64-linux-gnu.so"
  local pydeps="/data/pydeps/$(cat "$reqs" "$raylib" | sha256sum | cut -c1-16)"
  if [ ! -f "$pydeps/.done" ]; then
    local tmp="/data/pydeps/tmp"
    # sudo since earlier versions installed as root
    until sudo rm -rf "$tmp" && mkdir -p "$tmp" && tici_pip_install "$tmp" "$reqs" && tici_pydeps_ok "$tmp" "$reqs" && cp "$raylib" "$tmp/raylib_nb/"; do
      echo "installing python packages failed, check the internet connection. retrying"
      sleep 10
    done
    touch "$tmp/.done"
    sync
    find /data/pydeps -mindepth 1 -maxdepth 1 ! -name tmp -exec sudo rm -rf {} +
    mv "$tmp" "$pydeps"
  fi
  export PYTHONPATH="$PYTHONPATH:$pydeps"
}

# never mark an incomplete install as done, it wouldn't be retried
function tici_pydeps_ok {
  python3 - "$1" "$2" <<'EOF'
import sys
from importlib.metadata import distributions
installed = {f"{d.name}=={d.version}".lower() for d in distributions(path=[sys.argv[1]])}
with open(sys.argv[2]) as f:
  wanted = {line.split()[0].lower() for line in f if "==" in line and not line.startswith("#")}
missing = sorted(wanted - installed)
if missing or not wanted:
  sys.exit(f"missing python packages: {missing}")
EOF
}

function tici_pip_install {
  local args=(--target "$1" --no-deps --require-hashes --only-binary :all: -r "$2")
  # the uv in PATH is AGNOS' wrapper, which installs as root and returns 0 even if that fails. use the real one
  if [ -x /usr/bin/uv ]; then
    # the default cache is in /home, which only has 50 MB free. this one is removed with the old packages
    UV_CACHE_DIR="/data/pydeps/cache" /usr/bin/uv pip install --python "$(command -v python3)" "${args[@]}"
  else
    python3 -m pip install --no-input --disable-pip-version-check "${args[@]}"
  fi
}

function agnos_init {
  # TODO: move this to agnos
  sudo rm -f /data/etc/NetworkManager/system-connections/*.nmmeta
  rm -f /data/scons_cache/config.lock

  # set success flag for current boot slot
  sudo abctl --set_success

  if [ -z "$AGNOS_VERSION" ]; then
    echo "unknown device, can't start openpilot"
    while true; do sleep 1; done
  fi

  if is_tici; then
    tici_init
  fi

  # Check if AGNOS update is required
  if [ "$(< /VERSION)" != "$AGNOS_VERSION" ]; then
    AGNOS_PY="$DIR/openpilot/common/hardware/comma/agnos.py"
    MANIFEST="$DIR/openpilot/system/hardware/comma/agnos.json"
    if is_tici; then
      # the updater UI is built for newer AGNOS versions
      MANIFEST="$DIR/openpilot/system/hardware/comma/agnos-tici.json"
      until "$AGNOS_PY" --swap "$MANIFEST"; do
        echo "AGNOS update failed, retrying"
        sleep 10
      done
      sudo reboot
      while true; do sleep 1; done
    fi
    if "$AGNOS_PY" --verify "$MANIFEST"; then
      sudo reboot
    fi
    while true; do
      "$DIR/openpilot/common/hardware/comma/updater" "$AGNOS_PY" "$MANIFEST"
    done
  fi
}

function launch {
  # Remove orphaned git lock if it exists on boot
  [ -f "$DIR/.git/index.lock" ] && rm -f "$DIR/.git/index.lock"

  # Check to see if there's a valid overlay-based update available. Conditions
  # are as follows:
  #
  # 1. The DIR init file has to exist, with a newer modtime than anything in
  #    the DIR Git repo. This checks for local development work or the user
  #    switching branches/forks, which should not be overwritten.
  # 2. The FINALIZED consistent file has to exist, indicating there's an update
  #    that completed successfully and synced to disk.

  if [ -f "${DIR}/.overlay_init" ]; then
    find "${DIR}/.git" -newer "${DIR}/.overlay_init" | grep -q '.' 2> /dev/null
    if [ $? -eq 0 ]; then
      echo "${DIR} has been modified, skipping overlay update installation"
    else
      if [ -f "${STAGING_ROOT}/finalized/.overlay_consistent" ]; then
        if [ ! -d /data/safe_staging/old_openpilot ]; then
          echo "Valid overlay update found, installing"
          LAUNCHER_LOCATION="${BASH_SOURCE[0]}"

          mv "$DIR" /data/safe_staging/old_openpilot
          mv "${STAGING_ROOT}/finalized" "$DIR"
          cd "$DIR"
          # releases before the openpilot/ move can't swap AGNOS on newer AGNOS, use ours
          [ -f system/hardware/tici/agnos.json ] && [ ! -L system/hardware/tici/agnos.json ] && /data/safe_staging/old_openpilot/openpilot/common/hardware/comma/agnos.py --verify system/hardware/tici/agnos.json && sudo reboot

          echo "Restarting launch script ${LAUNCHER_LOCATION}"
          unset AGNOS_VERSION
          exec "${LAUNCHER_LOCATION}"
        else
          echo "openpilot backup found, not updating"
          # TODO: restore backup? This means the updater didn't start after swapping
        fi
      fi
    fi
  fi

  # handle pythonpath
  ln -sfn "$(pwd)" /data/pythonpath
  export PYTHONPATH="$PWD"

  # submodule package symlinks for PYTHONPATH imports on device.
  # on PC these come from editable installs via pyproject.toml / uv.
  ln -sfn msgq_repo/msgq msgq
  ln -sfn opendbc_repo/opendbc opendbc
  ln -sfn rednose_repo/rednose rednose
  ln -sfn teleoprtc_repo/teleoprtc teleoprtc
  ln -sfn tinygrad_repo/tinygrad tinygrad

  # hardware specific init
  if [ -f /AGNOS ]; then
    agnos_init
    if is_tici; then
      tici_pydeps
    fi
  fi

  # write tmux scrollback to a file
  tmux capture-pane -pq -S-1000 > /tmp/launch_log

  # start manager
  cd openpilot/system/manager
  if [ ! -f "$DIR/prebuilt" ]; then
    ./build.py
  fi
  ./manager.py

  # if broken, keep on screen error
  while true; do sleep 1; done
}

launch
