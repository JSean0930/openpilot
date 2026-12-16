#!/usr/bin/env bash

export OMP_NUM_THREADS=1
export MKL_NUM_THREADS=1
export NUMEXPR_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1
export VECLIB_MAXIMUM_THREADS=1

# the comma three isn't supported by newer AGNOS versions, the bootloader doesn't even boot it
if [ -z "$AGNOS_VERSION" ]; then
  case "$(tr -d '\0' 2>/dev/null < /sys/firmware/devicetree/base/model)" in
    "comma tici") export AGNOS_VERSION="19.8-carrot-bt1" ;;
    "comma tizi"|"comma mici") export AGNOS_VERSION="20.8" ;;
    *) [ -f /AGNOS ] || export AGNOS_VERSION="20.8" ;;  # never update an unknown device
  esac
fi

export STAGING_ROOT="/data/safe_staging"
