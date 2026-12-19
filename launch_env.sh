#!/usr/bin/env bash

export OMP_NUM_THREADS=1
export MKL_NUM_THREADS=1
export NUMEXPR_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1
export VECLIB_MAXIMUM_THREADS=1

if [ -z "$AGNOS_VERSION" ]; then
  # comma 3 build of 20.8, see agnos.json
  export AGNOS_VERSION="20.8.3"
fi

export STAGING_ROOT="/data/safe_staging"
