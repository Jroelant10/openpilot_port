#!/usr/bin/env bash

export OMP_NUM_THREADS=1
export MKL_NUM_THREADS=1
export NUMEXPR_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1
export VECLIB_MAXIMUM_THREADS=1

# the comma 3 OS image keeps openpilot's Python dependencies here
if [ -x /usr/local/venv/bin/python3 ]; then
  export PATH="/usr/local/venv/bin:$PATH"
fi

if [ -z "$AGNOS_VERSION" ]; then
  # comma 3 build of 20.8, see agnos.json
  export AGNOS_VERSION="20.8.3"
fi

export STAGING_ROOT="/data/safe_staging"
