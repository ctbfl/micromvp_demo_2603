#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ENV_NAME="${1:-micromvp_demo}"
PYTHON_VERSION="3.12"

log() {
  printf '\n[setup] %s\n' "$1"
}

die() {
  printf '\n[setup] ERROR: %s\n' "$1" >&2
  exit 1
}

require_file() {
  local path="$1"
  [[ -e "$path" ]] || die "Required path not found: $path"
}

require_file "$ROOT_DIR/microMVP_refine/requirements.txt"
require_file "$ROOT_DIR/micromvp_v4/pyproject.toml"
require_file "$ROOT_DIR/micromvp_v4/rvg/setup.py"

command -v conda >/dev/null 2>&1 || die "conda command not found in PATH"

CONDA_BASE="$(conda info --base)"
require_file "$CONDA_BASE/etc/profile.d/conda.sh"

# shellcheck disable=SC1091
set +u
source "$CONDA_BASE/etc/profile.d/conda.sh"
set -u

if conda env list | awk '{print $1}' | grep -Fxq "$ENV_NAME"; then
  log "Conda environment already exists: $ENV_NAME"
else
  log "Creating conda environment: $ENV_NAME"
  conda create --yes --name "$ENV_NAME" --override-channels -c conda-forge \
    "python=${PYTHON_VERSION}" pip setuptools wheel
fi

log "Installing C/C++ and native build dependencies into $ENV_NAME"
conda install --yes --name "$ENV_NAME" --override-channels -c conda-forge \
  cmake \
  ninja \
  c-compiler \
  cxx-compiler \
  boost-cpp \
  eigen \
  gmp \
  mpfr \
  cgal-cpp \
  tinyxml2 \
  libusb \
  pkg-config

set +u
conda activate "$ENV_NAME"
set -u

log "Upgrading pip tooling"
python -m pip install --upgrade pip setuptools wheel

log "Installing shared Python dependencies"
# Refine's requirements are the superset for the three root scripts.
# v4 additionally uses PyYAML in its observers, but pyproject.toml does not list it.
python -m pip install -r "$ROOT_DIR/microMVP_refine/requirements.txt" PyYAML ninja

log "Installing micromvp_v4 in editable mode"
python -m pip install -e "$ROOT_DIR/micromvp_v4"

log "Installing RVG Python bindings"
(
  export CMAKE_PREFIX_PATH="${CONDA_PREFIX}${CMAKE_PREFIX_PATH:+:${CMAKE_PREFIX_PATH}}"
  export CMAKE_GENERATOR="Ninja"
  export CMAKE_FIND_PACKAGE_PREFER_CONFIG="TRUE"
  export GMPDIR="${CONDA_PREFIX}"
  export TINYXML2_PATH="${CONDA_PREFIX}"
  export PKG_CONFIG_PATH="${CONDA_PREFIX}/lib/pkgconfig${PKG_CONFIG_PATH:+:${PKG_CONFIG_PATH}}"
  export CPATH="${CONDA_PREFIX}/include${CPATH:+:${CPATH}}"
  export LIBRARY_PATH="${CONDA_PREFIX}/lib${LIBRARY_PATH:+:${LIBRARY_PATH}}"
  export TINYXML2_INCLUDE_DIRS="${CONDA_PREFIX}/include"
  export TINYXML2_LIBRARIES="${CONDA_PREFIX}/lib/libtinyxml2.dylib"

  if [[ -d "${CONDA_PREFIX}/lib/cmake/CGAL" ]]; then
    export CGAL_DIR="${CONDA_PREFIX}/lib/cmake/CGAL"
  fi

  for boost_cmake_dir in "${CONDA_PREFIX}"/lib/cmake/Boost-*; do
    if [[ -d "${boost_cmake_dir}" ]]; then
      export Boost_DIR="${boost_cmake_dir}"
      break
    fi
  done

  if [[ -n "${DYLD_LIBRARY_PATH:-}" ]]; then
    export DYLD_LIBRARY_PATH="${CONDA_PREFIX}/lib:${DYLD_LIBRARY_PATH}"
  else
    export DYLD_LIBRARY_PATH="${CONDA_PREFIX}/lib"
  fi

  if [[ -n "${LD_LIBRARY_PATH:-}" ]]; then
    export LD_LIBRARY_PATH="${CONDA_PREFIX}/lib:${LD_LIBRARY_PATH}"
  else
    export LD_LIBRARY_PATH="${CONDA_PREFIX}/lib"
  fi

  if [[ -n "${CMAKE_ARGS:-}" ]]; then
    export CMAKE_ARGS="${CMAKE_ARGS} -DCMAKE_PREFIX_PATH=${CONDA_PREFIX} -DCMAKE_FIND_PACKAGE_PREFER_CONFIG=TRUE -DTINYXML2_INCLUDE_DIRS=${TINYXML2_INCLUDE_DIRS} -DTINYXML2_LIBRARIES=${TINYXML2_LIBRARIES}"
  else
    export CMAKE_ARGS="-DCMAKE_PREFIX_PATH=${CONDA_PREFIX} -DCMAKE_FIND_PACKAGE_PREFER_CONFIG=TRUE -DTINYXML2_INCLUDE_DIRS=${TINYXML2_INCLUDE_DIRS} -DTINYXML2_LIBRARIES=${TINYXML2_LIBRARIES}"
  fi

  python -m pip install --no-build-isolation -e "$ROOT_DIR/micromvp_v4/rvg"
)

if [[ "$(uname -s)" == "Darwin" ]]; then
  log "Patching RVG runtime search path for macOS"
  while IFS= read -r rvg_ext; do
    if ! otool -l "$rvg_ext" | grep -Fq "@loader_path"; then
      install_name_tool -add_rpath "@loader_path" "$rvg_ext"
    fi
    codesign --force --sign - "$rvg_ext" >/dev/null 2>&1 || true
  done < <(find "$ROOT_DIR/micromvp_v4/rvg" -maxdepth 1 -name 'rvg*.so' | sort)
fi

log "Verifying key imports for refine + v4 + rvg"
python - <<'PY'
import importlib

modules = [
    "PyQt6",
    "cv2",
    "munkres",
    "serial",
    "yaml",
    "zmq",
    "micromvp",
    "rvg",
]

for name in modules:
    importlib.import_module(name)

print("All required imports succeeded.")
PY

log "Setup finished successfully"
cat <<EOF

Environment:
  conda activate ${ENV_NAME}

Then you can run:
  ./1_test_car_connection.sh <car_id>
  ./2_multiple_car_dance.sh
  ./3_single_car_navigation.sh

EOF
