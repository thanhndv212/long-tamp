#!/bin/bash
# Build both environments of the RoboCerebra evaluation on a GitHub runner (Ubuntu 24.04, x86-64 or
# arm64): long_tamp with HPP's PyPI wheels, and the benchmark's own Python 3.10 env (README, "Set
# up"). Usage: ci_setup.sh CODE_DIR RC_DIR. RC_DIR/RoboCerebra_Bench is kept when it exists.
set -euo pipefail
CODE=$(realpath "$1"); mkdir -p "$2"; RC=$(realpath "$2")
LIBERO_COMMIT=2573426c13dfcd5e7d7831c15587b058aaa1c0c0
BENCH_REVISION=4e386b9aa266f05b199739d7b58950252244ea21

uv venv -q --python 3.11 "$RC/hpp"
uv pip install -q --python "$RC/hpp/bin/python" -e "$CODE[hpp,toppra]" "numpy==2.4.6" "scipy==1.17.1" "mujoco==3.11.0"

git init -q "$RC/src"
git -C "$RC/src" fetch -q --depth 1 https://github.com/buaa-colalab/RoboCerebra.git "$LIBERO_COMMIT"
git -C "$RC/src" checkout -q FETCH_HEAD
uv venv -q --python 3.10 --seed "$RC/sim"
PY=$RC/sim/bin/python
uv pip install -q --python "$PY" "setuptools<80" wheel
uv pip install -q --python "$PY" --no-deps "robosuite==1.4.0"
uv pip install -q --python "$PY" "numpy==1.26.4" "numba==0.68.0" "scipy==1.13.1" "mujoco==3.2.7" Pillow \
  opencv-python-headless termcolor "bddl==1.0.1" "easydict==1.9" "cloudpickle==2.1.0" "gym==0.25.2" \
  "future==0.18.2" "imageio[ffmpeg]" "h5py==3.16.0" huggingface_hub "matplotlib==3.10.9" pyyaml
"$PY" -m pip install -q --no-deps --no-build-isolation -e "$RC/src/LIBERO" --config-settings editable_mode=compat

if [ ! -d "$RC/RoboCerebra_Bench/Ideal" ]; then
  "$PY" -c "from huggingface_hub import snapshot_download as d; import sys; \
d('qiukingballball/RoboCerebraBench', repo_type='dataset', revision=sys.argv[1], local_dir=sys.argv[2])" \
    "$BENCH_REVISION" "$RC/RoboCerebra_Bench"
fi

L=$RC/src/LIBERO/libero/libero; mkdir -p "$RC/libero_config"
cat > "$RC/libero_config/config.yaml" <<Y
benchmark_root: $L
bddl_files: $L/bddl_files
init_states: $L/init_files
datasets: $L/../datasets
assets: $L/assets
Y
cat > "$RC/env.sh" <<Y
source $RC/sim/bin/activate
export LIBERO_CONFIG_PATH=$RC/libero_config RC_BENCH=$RC/RoboCerebra_Bench
export MUJOCO_GL=egl PYOPENGL_PLATFORM=egl EGL_PLATFORM=surfaceless
Y
# The wheels' libraries sit in the cmeel prefix, off the loader's path.
cat > "$RC/hpp.sh" <<Y
source $RC/hpp/bin/activate
export LD_LIBRARY_PATH=$RC/hpp/lib/python3.11/site-packages/cmeel.prefix/lib:$RC/hpp/lib/python3.11/site-packages/cmeel.prefix/lib64
export RC_BENCH=$RC/RoboCerebra_Bench
Y
source "$RC/hpp.sh"
python -c "import pyhpp.manipulation, pinocchio, long_tamp; print('long_tamp', long_tamp.__file__, 'pinocchio', pinocchio.__version__)"
uv pip list -q --python "$RC/hpp/bin/python" | grep -i -E "hpp|pinocchio|coal|numpy|mujoco"
