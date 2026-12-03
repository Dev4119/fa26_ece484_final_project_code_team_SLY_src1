#!/usr/bin/env bash
# Called after the Humble, driver and project overlays have been loaded by e4.sh.
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
base=/usr/bin/python3
target="${SLY_GPU_ENV:-${XDG_DATA_HOME:-$HOME/.local/share}/sly-gem07/cu128-py310}"
[[ "$target" = /* && ! -L "$target" ]] || { echo 'SLY_GPU_ENV must be an absolute project directory.' >&2; exit 1; }
"$base" -c 'import platform, sys; sys.exit(0 if sys.version_info[:2] == (3, 10) and platform.machine() == "x86_64" else "Expected GEM07 x86_64 / Python 3.10")'
export PYTHONNOUSERSITE=1
mkdir -p -- "$(dirname -- "$target")"
exec 9>"$target.install.lock"
flock -n 9 || { echo 'Another GPU installation is in progress.' >&2; exit 1; }
if mkdir -- "$target" 2>/dev/null; then
  touch "$target/.sly-cu128"
elif [[ ! -f "$target/.sly-cu128" ]]; then
  echo "Existing unmanaged directory: $target. Choose another SLY_GPU_ENV." >&2
  exit 1
fi
umask 077
exec > >(tee "$target/repair.log") 2>&1
echo "GEM07 private inference environment: $target"
py="$target/bin/python"
if [[ ! -f "$target/.installed" ]]; then
  "$base" -I -m venv --without-pip "$target"
  pip=("$py" -Im pip)
  if ! "${pip[@]}" --version >/dev/null 2>&1 && ! "$py" -Im ensurepip --upgrade; then
    # Ubuntu can omit ensurepip on shared machines. pip's official zip application
    # installs into the invoking venv without changing the system Python.
    curl --fail --location --retry 2 https://bootstrap.pypa.io/pip/pip.pyz -o "$target/pip.pyz"
    pip=("$py" -I "$target/pip.pyz")
  fi
  wheels=https://download.pytorch.org/whl/cu128
  "${pip[@]}" --isolated --require-virtualenv install --no-cache-dir --index-url https://pypi.org/simple \
    "$wheels/torch-2.7.1%2Bcu128-cp310-cp310-manylinux_2_28_x86_64.whl" \
    "$wheels/torchvision-0.22.1%2Bcu128-cp310-cp310-manylinux_2_28_x86_64.whl" \
    'numpy==1.26.4' 'opencv-python==4.10.0.84' 'ultralytics==8.3.203'
  "${pip[@]}" --isolated check
  # Humble's apt-provided Python dependencies are available behind the venv wheels.
  echo /usr/lib/python3/dist-packages > "$target/lib/python3.10/site-packages/gem07_ros_apt.pth"
  touch "$target/.installed"
fi
export SLY_GPU_ENV="$target"
for model in v3 night; do
  "$base" "$root/scripts/e4_session.py" --preflight --device cuda-private --model "$model"
done
echo 'GEM07_GPU_READY: start the session with --device cuda-private'
