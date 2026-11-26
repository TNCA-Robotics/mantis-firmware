#!/usr/bin/env bash
set -euo pipefail

# 在隔离的 Python 环境中运行随包附带的刷写模块。
unset PYTHONHOME PYTHONPATH
export PYTHONNOUSERSITE=1

release_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec python3 -I -S "$release_dir/flash.py" "$@"
