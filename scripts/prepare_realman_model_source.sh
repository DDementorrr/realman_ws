#!/usr/bin/env bash
# 兼容旧准备命令；只校验持久模型，不再创建指向多机型归档的链接。
set -euo pipefail
realman_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec python3 "$realman_root/scripts/sync_controller_model.py" --check
