#!/usr/bin/env bash
# Compatibility entrypoint for the unified workspace build.
set -eo pipefail
exec bash "$(dirname "${BASH_SOURCE[0]}")/../scripts/build_workspace.sh" "$@"
