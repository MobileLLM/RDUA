#!/usr/bin/env bash
# Run the local Robot Editor development server from the repository root.

set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
editor_dir="$repo_root/tools/robot_editor"

if [[ ! -d "$editor_dir/node_modules" ]]; then
    echo "Robot Editor dependencies are missing; installing them first..."
    (cd "$editor_dir" && npm ci)
fi

export SWARMAGENT_ROOT="${SWARMAGENT_ROOT:-$repo_root}"
# The supplement installs the simulator into its environment one level above.
if [[ -z "${SWARMAGENT_PYTHON:-}" && -x "$SWARMAGENT_ROOT/../.venv/bin/python" ]] && [[ -f "$SWARMAGENT_ROOT/../pyproject.toml" ]]; then
    export SWARMAGENT_PYTHON="$(cd "$SWARMAGENT_ROOT/.." && pwd)/.venv/bin/python"
fi

cd "$editor_dir"
exec npm run dev -- "$@"
