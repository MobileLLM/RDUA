#!/usr/bin/env bash
# Run the local Workspace Editor development server from the repository root.

set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
editor_dir="$repo_root/tools/workspace_editor"

if [[ ! -d "$editor_dir/node_modules" ]]; then
    echo "Workspace Editor dependencies are missing; installing them first..."
    (cd "$editor_dir" && npm ci)
fi

export SWARMAGENT_ROOT="${SWARMAGENT_ROOT:-$repo_root}"
cd "$editor_dir"
exec npm run dev -- "$@"
