"""Refresh tracked camera PNGs for workspace variants and their task scenes."""

from __future__ import annotations

import argparse

from .catalog import discover_catalogue
from .scenes import SceneBuilder


def main() -> None:
    """Render all compatible scenes, or filter by workspace and task identifiers."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workspace", help="numbered workspace package or logical workspace type")
    parser.add_argument("--task", help="task ID, or suite/task ID; omit to refresh the workspace and all its tasks")
    parser.add_argument("--layout", help="limit to an authored layout ID")
    parser.add_argument("--style", help="limit to an authored style ID")
    parser.add_argument("--width", type=int, default=960)
    parser.add_argument("--force", action="store_true", help="refresh even when source files have not changed")
    args = parser.parse_args()
    if not 64 <= args.width <= 4096:
        parser.error("width must be 64–4096")
    catalogue = discover_catalogue()
    entries = [entry for entry in catalogue["workspaces"]
               if not args.workspace or args.workspace in {entry["id"], entry["workspace_type"]}]
    if not entries:
        parser.error("No matching workspace")
    failures = list(catalogue["errors"])
    count = 0
    builder = SceneBuilder(args.width)
    try:
        for entry in entries:
            selected_tasks = [task for task in entry["tasks"]
                              if not args.task or args.task in {task["id"], f"{task['suite']}/{task['id']}"}]
            scenes = selected_tasks if args.task else [None, *selected_tasks]
            for layout, styles in entry["compatible_styles"].items():
                if args.layout and args.layout != layout:
                    continue
                for style in styles:
                    if args.style and args.style != style:
                        continue
                    for task in scenes:
                        label = f"{entry['id']}/{layout}/{style}/{task['id'] if task else 'workspace'}"
                        try:
                            result = builder.build(entry, layout, style, task, force=args.force, include_viewer=False)
                            print(f"Rendered {label}: {len(result['cameras'])} camera(s)", flush=True)
                            count += 1
                        except Exception as exc:
                            failures.append(f"{label}: {exc}")
                            print(f"FAILED {failures[-1]}", flush=True)
    finally:
        builder.close()
    if not count and not failures:
        parser.error("No scenes match the supplied task/layout/style filters")
    print(f"Refreshed {count} scenes; {len(failures)} errors.", flush=True)
    if failures:
        for failure in failures:
            print(failure)
        raise SystemExit(1)


if __name__ == "__main__":
    main()
