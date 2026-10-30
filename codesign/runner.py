"""Run task-specific codesign: uv run python -m codesign.runner --help."""

from __future__ import annotations

import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import sys
import threading
from uuid import uuid4

if __package__ in {None, ''}:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


def main():
    """Launch the design agent and retain its live viewer until interrupted."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--suite', '--task-suite', required=True)
    parser.add_argument('--task', required=True)
    parser.add_argument('--layout', required=True)
    parser.add_argument('--style', required=True)
    parser.add_argument('--output', type=Path,
                        help='Output directory (default: .log/codesign/{suite}/{datetime}-{uuid})')
    parser.add_argument('--manipulation-url', default='',
                        help='Optional cuRobo manipulation server (shared filesystem); empty uses local IK')
    parser.add_argument('--model', help='Vision-capable Responses API model')
    parser.add_argument('--critic-model', help='Critic model (defaults to the designer model)')
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8080)
    parser.add_argument('--image-size', type=int, default=768)
    parser.add_argument('--max-turns', type=int, default=20,
                        help='Generation budget; evaluates three new designs per turn')
    parser.add_argument('--max-robots', type=int, default=4)
    parser.add_argument('--max-modules', type=int, default=120)
    parser.add_argument('--max-output-tokens', type=int, default=12000)
    parser.add_argument('--timeout', type=float, default=180)
    parser.add_argument('--reasoning-effort', choices=['none', 'minimal', 'low', 'medium', 'high', 'xhigh'])
    parser.add_argument('--preview-only', action='store_true', help='Inspect task without making API requests')
    parser.add_argument('--exit-on-complete', action='store_true', help='Close viewer when run ends')
    args = parser.parse_args()
    if not args.preview_only and not args.model:
        parser.error('--model is required unless --preview-only is set')
    if min(args.image_size, args.max_turns, args.max_robots, args.max_modules, args.max_output_tokens, args.timeout) <= 0:
        parser.error('Budgets, image size, and timeout must be positive')
    if args.output is None:
        run_id = f'{datetime.now():%Y%m%d-%H%M%S}-{uuid4()}'
        args.output = Path('.log') / 'codesign' / args.suite / run_id
    if args.output.exists() and any(args.output.iterdir()):
        parser.error('Choose an empty output directory to preserve previous runs')
    args.output = args.output.resolve()
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / 'run.json').write_text(json.dumps(vars(args), default=str, indent=2))
    os.environ.setdefault('MUJOCO_GL', 'egl')
    from dotenv import load_dotenv
    load_dotenv()
    from codesign.viewer import DesignViewer
    from codesign.tools import DesignTools
    from codesign.agents.client import DesignAgent
    viewer = DesignViewer(args.output, args.host, args.port)
    tools = None
    failed = False
    print(f'Codesign viewer: http://{args.host}:{viewer.port}', flush=True)
    try:
        tools = DesignTools(args, viewer)
        cameras = tools.camera_names
        images = [image for camera in cameras for image in tools.view(camera)['images']]
        if not images:
            images = tools.view('overview')['images']
        viewer.event('task_loaded', context=tools.context, regions=tools.regions(),
                     images=images, camera_names=cameras)
        if not args.preview_only:
            result = DesignAgent(args, tools, viewer).run(
                initial_result=dict(images=images, camera_names=cameras, revision=tools.loaded_revision))
            viewer.event('completed', **result)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        failed = True
        viewer.event('run_error', error=f'{type(exc).__name__}: {exc}')
        print(f'Codesign failed: {exc}', file=sys.stderr, flush=True)
    try:
        if not args.exit_on_complete:
            print('Viewer remains available. Press Ctrl+C to exit.', flush=True)
            threading.Event().wait()
    except KeyboardInterrupt:
        pass
    finally:
        if tools is not None:
            tools.close()
        viewer.close()
    if failed:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
