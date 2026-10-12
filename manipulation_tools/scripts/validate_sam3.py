"""Run real checkpoint-backed image/text segmentation and save masks and a report."""
import argparse
import base64
import json
from pathlib import Path
import time

from manipulation_tools.backends.sam3 import Sam3Backend
from manipulation_tools.contracts import Sam3Request
from manipulation_tools.server.config import load_paths, load_runtime


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True, type=Path)
    parser.add_argument('--image', required=True, type=Path)
    parser.add_argument('--text', required=True)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    backend = Sam3Backend(load_paths(args.config), load_runtime(args.config))
    request = Sam3Request(image=base64.b64encode(args.image.read_bytes()).decode('ascii'), text=args.text)
    started = time.monotonic()
    result = backend.segment(request)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    for index, obj in enumerate(result['objects']):
        mask = args.output.with_name(f'{args.output.stem}-mask-{index}.png')
        mask.write_bytes(base64.b64decode(obj.pop('mask')))
        obj['mask_path'] = str(mask)
    result.update(versions=backend.versions, elapsed_seconds=time.monotonic() - started)
    args.output.write_text(json.dumps(result, indent=4) + '\n')
    print(f"SAM3 returned {len(result['objects'])} objects; report: {args.output}")


if __name__ == '__main__':
    main()
