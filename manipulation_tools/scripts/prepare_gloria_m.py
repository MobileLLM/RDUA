"""Prepare and register Gloria M from the bundled embodiment assets."""
import argparse
import json
from pathlib import Path
from manipulation_tools.server.config import load_paths
from manipulation_tools.preprocessing.gloria import prepare, register


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--source-dir', type=Path)
    parser.add_argument('--output-dir', type=Path)
    parser.add_argument('--no-register', action='store_true')
    args = parser.parse_args()
    paths = load_paths(args.config)
    output = (args.output_dir or paths.data_dir / 'grippers/generated/gloria_m').resolve()
    metadata = prepare(args.source_dir or paths.gloria_source, output)
    if not args.no_register:
        register(output, paths.data_dir / 'grippers/gripper_descriptions', paths.data_dir / 'grippers/registry.json')
    print(json.dumps({'gripper_id': metadata['id'], 'bundle': str(output), 'fingerprint': metadata['fingerprint'],
                      'native_registration': not args.no_register}, indent=4))


if __name__ == '__main__':
    main()
