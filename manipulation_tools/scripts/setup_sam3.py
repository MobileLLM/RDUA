"""Download the pinned, gated SAM3 checkpoint using HF_TOKEN or cached HF login."""
import argparse
import hashlib
import json
from pathlib import Path

from manipulation_tools.server.config import load_paths


def main():
    from huggingface_hub import hf_hub_download
    from huggingface_hub.errors import GatedRepoError

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True, type=Path)
    args = parser.parse_args()
    paths = load_paths(args.config)
    project = Path(__file__).resolve().parents[1]
    entry = json.loads((project / 'backends.json').read_text())['sam3']
    destination = paths.data_dir / 'checkpoints/sam3'
    try:
        checkpoint = Path(hf_hub_download(repo_id=entry['checkpoint_repo'],
            filename='sam3.pt', revision=entry['checkpoint_revision'], local_dir=destination))
    except GatedRepoError:
        parser.exit(1, 'SAM3 access required: request access to facebook/sam3, then set HF_TOKEN '
            'in the launching environment or run hf auth login. Do not paste tokens into chat.\n')
    with checkpoint.open('rb') as stream:
        checksum = hashlib.file_digest(stream, 'sha256').hexdigest()
    provenance = {'repo': entry['checkpoint_repo'], 'revision': entry['checkpoint_revision'],
        'sha256': checksum, 'checkpoint': str(checkpoint)}
    (destination / 'provenance.json').write_text(json.dumps(provenance, indent=4) + '\n')
    print(json.dumps(provenance, indent=4))


if __name__ == '__main__':
    main()
