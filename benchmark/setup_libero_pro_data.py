"""Download checksum-verified LIBERO-Pro suite assets; requires only Python 3."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import hashlib
import json
from pathlib import Path, PurePosixPath
import time
from urllib.request import urlopen


ROOT = Path(__file__).resolve().parents[1]
DATASET = "zhouxueyang/LIBERO-Pro"
REVISION = "c86fc3b8293185a6f373677018ff3e37f8391602"
BASE_URL = f"https://huggingface.co/datasets/{DATASET}/resolve/{REVISION}"


def fetch_url(url):
    for attempt in range(4):
        try:
            with urlopen(url, timeout=60) as response:
                if response.headers.get("Link"):
                    raise ValueError("Dataset listing is paginated; update the setup script")
                return response.read()
        except OSError:
            if attempt == 3:
                raise
            time.sleep(2 ** attempt)


def fetch(path):
    return fetch_url(f"{BASE_URL}/{path}")


def digest(content, algorithm):
    if algorithm == "git-sha1":
        return hashlib.sha1(f"blob {len(content)}\0".encode() + content).hexdigest()
    return hashlib.sha256(content).hexdigest()


def install_file(destination, path, checksum, algorithm):
    target = destination / path
    if target.is_file() and digest(target.read_bytes(), algorithm) == checksum:
        return False
    content = fetch(path)
    if digest(content, algorithm) != checksum:
        raise ValueError(f"Checksum mismatch: {path}")
    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = target.with_name(target.name + ".part")
    temporary.write_bytes(content)
    temporary.replace(target)
    return True


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-root", type=Path, default=ROOT / ".cache/data/libero-pro-data")
    args = parser.parse_args(argv)
    destination = args.data_root.expanduser().absolute()
    manifest = fetch("SHA256SUMS.txt")
    checksums = {}
    for line in manifest.decode().splitlines():
        checksum, path = line.split(maxsplit=1)
        checksums[path.removeprefix("*")] = checksum
    listing = json.loads(fetch_url(
        f"https://huggingface.co/api/datasets/{DATASET}/tree/{REVISION}?recursive=true&limit=1000"
    ))
    assets = []
    for entry in listing:
        if entry["type"] != "file":
            continue
        path = entry["path"]
        parts = PurePosixPath(path).parts
        # Registered suites use <kind>/<suite>/<file>. The newer nested
        # seven-case extension needs an integration absent from our submodule.
        if (len(parts) == 3 and parts[0] in ("bddl_files", "init_files")
                and parts[1].startswith("libero_") and ".." not in parts):
            # The published SHA256SUMS covers only the newer extension and
            # base states. Verify legacy variants against their Git blob IDs.
            checksum = checksums.get(path) or entry.get("lfs", {}).get("oid")
            algorithm = "sha256" if checksum else "git-sha1"
            assets.append((path, checksum or entry["oid"], algorithm))
    if not assets:
        raise ValueError("Dataset checksum manifest contains no suite assets")
    print(f"Verifying {len(assets)} assets at {destination}", flush=True)
    downloaded = 0
    with ThreadPoolExecutor(max_workers=8) as executor:
        futures = [executor.submit(install_file, destination, path, checksum, algorithm)
                   for path, checksum, algorithm in assets]
        for completed, future in enumerate(as_completed(futures), 1):
            downloaded += future.result()
            if completed % 40 == 0 or completed == len(futures):
                print(f"Verified {completed}/{len(futures)}", flush=True)
    (destination / "SHA256SUMS.txt").write_bytes(manifest)
    (destination / "suite_checksums.json").write_text(json.dumps(assets, indent=4) + "\n")
    (destination / "README.md").write_bytes(fetch("README.md"))
    (destination / "dataset_revision.txt").write_text(f"{DATASET}\n{REVISION}\n")
    print(f"Ready: {downloaded} downloaded, {len(assets) - downloaded} already verified.")


if __name__ == "__main__":
    main()
