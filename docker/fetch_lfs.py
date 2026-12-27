"""Replace Git LFS pointer files below a folder by the objects they name."""

import hashlib
import sys
from pathlib import Path

import requests

MEDIA = "https://media.githubusercontent.com/media/agimus-project/agimus-demos"
COMMIT = "5586a0ec98a3a90665e713677d2435a737debad5"


def fetch(url):
    for attempt in range(5):
        try:
            reply = requests.get(url, timeout=60)
            reply.raise_for_status()
            return reply.content
        except requests.RequestException as error:
            print(f"attempt {attempt + 1}: {error}")
    raise SystemExit(f"cannot download {url}")


def main():
    root = Path(sys.argv[1])
    for path in sorted([*root.rglob("*.pickle"), *root.rglob("*.ckpt")]):
        head = path.read_bytes()[:200]
        if not head.startswith(b"version https://git-lfs"):
            continue
        oid = head.split(b"sha256:")[1][:64].decode()
        data = fetch(f"{MEDIA}/{COMMIT}/{path.relative_to(root)}")
        if hashlib.sha256(data).hexdigest() != oid:
            raise SystemExit(f"checksum differs: {path}")
        path.write_bytes(data)
        print(f"{path.relative_to(root)}: {len(data)} bytes")


if __name__ == "__main__":
    main()
