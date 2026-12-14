#!/usr/bin/env python3
"""Download public benchmark sequences for SLAMForge.

Usage:
    python3 tools/download_datasets.py tum fr1_xyz fr3_long_office_household
    python3 tools/download_datasets.py euroc MH_01_easy V1_01_easy
    python3 tools/download_datasets.py euroc all
    python3 tools/download_datasets.py --list

Sequences are extracted under the data directory (--data-dir, $SLAMFORGE_DATA
or ./datasets) with only what monocular evaluation needs: the left or RGB
images, their timestamps and the ground truth.  Downloads resume after an
interruption and use several connections in parallel.

EuRoC is served as one zip per environment (up to 12.7 GB) that contains a zip
per sequence; only the bytes of the requested sequence's zip are fetched.
KITTI odometry requires registration on its website: see docs/benchmarks.md.
"""

from __future__ import annotations

import argparse
import http.client
import json
import shutil
import struct
import sys
import tarfile
import threading
import time
import urllib.error
import urllib.request
import zipfile
import zlib
from pathlib import Path

from dataset_registry import (
    DATASETS,
    EUROC_API,
    EUROC_ARCHIVES,
    EUROC_HANDLE,
    LICENSES,
    TUM_URL,
    Sequence,
    canonical_name,
    default_data_dir,
    locate,
    tum_camera,
)

USER_AGENT = "dataset-download/1.0"
CHUNK = 1 << 20
RETRIES = 8


def _request(url: str, start: int | None = None, end: int | None = None, timeout: float = 60):
    headers = {"User-Agent": USER_AGENT}
    if start is not None:
        headers["Range"] = f"bytes={start}-{'' if end is None else end}"
    return urllib.request.urlopen(urllib.request.Request(url, headers=headers), timeout=timeout)


def _get_json(url: str) -> dict:
    with _request(url) as response:
        return json.load(response)


def resolve(url: str) -> tuple[str, int]:
    """Follow redirects; return the final URL and the file size."""
    with _request(url, 0, 0) as response:
        content_range = response.headers.get("Content-Range")
        if response.status != 206 or not content_range:
            raise RuntimeError(f"{url} does not support ranged downloads")
        return response.geturl(), int(content_range.rsplit("/", 1)[1])


class Progress:
    def __init__(self, label: str, total: int, done: int = 0):
        self.label, self.total, self.done = label, total, done
        self.lock = threading.Lock()
        self.start_time = self.last_print = time.monotonic()
        self.start_done = done

    def add(self, count: int) -> None:
        with self.lock:
            self.done += count
            now = time.monotonic()
            if now - self.last_print >= 30 or self.done >= self.total:
                self.last_print = now
                rate = (self.done - self.start_done) / max(now - self.start_time, 1e-6)
                print(f"  {self.label}: {self.done / 1e9:.2f} / {self.total / 1e9:.2f} GB "
                      f"({rate / 1e6:.1f} MB/s)", flush=True)


def _fetch_range(url: str, start: int, end: int, dest: Path, progress: Progress) -> None:
    """Download bytes [start, end] of url into dest, resuming from dest's size."""
    expected = end - start + 1
    for attempt in range(1, RETRIES + 1):
        have = dest.stat().st_size if dest.exists() else 0
        if have == expected:
            return
        if have > expected:  # left over from a different download: start again
            dest.unlink()
            have = 0
        try:
            with _request(url, start + have, end, timeout=120) as response, \
                    dest.open("ab") as out:
                if response.status != 206:
                    raise RuntimeError(f"expected a partial response, got HTTP {response.status}")
                while chunk := response.read(CHUNK):
                    out.write(chunk)
                    progress.add(len(chunk))
        except (OSError, urllib.error.URLError, http.client.HTTPException) as error:
            if attempt == RETRIES:
                raise
            delay = min(60, 2 ** attempt)
            print(f"  retrying {dest.name} in {delay} s: {error}", flush=True)
            time.sleep(delay)
    if dest.stat().st_size != expected:
        raise RuntimeError(f"{dest} has {dest.stat().st_size} bytes, expected {expected}")


def download(url: str, dest: Path, offset: int, length: int, connections: int) -> None:
    """Save bytes [offset, offset + length) of url as dest, in parallel segments."""
    if dest.exists() and dest.stat().st_size == length:
        return
    connections = max(1, min(connections, length // (64 * CHUNK) + 1))
    bounds = [offset + length * i // connections for i in range(connections + 1)]
    parts = [dest.with_name(f"{dest.name}.{connections}x{i}.part") for i in range(connections)]
    done = sum(p.stat().st_size for p in parts if p.exists())
    progress = Progress(dest.name, length, done)
    errors: list[BaseException] = []

    def worker(index: int) -> None:
        try:
            _fetch_range(url, bounds[index], bounds[index + 1] - 1, parts[index], progress)
        except BaseException as error:  # reported by the main thread
            errors.append(error)

    threads = [threading.Thread(target=worker, args=(i,)) for i in range(connections)]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()
    if errors:
        raise errors[0]
    tmp = dest.with_name(dest.name + ".tmp")
    with tmp.open("wb") as out:
        for part in parts:
            with part.open("rb") as src:
                shutil.copyfileobj(src, out, CHUNK)
    tmp.replace(dest)
    for part in parts:
        part.unlink()


class _RangeReader:
    """Seekable read-only view of a remote file, enough for zipfile's directory reads."""

    def __init__(self, url: str):
        self.pos = 0
        self.url, self.size = resolve(url)

    def seekable(self) -> bool:
        return True

    def tell(self) -> int:
        return self.pos

    def seek(self, offset: int, whence: int = 0) -> int:
        self.pos = {0: offset, 1: self.pos + offset, 2: self.size + offset}[whence]
        return self.pos

    def read(self, count: int = -1) -> bytes:
        if count is None or count < 0:
            count = self.size - self.pos
        count = min(count, self.size - self.pos)
        if count <= 0:
            return b""
        with _request(self.url, self.pos, self.pos + count - 1) as response:
            data = response.read()
        self.pos += len(data)
        return data


def _euroc_archive_url(room: str) -> str:
    item = _get_json(f"{EUROC_API}/pid/find?id={EUROC_HANDLE}")
    bundles = _get_json(item["_links"]["bundles"]["href"])["_embedded"]["bundles"]
    original = next(b for b in bundles if b["name"] == "ORIGINAL")
    bitstreams = _get_json(original["_links"]["bitstreams"]["href"] + "?size=100")
    for bitstream in bitstreams["_embedded"]["bitstreams"]:
        if bitstream["name"] == f"{room}.zip":
            return bitstream["_links"]["content"]["href"]
    raise RuntimeError(f"{room}.zip not found in the EuRoC record (doi:10.3929/ethz-b-000690084)")


def member_data_offset(reader, info: zipfile.ZipInfo) -> int:
    """Offset of a zip member's (compressed) data, after its local file header."""
    reader.seek(info.header_offset)
    header = reader.read(30)
    if header[:4] != b"PK\x03\x04":
        raise RuntimeError(f"bad local header for {info.filename}")
    name_length, extra_length = struct.unpack("<HH", header[26:30])
    return info.header_offset + 30 + name_length + extra_length


def inflate_member(src: Path, dest: Path, method: int, expected_crc: int,
                   expected_size: int) -> None:
    """Decompress a zip member's raw data and check its CRC-32 and size."""
    decompressor = zlib.decompressobj(-15) if method == zipfile.ZIP_DEFLATED else None
    if method not in (zipfile.ZIP_DEFLATED, zipfile.ZIP_STORED):
        raise RuntimeError(f"unsupported zip compression method {method}")
    crc, size = 0, 0
    tmp = dest.with_name(dest.name + ".tmp")
    with src.open("rb") as inp, tmp.open("wb") as out:
        while chunk := inp.read(CHUNK):
            data = decompressor.decompress(chunk) if decompressor else chunk
            crc, size = zlib.crc32(data, crc), size + len(data)
            out.write(data)
        if decompressor:
            tail = decompressor.flush()
            crc, size = zlib.crc32(tail, crc), size + len(tail)
            out.write(tail)
    if crc != expected_crc or size != expected_size:
        tmp.unlink()
        raise RuntimeError(f"{dest.name}: checksum mismatch; delete {src} and retry")
    tmp.replace(dest)


def _ensure_absent(seq: Sequence) -> None:
    """Refuse to overwrite a sequence directory that exists but is incomplete."""
    if seq.root.exists():
        missing = ", ".join(str(p.relative_to(seq.root)) for p in seq.missing())
        raise RuntimeError(f"{seq.root} is incomplete (no {missing}); remove it and run again")


def _staging_dir(final: Path) -> Path:
    """An empty directory next to ``final`` to extract into before moving it into place."""
    staging = final.parent / f".partial-{final.name}"
    if staging.exists():
        shutil.rmtree(staging)  # left behind by an interrupted extraction
    staging.mkdir(parents=True)
    return staging


def _publish(seq: Sequence, extracted: Path) -> None:
    """Move a completely extracted sequence from ``extracted`` to ``seq.root``.

    Extraction happens elsewhere first, so an interrupted run never leaves a
    partial sequence that a later run would take for a complete one.
    """
    needed = [p.relative_to(seq.root) for p in (seq.images, seq.timestamps, seq.groundtruth)]
    missing = [str(p) for p in needed if not (extracted / p).exists()]
    if missing:
        raise RuntimeError(f"the archive of {seq.name} has no {', '.join(missing)}")
    extracted.replace(seq.root)


def download_euroc(name: str, data_dir: Path, connections: int, keep: bool) -> None:
    seq = locate("euroc", name, data_dir)
    if not seq.missing():
        print(f"euroc/{name}: already present")
        return
    _ensure_absent(seq)
    room = EUROC_ARCHIVES[name[:2]]
    print(f"euroc/{name}: locating {room}.zip", flush=True)
    remote = _RangeReader(_euroc_archive_url(room))
    url = remote.url
    info = zipfile.ZipFile(remote).getinfo(f"{room}/{name}/{name}.zip")
    data_offset = member_data_offset(remote, info)

    downloads = data_dir / ".downloads"
    downloads.mkdir(parents=True, exist_ok=True)
    packed = downloads / f"{name}.zip.packed"
    inner = downloads / f"{name}.zip"
    if not inner.exists():
        download(url, packed, data_offset, info.compress_size, connections)
        inflate_member(packed, inner, info.compress_type, info.CRC, info.file_size)
        packed.unlink()

    wanted = ("mav0/cam0/", "mav0/state_groundtruth_estimate0/", "mav0/body.yaml")
    with zipfile.ZipFile(inner) as archive:
        members = [m for m in archive.namelist() if m.startswith(wanted)]
        if not members:
            raise RuntimeError(f"unexpected layout in {inner.name}: {archive.namelist()[:5]}")
        print(f"euroc/{name}: extracting {len(members)} files", flush=True)
        staging = _staging_dir(seq.root)
        for member in members:
            archive.extract(member, staging)
    _publish(seq, staging)
    if not keep:
        inner.unlink()
    print(f"euroc/{name}: done -> {seq.root}")


def _safe_member(member: tarfile.TarInfo) -> bool:
    path = Path(member.name)
    return (member.isfile() or member.isdir()) and not path.is_absolute() and ".." not in path.parts


def extract_tum(archive_path: Path, seq: Sequence) -> None:
    """Extract the RGB images, their timestamps and the ground truth of a TUM archive."""
    prefix = seq.root.name + "/"
    wanted = tuple(prefix + p for p in ("rgb/", "rgb.txt", "groundtruth.txt"))
    staging = _staging_dir(seq.root)
    with tarfile.open(archive_path, "r:gz") as archive:
        for member in archive:
            if member.name.startswith(wanted) and _safe_member(member):
                if hasattr(tarfile, "data_filter"):
                    archive.extract(member, staging, filter="data")
                else:
                    archive.extract(member, staging)
    _publish(seq, staging / seq.root.name)
    staging.rmdir()


def download_tum(name: str, data_dir: Path, connections: int, keep: bool) -> None:
    seq = locate("tum", name, data_dir)
    if not seq.missing():
        print(f"tum/{name}: already present")
        return
    _ensure_absent(seq)
    url = TUM_URL.format(camera=tum_camera(name), name=name)
    downloads = data_dir / ".downloads"
    downloads.mkdir(parents=True, exist_ok=True)
    archive_path = downloads / f"rgbd_dataset_{name}.tgz"
    print(f"tum/{name}: downloading {url}", flush=True)
    final_url, size = resolve(url)
    download(final_url, archive_path, 0, size, connections)

    print(f"tum/{name}: extracting", flush=True)
    extract_tum(archive_path, seq)
    if not keep:
        archive_path.unlink()
    print(f"tum/{name}: done -> {seq.root}")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("dataset", nargs="?", choices=["euroc", "tum"])
    parser.add_argument("sequences", nargs="*", help="sequence names, or 'all'")
    parser.add_argument("--data-dir", type=Path, default=default_data_dir(),
                        help="destination (default: $SLAMFORGE_DATA or ./datasets)")
    parser.add_argument("--connections", type=int, default=4,
                        help="parallel connections per download (default: 4)")
    parser.add_argument("--keep-archives", action="store_true",
                        help="keep the downloaded archives after extraction")
    parser.add_argument("--list", action="store_true", help="list known sequences and exit")
    args = parser.parse_args()

    if args.list or not args.dataset:
        for dataset, sequences in DATASETS.items():
            print(f"{dataset} ({LICENSES[dataset]}):\n  " + " ".join(sequences))
        print("\nKITTI odometry requires registration; see docs/benchmarks.md.")
        return 0 if args.list else 2
    if not args.sequences:
        parser.error("name at least one sequence, or 'all'")

    names = DATASETS[args.dataset] if args.sequences == ["all"] else \
        [canonical_name(args.dataset, s) for s in args.sequences]
    fetch = download_euroc if args.dataset == "euroc" else download_tum
    print(f"License: {LICENSES[args.dataset]}")
    failed = []
    for name in names:
        try:
            fetch(name, args.data_dir, args.connections, args.keep_archives)
        except (OSError, RuntimeError, KeyError, zipfile.BadZipFile, tarfile.TarError,
                urllib.error.URLError, http.client.HTTPException) as error:
            print(f"{args.dataset}/{name}: FAILED: {error}", file=sys.stderr)
            failed.append(name)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
