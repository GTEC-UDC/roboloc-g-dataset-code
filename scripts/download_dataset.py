#!/usr/bin/env python3
"""Download RoboLoc-G v3 files and their Zenodo description."""

import argparse
import hashlib
import json
import re
import shutil
import subprocess
import sys
from pathlib import Path, PurePosixPath, PureWindowsPath
from urllib.parse import urlparse
from urllib.request import Request, urlopen
from zipfile import BadZipFile, ZipFile

RECORD_ID = 24752871
RECORD_DOI = f"10.5281/zenodo.{RECORD_ID}"
RECORD_URL = f"https://zenodo.org/api/records/{RECORD_ID}"
DEFAULT_FILES = (
    "GANTRY_LINUX_CNC.zip",
    "GANTRY_MEASUREMENTS.zip",
    "GROUND_TRUTH.zip",
    "GROUND_TRUTH_CORRECTED.zip",
    "OPTITRACK_CALIBRATION.zip",
    "OPTITRACK_MEASUREMENTS_CSV.zip",
    "SENSORS_MEASUREMENTS_CSV.zip",
)
DEFAULT_DEST = Path(__file__).resolve().parents[1] / "data" / "roboloc-g"
CHUNK_SIZE = 1024 * 1024
PROGRESS_INTERVAL_BYTES = 50 * CHUNK_SIZE
DESCRIPTION_HTML = "DESCRIPTION.html"
DESCRIPTION_MARKDOWN = "DESCRIPTION.md"


def display_size(size):
    return f"{size / 1e3:.1f} kB" if size < 1e6 else f"{size / 1e6:.1f} MB"


def request(url, offset=0):
    headers = {"User-Agent": "roboloc-g-dataset-code-downloader/1.0"}
    if offset:
        headers["Range"] = f"bytes={offset}-"
    return Request(url, headers=headers)


def fetch_record():
    with urlopen(request(RECORD_URL), timeout=60) as response:
        record = json.load(response)
    if record.get("id") != RECORD_ID or record.get("doi") != RECORD_DOI:
        raise ValueError("Zenodo returned an unexpected record")
    return record


def files_from_record(record):
    files = {}
    for item in record["files"]:
        name = item["key"]
        checksum = item["checksum"]
        url = item["links"]["self"]
        parsed = urlparse(url)
        if (
            name != Path(name).name
            or name in (".", "..")
            or not re.fullmatch(r"md5:[0-9a-f]{32}", checksum)
            or parsed.scheme != "https"
            or parsed.hostname != "zenodo.org"
            or not parsed.path.startswith(f"/api/records/{RECORD_ID}/files/")
            or not parsed.path.endswith("/content")
        ):
            raise ValueError(f"Unexpected file metadata from Zenodo: {name}")
        files[name] = {
            "url": url,
            "size": int(item["size"]),
            "md5": checksum.split(":", 1)[1],
        }
    if not files:
        raise ValueError("Zenodo returned no files")
    return files


def save_description(record, dest):
    metadata = record["metadata"]
    description = metadata.get("description")
    if not isinstance(description, str) or not description.strip():
        raise ValueError("Zenodo record has no description")

    target = dest / DESCRIPTION_HTML
    target.write_text(description, encoding="utf-8")
    print(f"Saved description: {target}", flush=True)

    pandoc = shutil.which("pandoc")
    if pandoc:
        markdown = dest / DESCRIPTION_MARKDOWN
        temporary = dest / f"{DESCRIPTION_MARKDOWN}.part"
        command = [
            pandoc,
            "--from=html",
            "--to=gfm-raw_html",
            "--wrap=none",
            "--output",
            str(temporary),
            str(target),
        ]

        try:
            subprocess.run(
                command,
                check=True,
                capture_output=True,
                text=True,
            )
            title = metadata.get("title")
            if isinstance(title, str) and title.strip():
                heading = " ".join(title.split())
                body = temporary.read_text(encoding="utf-8").lstrip("\n")
                temporary.write_text(f"# {heading}\n\n{body}", encoding="utf-8")
        except (OSError, subprocess.CalledProcessError) as error:
            temporary.unlink(missing_ok=True)
            print(f"Could not convert description with Pandoc: {error}", file=sys.stderr)
        else:
            temporary.replace(markdown)
            print(f"Converted description: {markdown}", flush=True)


def md5_file(path):
    digest = hashlib.md5()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(CHUNK_SIZE), b""):
            digest.update(chunk)
    return digest.hexdigest()


def download(name, info, dest):
    target = dest / name
    partial = dest / f"{name}.part"

    if (
        target.exists()
        and target.stat().st_size == info["size"]
        and md5_file(target) == info["md5"]
    ):
        print(f"Already verified: {name}", flush=True)
        return

    offset = partial.stat().st_size if partial.exists() else 0
    if offset > info["size"]:
        partial.unlink()
        offset = 0
    elif offset == info["size"] and offset:
        if md5_file(partial) == info["md5"]:
            partial.replace(target)
            print(f"Verified: {target}", flush=True)
            return
        partial.unlink()
        offset = 0

    print(f"Downloading {name} ({display_size(info['size'])})...", flush=True)

    with urlopen(request(info["url"], offset), timeout=60) as response:
        if offset and response.status == 206:
            content_range = response.headers.get("Content-Range", "")
            if not content_range.startswith(f"bytes {offset}-"):
                raise ValueError(
                    f"Unexpected Content-Range for {name}: {content_range}"
                )
        elif response.status == 200:
            offset = 0  # The server ignored Range; restart this file.
        else:
            raise ValueError(f"Unexpected HTTP status for {name}: {response.status}")

        downloaded = offset
        next_report = ((offset // PROGRESS_INTERVAL_BYTES) + 1) * PROGRESS_INTERVAL_BYTES
        with partial.open("ab" if offset else "wb") as output:
            for chunk in iter(lambda: response.read(CHUNK_SIZE), b""):
                output.write(chunk)
                downloaded += len(chunk)
                if downloaded >= next_report:
                    print(
                        f"  {downloaded / 1e6:.0f}/{info['size'] / 1e6:.0f} MB",
                        flush=True,
                    )
                    next_report += PROGRESS_INTERVAL_BYTES

    if partial.stat().st_size != info["size"]:
        raise ValueError(
            f"Incomplete download for {name}; run the command again to resume"
        )

    if md5_file(partial) != info["md5"]:
        partial.unlink()
        raise ValueError(f"MD5 mismatch for {name}; partial file removed")

    partial.replace(target)
    print(f"Verified: {target}", flush=True)


def extract_zip(archive_path, dest):
    print(f"Extracting {archive_path.name}...", flush=True)
    with ZipFile(archive_path) as archive:
        for member in archive.infolist():
            path = PurePosixPath(member.filename)
            if (
                path.is_absolute()
                or PureWindowsPath(member.filename).drive
                or ".." in path.parts
                or "\\" in member.filename
            ):
                raise ValueError(f"Unsafe path in {archive_path.name}: {member.filename}")
        archive.extractall(dest)
    print(f"Extracted: {archive_path.name}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("files", nargs="*", help="Exact Zenodo filenames to download")
    parser.add_argument(
        "--list", action="store_true", help="List available files and sizes"
    )
    parser.add_argument(
        "--all", action="store_true", help="Download all files (about 2.1 GB)"
    )
    parser.add_argument(
        "--extract", action="store_true", help="Extract downloaded ZIP files"
    )
    parser.add_argument(
        "--description-only",
        action="store_true",
        help="Save the Zenodo description without downloading archives",
    )
    parser.add_argument(
        "--dest", type=Path, default=DEFAULT_DEST, help="Download directory"
    )
    args = parser.parse_args()

    if args.all and args.files:
        parser.error("use either --all or filenames")
    if args.description_only and (args.all or args.files or args.extract or args.list):
        parser.error("--description-only cannot be combined with file options")

    record = fetch_record()
    files = files_from_record(record)
    if args.list:
        for name, info in sorted(files.items()):
            print(f"{name:45} {display_size(info['size']):>10}")
        return

    if args.description_only:
        args.dest.mkdir(parents=True, exist_ok=True)
        save_description(record, args.dest)
        return

    selected = sorted(files) if args.all else (args.files or DEFAULT_FILES)
    missing = sorted(set(selected) - files.keys())
    if missing:
        parser.error(f"not in Zenodo record {RECORD_ID}: {', '.join(missing)}")
    args.dest.mkdir(parents=True, exist_ok=True)
    save_description(record, args.dest)
    for name in selected:
        download(name, files[name], args.dest)
        if args.extract and name.lower().endswith(".zip"):
            extract_zip(args.dest / name, args.dest)


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, KeyError, BadZipFile) as error:
        print(f"Error: {error}", file=sys.stderr)
        sys.exit(1)
