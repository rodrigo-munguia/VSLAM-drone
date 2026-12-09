#!/usr/bin/env python3
"""Resumable SharePoint downloads using browser session cookies (no rclone OAuth app).

Export cookies while logged into SharePoint in Firefox/Chrome (see README.md).
Uses SharePoint REST only (stdlib).
"""
from __future__ import annotations

import argparse
import http.cookiejar
import json
import os
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Tuple

DEFAULT_SITE = "https://softserveinc.sharepoint.com/sites/RAAGInternalProject-DroneAccelerator"
DEFAULT_FOLDER = (
    "/sites/RAAGInternalProject-DroneAccelerator/Shared Documents/"
    "datasets/ros2-uav-slam-dataset-1.0.0/ros2-uav-slam-datasets-20261207"
)
CHUNK = 8 * 1024 * 1024


def load_cookies(path: Path) -> http.cookiejar.MozillaCookieJar:
    jar = http.cookiejar.MozillaCookieJar(str(path))
    jar.load(ignore_discard=True, ignore_expires=True)
    return jar


def open_ctx(cookies: Path) -> urllib.request.OpenerDirector:
    jar = load_cookies(cookies)
    return urllib.request.build_opener(urllib.request.HTTPCookieProcessor(jar))


def _req(
    opener: urllib.request.OpenerDirector,
    url: str,
    *,
    headers: Optional[Dict[str, str]] = None,
) -> bytes:
    h = {
        "Accept": "application/json;odata=nometadata",
        "User-Agent": "EKF-MonoSLAM-dataset-sync/1.0",
    }
    if headers:
        h.update(headers)
    req = urllib.request.Request(url, headers=h)
    with opener.open(req, timeout=120) as resp:
        return resp.read()


def sp_get_json(opener: urllib.request.OpenerDirector, url: str) -> Dict[str, Any]:
    return json.loads(_req(opener, url).decode("utf-8"))


def list_children(
    opener: urllib.request.OpenerDirector, site: str, folder_server_rel: str
) -> Tuple[List[Dict[str, Any]], List[Dict[str, Any]]]:
    enc = urllib.parse.quote(folder_server_rel)
    base = f"{site.rstrip('/')}/_api/web/GetFolderByServerRelativePath(decodedurl='{enc}')"
    folders = sp_get_json(opener, f"{base}/Folders").get("value") or []
    files = sp_get_json(opener, f"{base}/Files").get("value") or []
    return folders, files


def download_file_resumable(
    opener: urllib.request.OpenerDirector,
    site: str,
    server_relative_url: str,
    dest: Path,
) -> None:
    dest.parent.mkdir(parents=True, exist_ok=True)
    enc = urllib.parse.quote(server_relative_url)
    url = f"{site.rstrip('/')}/_api/web/GetFileByServerRelativePath(decodedurl='{enc}')/$value"
    partial = dest.with_suffix(dest.suffix + ".part")
    start = partial.stat().st_size if partial.exists() else 0
    mode = "ab" if start else "wb"
    headers = {}
    if start > 0:
        headers["Range"] = f"bytes={start}-"
    req = urllib.request.Request(
        url,
        headers={
            "Accept": "*/*",
            "User-Agent": "EKF-MonoSLAM-dataset-sync/1.0",
            **headers,
        },
    )
    with opener.open(req, timeout=300) as resp:
        code = getattr(resp, "status", 200)
        if start > 0 and code not in (200, 206):
            partial.unlink(missing_ok=True)
            return download_file_resumable(opener, site, server_relative_url, dest)
        with open(partial, mode) as fh:
            while True:
                chunk = resp.read(CHUNK)
                if not chunk:
                    break
                fh.write(chunk)
    partial.rename(dest)


def sync_folder(
    opener: urllib.request.OpenerDirector,
    site: str,
    folder_server_rel: str,
    dest_root: Path,
    *,
    list_only: bool = False,
    max_depth: int = 99,
) -> None:
    folders, files = list_children(opener, site, folder_server_rel)
    for f in files:
        name = f.get("Name") or "unknown"
        sru = f.get("ServerRelativeUrl") or ""
        if not sru:
            continue
        out = dest_root / name
        if list_only:
            size = f.get("Length", "?")
            print(f"  file  {name}  ({size} bytes)")
            continue
        if out.exists() and out.stat().st_size == int(f.get("Length") or -1):
            print(f"  skip  {out}")
            continue
        print(f"  get   {out}")
        download_file_resumable(opener, site, sru, out)
    if max_depth <= 0:
        return
    for sub in folders:
        name = sub.get("Name") or ""
        sru = sub.get("ServerRelativeUrl") or ""
        if not name or not sru:
            continue
        if list_only:
            print(f"  dir   {name}/")
        sync_folder(
            opener,
            site,
            sru,
            dest_root / name,
            list_only=list_only,
            max_depth=max_depth - 1,
        )


def top_level_datasets(
    opener: urllib.request.OpenerDirector, site: str, root_folder: str
) -> List[str]:
    folders, _ = list_children(opener, site, root_folder)
    out = []
    for sub in folders:
        name = sub.get("Name") or ""
        sru = sub.get("ServerRelativeUrl") or ""
        if name and sru:
            out.append(sru)
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument(
        "--cookies",
        type=Path,
        default=Path.home() / ".config/sharepoint_cookies.txt",
        help="Netscape cookies.txt exported from browser",
    )
    ap.add_argument("--site", default=DEFAULT_SITE)
    ap.add_argument("--folder", default=DEFAULT_FOLDER, help="Server-relative folder path")
    ap.add_argument(
        "--dest",
        type=Path,
        default=Path("/media/rmung/DATA/ros2-uav-slam-datasets-20261207"),
    )
    ap.add_argument("--list-only", action="store_true")
    ap.add_argument("--only", help="Single top-level dataset folder name under --folder")
    args = ap.parse_args()

    if not args.cookies.is_file():
        print(
            f"Missing cookies file: {args.cookies}\n"
            "Export from browser while logged into SharePoint (see README.md).",
            file=sys.stderr,
        )
        return 1

    try:
        opener = open_ctx(args.cookies)
        _req(opener, f"{args.site.rstrip('/')}/_api/web")
    except urllib.error.HTTPError as e:
        print(f"SharePoint rejected session: HTTP {e.code} {e.reason}", file=sys.stderr)
        print("Re-export cookies after signing in on an enrolled device.", file=sys.stderr)
        return 1
    except Exception as e:
        print(f"Auth check failed: {e}", file=sys.stderr)
        return 1

    datasets = top_level_datasets(opener, args.site, args.folder)
    if not datasets:
        print("No subfolders found (check --folder path or cookies).", file=sys.stderr)
        return 1

    print(f"Found {len(datasets)} dataset folder(s):")
    for sru in datasets:
        print(f"  - {Path(sru).name}")
    print()

    if args.list_only:
        for sru in datasets:
            name = Path(sru).name
            if args.only and name != args.only:
                continue
            print(f"=== {name} ===")
            sync_folder(
                opener,
                args.site,
                sru,
                args.dest / name,
                list_only=True,
            )
        return 0

    args.dest.mkdir(parents=True, exist_ok=True)
    for sru in datasets:
        name = Path(sru).name
        if args.only and name != args.only:
            continue
        print(f"========== {time.strftime('%Y-%m-%d %H:%M:%S')}  START {name} ==========")
        sync_folder(opener, args.site, sru, args.dest / name, list_only=False)
        print(f"========== {time.strftime('%Y-%m-%d %H:%M:%S')}  DONE  {name} ==========")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())