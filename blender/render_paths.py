"""
Shared render output path manager for `d:/Drone/renders/{images,videos}`.

Guarantees that every new image or video render is saved into the dedicated
`renders/images/` or `renders/videos/` directory with automatic non-destructive
versioning (`name.mp4`, `name_v002.mp4`, `name_v003.mp4`, ...) so earlier
showcases are never overwritten.
"""

from __future__ import annotations

import os
import sys

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RENDERS_DIR = os.path.join(ROOT_DIR, "renders")
IMAGES_DIR = os.path.join(RENDERS_DIR, "images")
VIDEOS_DIR = os.path.join(RENDERS_DIR, "videos")


def ensure_render_dirs() -> None:
    os.makedirs(IMAGES_DIR, exist_ok=True)
    os.makedirs(VIDEOS_DIR, exist_ok=True)


def next_render_path(kind: str, stem: str, ext: str, overwrite: bool | None = None) -> str:
    """Returns a non-clobbering path inside `renders/images` or `renders/videos`.

    If `<stem>.<ext>` does not exist yet (or `overwrite=True` / `--overwrite` is
    passed), returns `<dir>/<stem>.<ext>`. Otherwise auto-increments
    `<stem>_v002.<ext>`, `<stem>_v003.<ext>`, etc.
    """
    ensure_render_dirs()
    base_dir = IMAGES_DIR if kind == "images" else VIDEOS_DIR
    ext = ext.lstrip(".")
    if overwrite is None:
        overwrite = "--overwrite" in sys.argv

    first = os.path.join(base_dir, f"{stem}.{ext}")
    if overwrite or not os.path.exists(first):
        return first

    ver = 2
    while True:
        cand = os.path.join(base_dir, f"{stem}_v{ver:03d}.{ext}")
        if not os.path.exists(cand):
            return cand
        ver += 1
