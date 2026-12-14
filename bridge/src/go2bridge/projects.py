"""Saved projects and read-only example projects (*.go2.json)."""

from __future__ import annotations

import json
import re
from pathlib import Path

FILE_RE = re.compile(r"^[A-Za-z0-9 _-]{1,60}\.go2\.json$")



def _natural(path: Path) -> list:
    """Numbers in file names sort as numbers: "2 - Square Walk" before "10 - Puppy Moves"."""
    return [int(part) if part.isdigit() else part.lower() for part in re.split(r"(\d+)", path.name)]

class ProjectStore:
    def __init__(self, directory: Path, *, read_only: bool = False) -> None:
        self.dir = directory
        self.read_only = read_only

    def _path(self, file: str) -> Path:
        if not FILE_RE.match(file):
            raise ValueError("bad_file_name")
        return self.dir / file

    def list(self) -> list[dict]:
        if not self.dir.is_dir():
            return []
        items = []
        for p in sorted(self.dir.glob("*.go2.json"), key=_natural):
            try:
                data = json.loads(p.read_text())
            except (OSError, json.JSONDecodeError):
                continue
            items.append({"file": p.name, "name": data.get("name", p.name),
                          "description": data.get("description"),
                          "updatedAt": data.get("updatedAt")})
        return items

    def load(self, file: str) -> dict:
        return json.loads(self._path(file).read_text())

    def save(self, file: str, project: dict) -> None:
        if self.read_only:
            raise PermissionError("read_only")
        if project.get("format") != "go2-blocks" or not isinstance(project.get("workspace"), dict):
            raise ValueError("bad_project")
        self.dir.mkdir(parents=True, exist_ok=True)
        self._path(file).write_text(json.dumps(project, indent=2))
