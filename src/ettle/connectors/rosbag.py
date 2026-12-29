"""Read rosbag2 folder metadata without opening recordings or requiring ROS."""

from __future__ import annotations

import hashlib
import re
import stat
from collections import defaultdict
from pathlib import Path
from typing import Any

import yaml
from pydantic import AliasPath, BaseModel, Field, NonNegativeInt, PositiveInt, ValidationError

from ettle.connectors.base import Connector, FetchResult, Record
from ettle.errors import EttleError


class _Topic(BaseModel):
    name: str = Field(validation_alias=AliasPath("topic_metadata", "name"), min_length=1)
    type: str = Field(validation_alias=AliasPath("topic_metadata", "type"), min_length=1)
    message_count: NonNegativeInt


class _Bag(BaseModel):
    version: PositiveInt
    storage_identifier: str = Field(min_length=1)
    duration_ns: NonNegativeInt = Field(validation_alias=AliasPath("duration", "nanoseconds"))
    starting_time_ns: NonNegativeInt = Field(
        validation_alias=AliasPath("starting_time", "nanoseconds_since_epoch")
    )
    message_count: NonNegativeInt
    topics: list[_Topic] = Field(validation_alias="topics_with_message_count")


def _folder_pattern(pattern: str) -> re.Pattern[str]:
    """Match literal text, a wildcard and named, underscore-delimited fields."""
    if not isinstance(pattern, str) or not pattern:
        raise EttleError("validation_error", "folder_pattern must be a non-empty string")
    tokens = {"{robot}": r"(?P<robot>[^_]+)", "{test}": r"(?P<test>[^_]+)", "{date}": "[^_]+", "*": ".*"}
    parts = re.split(r"(\{[^{}]*\}|\*)", pattern)
    if any(p.startswith("{") and p not in tokens for p in parts):
        raise EttleError("validation_error", f"unknown field in folder_pattern {pattern!r}")
    try:
        return re.compile("".join(tokens.get(p, re.escape(p)) for p in parts))
    except re.error as e:
        raise EttleError("validation_error", f"invalid folder_pattern {pattern!r}: {e}") from e


class RosbagConnector(Connector):
    type = "rosbag"

    def fetch(self, watermark: Any = None) -> FetchResult:
        root = self.path()
        # Path.glob can suppress directory scan errors. An inaccessible share
        # must not look like a complete, empty source and retire every bag.
        try:
            folders = sorted(root.iterdir())
        except OSError as exc:
            raise EttleError("source_error", f"{self.name}: cannot scan {root}: {exc}") from exc
        items = []
        warnings = []
        for folder in folders:
            path = folder / "metadata.yaml"
            locator = (path.relative_to(self.project_dir) if path.is_relative_to(self.project_dir) else path).as_posix()
            try:
                if not stat.S_ISDIR(folder.lstat().st_mode):
                    continue
                try:
                    mode = path.lstat().st_mode
                except FileNotFoundError:
                    continue  # Not a bag folder.
                if not stat.S_ISREG(mode):
                    warnings.append(f"{locator}: expected a regular metadata file")
                    continue
                text = path.read_bytes().decode("utf-8")
            except (OSError, UnicodeError) as exc:
                warnings.append(f"{locator}: {exc}")
                continue
            items.append({"path": locator, "text": text})
        return FetchResult(raw=items, complete=not warnings, warnings=warnings)

    def run(self, watermark: Any = None) -> FetchResult:
        result = super().run(watermark)
        # A partially written or unreadable bag must not retire previously seen records.
        if result.warnings:
            result.complete = False
        return result

    def normalize(self, raw: Any) -> list[Record]:
        return self.normalize_with_warnings(raw)[0]

    def normalize_with_warnings(self, raw: Any) -> tuple[list[Record], list[str]]:
        pattern = _folder_pattern(self.options.get("folder_pattern", "*"))
        records = []
        warnings = []
        links: dict[str, list[Record]] = defaultdict(list)
        for item in raw:
            path, text = item["path"], item["text"]
            folder = Path(path).parent
            try:
                doc = yaml.safe_load(text)
                info = doc.get("rosbag2_bagfile_information") if isinstance(doc, dict) else None
                bag = _Bag.model_validate(info, strict=True)
            except (yaml.YAMLError, ValidationError, ValueError, RecursionError):
                warnings.append(f"{path}: invalid rosbag2 metadata")
                continue

            data = bag.model_dump()
            data["version"] = str(bag.version)
            data["uri"] = folder.as_posix()
            data["sha256"] = hashlib.sha256(text.encode("utf-8")).hexdigest()
            match = pattern.fullmatch(folder.name)
            fields = match.groupdict() if match else {}
            if robot := fields.get("robot"):
                data["robots"] = [robot]
            records.append(Record("dataset", folder.name, data, locator=path))
            if test := fields.get("test"):
                links[test].append(Record("test_run", test, {"dataset": folder.name}, locator=path))

        for test, candidates in links.items():
            if len(candidates) == 1:
                records.extend(candidates)
            else:
                warnings.append(f"test_run:{test}: multiple bags, no dataset link written")
        return records, warnings
