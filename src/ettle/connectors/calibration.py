"""Read Kalibr and ROS calibration files without running either tool."""

from __future__ import annotations

import hashlib
import math
import os
import re
import stat
from datetime import date, timedelta
from pathlib import Path
from typing import Annotated, Any, Literal

import yaml
from pydantic import BaseModel, ConfigDict, Field, TypeAdapter

from ettle.connectors.base import Connector, FetchResult, Record
from ettle.errors import EttleError
from ettle.model import digest


class _Options(BaseModel):
    model_config = ConfigDict(strict=True, allow_inf_nan=False, extra="forbid")
    path: str = Field(min_length=1)
    path_pattern: str = "{robot}/{date}"
    validity: dict[
        Literal["camera", "camera_imu", "imu"], Annotated[str, Field(pattern=r"^[1-9][0-9]*d$")]
    ] = Field(default_factory=dict)
    max_mean_reprojection_error_px: float | None = Field(default=None, ge=0)


class _Parameters(BaseModel):
    model_config = ConfigDict(strict=True, allow_inf_nan=False)


_Row = Annotated[list[float], Field(min_length=4, max_length=4)]
_Transform = Annotated[list[_Row], Field(min_length=4, max_length=4)]


class _Camera(_Parameters):
    camera_model: str = Field(min_length=1)
    intrinsics: list[float] = Field(min_length=1)
    distortion_model: str | None = None
    distortion_coeffs: list[float] | None = None
    resolution: list[int] | None = None
    T_cam_imu: _Transform | None = None
    T_cn_cnm1: _Transform | None = None
    timeshift_cam_imu: float | None = None


class _Imu(_Parameters):
    model: str | None = None
    update_rate: float = Field(gt=0)
    accelerometer_noise_density: float = Field(gt=0)
    accelerometer_random_walk: float = Field(gt=0)
    gyroscope_noise_density: float = Field(gt=0)
    gyroscope_random_walk: float = Field(gt=0)
    T_i_b: _Transform | None = None
    time_offset: float | None = None


class _Matrix(_Parameters):
    rows: int = Field(gt=0)
    cols: int = Field(gt=0)
    data: list[float]


class _Ros(_Parameters):
    camera_name: str | None = None
    image_width: int | None = None
    image_height: int | None = None
    camera_matrix: _Matrix
    distortion_model: str = Field(min_length=1)
    distortion_coefficients: _Matrix


_CAMERAS = TypeAdapter(dict[Annotated[str, Field(pattern=r"^cam[0-9]+$")], _Camera])
_IMUS = TypeAdapter(dict[Annotated[str, Field(pattern=r"^imu[0-9]+$")], _Imu])


def _parameters(kind: str, data: Any) -> tuple[str, dict[str, Any]]:
    if not isinstance(data, dict) or not data:
        raise ValueError("expected a calibration mapping")
    if kind == "ost":
        ros = _Ros.model_validate(data)
        k, d = ros.camera_matrix, ros.distortion_coefficients
        if (k.rows, k.cols, len(k.data)) != (3, 3, 9) or d.rows * d.cols != len(d.data):
            raise ValueError("invalid ROS matrix dimensions")
        return "camera", {**ros.model_dump(exclude_none=True), "camera_matrix": k.data,
                          "distortion_coefficients": d.data}
    if kind == "imu":
        if "update_rate" in data:
            return "imu", _Imu.model_validate(data).model_dump(exclude_none=True)
        imus = _IMUS.validate_python(data)
        return "imu", {"imus": _IMUS.dump_python(imus, exclude_none=True)}
    cameras = _CAMERAS.validate_python(data)
    linked = [c.T_cam_imu is not None for c in cameras.values()]
    if (kind == "camchain-imucam" or any(linked)) and not all(linked):
        raise ValueError("incomplete camera-IMU transforms")
    return ("camera_imu" if all(linked) else "camera"), {
        "cameras": _CAMERAS.dump_python(cameras, exclude_none=True)
    }


def _pair(name: str) -> tuple[str, str | None] | None:
    """Match only the report from this run, in the same directory."""
    if name == "ost.yaml":
        return "ost", None
    if match := re.fullmatch(r"(camchain|imu)-(.+)\.yaml", name):
        return match[1], f"results-{match[2]}.txt"
    if match := re.fullmatch(r"(.+)-(camchain-imucam|imu|camchain)\.yaml", name):
        run, sensor = match.groups()
        report = "cam" if sensor == "camchain" else "imucam"
        return sensor, f"{run}-results-{report}.txt"
    return None


def _pixel_mean(text: str, cameras: set[str] | None) -> float | None:
    # Kalibr also prints unitless normalised residuals and, for camera-only
    # runs, per-axis vectors. Neither is a scalar mean in pixels.
    means = {}
    for line in text.splitlines():
        line = line.strip()
        if not line.startswith("Reprojection error") or "[px]" not in line:
            continue
        m = re.fullmatch(r"Reprojection error \((cam[0-9]+)\) \[px\]:\s*mean\s+([^,\s]+)(?:,.*)?", line)
        if not m or m[1] in means:
            return None
        try:
            value = float(m[2])
        except ValueError:
            return None
        if not math.isfinite(value) or value < 0:
            return None
        means[m[1]] = value
    if cameras is not None and means.keys() != cameras:
        return None
    return max(means.values(), default=None)


def _sha(text: str) -> str:
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


def _read(path: Path) -> str:
    if not stat.S_ISREG(path.lstat().st_mode):
        raise OSError(f"expected a regular file at {path}")
    return path.read_bytes().decode("utf-8")


def _raise(exc: OSError) -> None:
    raise exc


class CalibrationConnector(Connector):
    """One calibration per YAML file, with an optional same-run Kalibr report."""

    type = "calibration"

    def __init__(self, name: str, options: dict[str, Any], project_dir: Path):
        super().__init__(name, options, project_dir)
        try:
            self.config = _Options.model_validate(options)
            self.pattern = self.config.path_pattern.split("/")
            for token in ("{robot}", "{date}"):
                if self.pattern.count(token) != 1:
                    raise ValueError(f"path_pattern needs one {token} component")
            for part in self.pattern:
                if part not in ("{robot}", "{date}") and (
                    part in ("", ".", "..") or any(c in part for c in "{}\\")
                ):
                    raise ValueError(f"invalid path_pattern component {part!r}")
            self.periods = {k: timedelta(days=int(v[:-1])) for k, v in self.config.validity.items()}
        except (ValueError, OverflowError) as exc:
            raise EttleError("validation_error", f"source {name!r}: {exc}") from exc

    def fetch(self, watermark: Any = None) -> FetchResult:
        root = self.path()
        raw = []
        try:
            # Path.rglob can suppress scan errors. A partial listing must never
            # cause a sync to retire evidence in an unreadable directory.
            for directory, dirs, files in os.walk(root, onerror=_raise):
                dirs.sort()
                folder = Path(directory)
                parts = folder.relative_to(root).parts
                if len(parts) < len(self.pattern):
                    continue
                pairs = list(zip(self.pattern, parts, strict=False))
                if any(k != v for k, v in pairs if k not in ("{robot}", "{date}")):
                    continue
                layout = dict(pairs)
                reports: dict[str, str] = {}
                for file in sorted(files):
                    pair = _pair(file)
                    if not pair:
                        continue
                    kind, report = pair
                    path = folder / file
                    rel = path.relative_to(self.project_dir) if path.is_relative_to(self.project_dir) else path
                    item = {"path": rel.as_posix(), "text": _read(path), "kind": kind,
                            "robot": layout["{robot}"], "date": layout["{date}"]}
                    if report and report in files:
                        item["report"] = rel.with_name(report).as_posix()
                        if report not in reports:
                            reports[report] = _read(folder / report)
                        item["report_text"] = reports[report]
                    raw.append(item)
        except (OSError, UnicodeError) as exc:
            raise EttleError("source_error", f"{self.name}: cannot read {root}: {exc}") from exc
        return FetchResult(raw=raw)

    def normalize(self, raw: Any) -> list[Record]:
        parsed = []
        cameras: dict[str, set[str]] = {}
        for item in raw:
            path = item["path"]
            try:
                day = date.fromisoformat(item["date"])
                if day.isoformat() != item["date"]:
                    raise ValueError("expected YYYY-MM-DD")
                kind, data = _parameters(item["kind"], yaml.safe_load(item["text"]))
                data.update(robot=item["robot"], performed_on=day.isoformat(), type=kind,
                            artifact=path, sha256=_sha(item["text"]))
                if kind in self.periods:
                    data["valid_until"] = (day + self.periods[kind]).isoformat()
            except (ValueError, OverflowError, yaml.YAMLError) as exc:
                raise EttleError("source_error", f"{path}: {exc}") from exc

            parsed.append((item, data))
            if "report" in item and "cameras" in data:
                cameras[item["report"]] = set(data["cameras"])

        # An IMU and a chain can share a report. Check it against all the
        # cameras in the chain even when the IMU file came first.
        records = []
        for item, data in parsed:
            path = item["path"]
            if "report" in item:
                text = item["report_text"]
                data.update(report=item["report"], report_sha256=_sha(text))
                mean = _pixel_mean(text, cameras.get(item["report"]))
                limit = self.config.max_mean_reprojection_error_px
                if mean is not None:
                    data["mean_reprojection_error_px"] = mean
                    if limit is not None:
                        data["max_mean_reprojection_error_px"] = limit
                        data["result"] = "pass" if mean <= limit else "fail"
            key = "cal-" + digest([self.name, path], 20)
            records.append(Record("calibration", key, data, locator=path))
        return records
