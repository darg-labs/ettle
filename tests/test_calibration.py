import hashlib
import json
import shutil
from datetime import datetime, timedelta, timezone
from pathlib import Path

import pytest

from ettle import ops
from ettle.connectors import make
from ettle.errors import EttleError
from ettle.model import Calibration
from ettle.sync import sync
from ettle.workspace import SourceConfig

from .conftest import SLUG

FILES = Path(__file__).parent / "fixtures" / "calibration"
RUN = FILES / "kp-03" / "2027-02-28"


def source(root, **options):
    return make(SourceConfig(name="rig", type="calibration", path="calib", **options), root)


def test_kalibr_and_ros_replay_without_the_source(tmp_path):
    shutil.copytree(FILES, tmp_path / "calib")
    connector = source(tmp_path, max_mean_reprojection_error_px=0.45,
                       validity={"camera": "180d", "imu": "90d"})
    raw = json.loads(json.dumps(connector.fetch().raw))
    shutil.rmtree(tmp_path / "calib")
    records = connector.normalize(raw)
    assert len(records) == len({r.object_id for r in records}) == 4
    by_file = {}
    for r in records:
        assert r.kind == "calibration" and r.locator == r.data["artifact"]
        name = Path(r.locator).name
        assert r.locator == f"calib/kp-03/2027-02-28/{name}"
        assert r.data["sha256"] == hashlib.sha256((RUN / name).read_bytes()).hexdigest()
        c = Calibration(id=r.object_id, **r.data)
        assert c.robot == "kp-03" and c.performed_on.isoformat() == "2027-02-28"
        by_file[name] = r.data
    cam = by_file["camchain-bench.yaml"]
    assert cam["type"] == "camera" and cam["cameras"]["cam0"]["intrinsics"][0] == 402.1
    assert "result" not in cam  # per-axis values, no scalar pixel mean
    rig = by_file["yard-camchain-imucam.yaml"]
    assert rig["type"] == "camera_imu" and "valid_until" not in rig
    assert rig["cameras"]["cam0"]["T_cam_imu"][0][3] == -0.06
    assert rig["result"] == "pass" and rig["mean_reprojection_error_px"] == 0.45
    imu = by_file["yard-imu.yaml"]
    assert imu["type"] == "imu" and imu["valid_until"] == "2027-05-29"
    assert imu["imus"]["imu0"]["model"] == "calibrated"
    assert imu["imus"]["imu0"]["update_rate"] == 200
    assert imu["result"] == "pass" and imu["max_mean_reprojection_error_px"] == 0.45
    assert imu["report"] == "calib/kp-03/2027-02-28/yard-results-imucam.txt"
    assert imu["report_sha256"] == hashlib.sha256((RUN / "yard-results-imucam.txt").read_bytes()).hexdigest()
    ros = by_file["ost.yaml"]
    assert ros["type"] == "camera" and ros["valid_until"] == "2027-08-27"
    assert ros["camera_matrix"][0] == 400.1 and ros["distortion_model"] == "plumb_bob"
    assert ros["distortion_coefficients"] == [-0.01, 0.005, 0, 0, 0.001]
    assert "result" not in ros and "report" not in ros


def test_named_run_beside_another_run_and_a_custom_layout(tmp_path):
    folder = tmp_path / "calib" / "2028-02-29" / "robots" / "unit-7" / "left"
    folder.mkdir(parents=True)
    shutil.copyfile(RUN / "yard-imu.yaml", folder / "imu-trip.yaml")
    shutil.copyfile(RUN / "yard-results-imucam.txt", folder / "results-other.txt")
    layout = {"path_pattern": "{date}/robots/{robot}"}
    options = {**layout, "validity": {"imu": "1d"}, "max_mean_reprojection_error_px": 0.3}
    (first,) = source(tmp_path, **options).run().records
    assert first.data["robot"] == "unit-7" and first.data["valid_until"] == "2028-03-01"
    assert "result" not in first.data
    report = folder / "results-trip.txt"
    report.write_bytes((RUN / "yard-results-imucam.txt").read_bytes())
    (second,) = source(tmp_path, **options).run().records
    assert first.object_id == second.object_id and second.data["result"] == "fail"
    (unrated,) = source(tmp_path, **layout).run().records
    assert unrated.data["mean_reprojection_error_px"] == 0.45
    assert "result" not in unrated.data and "valid_until" not in unrated.data


@pytest.mark.parametrize("extra,expected", [
    ("Reprojection error (cam1) [px]: mean 6.0e-1, median 0.2", "fail"),
    ("Reprojection error (cam1) [px]: mean 0.5", "pass"),
    ("Reprojection error (cam1) [px]: no corners", None),
    ("Reprojection error (cam1) [px]: mean nan", None),
    ("Reprojection error (cam1) [px]: mean -1", None),
    ("Reprojection error (cam1): mean 0.03", None),
    ("Reprojection error (cam0) [px]: mean 0.02", None),
])
def test_every_camera_needs_one_valid_pixel_mean(tmp_path, extra, expected):
    folder = tmp_path / "calib" / "kp-03" / "2027-02-28"
    folder.mkdir(parents=True)
    first = (RUN / "camchain-bench.yaml").read_text()
    (folder / "camchain-pair.yaml").write_text(first + "\n" + first.replace("cam0:", "cam1:"))
    (folder / "results-pair.txt").write_text("Reprojection error (cam0) [px]: mean 0.1\n" + extra)
    (r,) = source(tmp_path, max_mean_reprojection_error_px=0.5).run().records
    assert r.data.get("result") == expected


def test_sync_satisfies_and_withdraws_the_example_imu_item(example):
    root = example.project_dir(SLUG)
    shutil.copytree(FILES, root / "calib")
    with (root / "project.yaml").open("a") as f:
        f.write("\n  - name: rig\n    type: calibration\n    path: calib\n"
                "    validity: {imu: 90d}\n    max_mean_reprojection_error_px: 0.5\n")

    def imu_item():
        items = ops.gate_check(example, SLUG, "field-test")["results"][0]["items"]
        return next(i for i in items if i["id"] == "imu-calibrated")

    def refresh(step):
        now = datetime(2027, 3, 1, 12, tzinfo=timezone.utc) + timedelta(seconds=step)
        return sync(example, SLUG, only="rig", now=now)

    assert imu_item()["missing"][0]["ref"] == "robot:kp-03"
    assert refresh(1)["written"] == 4 and imu_item()["passed"]
    assert refresh(2)["written"] == 0
    run = root / "calib" / "kp-03" / "2027-02-28"
    report = run / "yard-results-imucam.txt"
    report.unlink()
    assert refresh(3)["written"] == 2 and not imu_item()["passed"]
    shutil.copyfile(RUN / report.name, report)
    assert refresh(4)["written"] == 2 and imu_item()["passed"]
    (run / "yard-imu.yaml").unlink()
    assert refresh(5)["sources"][0]["retired"] == 1 and not imu_item()["passed"]


@pytest.mark.parametrize("option", [
    {"path_pattern": "{robot}/{robot}"}, {"path_pattern": "{robot}/{typo}/{date}"},
    {"validity": {"imu": "6m"}}, {"validity": {"camera": "-1d"}},
    {"validity": {"typo": "3d"}}, {"max_mean_reprojection_error_px": True},
    {"max_mean_reprojection_error_px": float("inf")}, {"max_mean_reprojection_error_px": -1},
])
def test_invalid_options_even_with_no_files(tmp_path, option):
    (tmp_path / "calib").mkdir()
    with pytest.raises(EttleError) as error:
        source(tmp_path, **option).run()
    assert error.value.code == "validation_error"


def test_unreadable_or_invalid_input_is_not_a_complete_empty_scan(tmp_path):
    with pytest.raises(EttleError) as error:
        source(tmp_path).run()
    assert error.value.code == "source_error"
    folder = tmp_path / "calib" / "kp-03" / "2027-02-28"
    folder.mkdir(parents=True)
    (folder / "imu-test.yaml").write_text("imu0: {}")
    with pytest.raises(EttleError, match="imu-test.yaml"):
        source(tmp_path).run()


def test_filename_conventions_and_matching_literal_components(tmp_path):
    folder = tmp_path / "calib" / "logs" / "相机-1" / "logs" / "2028-02-29"
    folder.mkdir(parents=True)
    shutil.copyfile(RUN / "camchain-bench.yaml", folder / "morning-camchain.yaml")
    shutil.copyfile(RUN / "results-bench.txt", folder / "morning-results-cam.txt")
    other = tmp_path / "calib" / "other" / "相机-1" / "logs" / "2028-02-29"
    other.mkdir(parents=True)
    (other / "ost.yaml").write_text("ignored")
    (r,) = source(tmp_path, path_pattern="logs/{robot}/logs/{date}").run().records
    assert r.data["robot"] == "相机-1" and r.data["type"] == "camera"
    assert r.data["report"].endswith("morning-results-cam.txt")
    assert "result" not in r.data


def test_partial_run_cannot_rate_the_imu_from_an_incomplete_stereo_report(tmp_path):
    run = tmp_path / "calib" / "unit-1" / "2027-02-28"
    shutil.copytree(RUN, run)
    chain = run / "yard-camchain-imucam.yaml"
    mono = chain.read_text()
    chain.write_text(mono + "\n" + mono.replace("cam0:", "cam1:"))
    connector = source(tmp_path, max_mean_reprojection_error_px=0.5)
    records = connector.run().records
    assert {r.data["type"] for r in records} == {"camera", "camera_imu", "imu"}
    assert all("result" not in r.data for r in records)


def test_invalid_dates_and_nonfinite_parameters_are_source_errors(tmp_path):
    run = tmp_path / "calib" / "unit-1" / "2027-02-29"
    run.mkdir(parents=True)
    bad = run / "ost.yaml"
    shutil.copyfile(RUN / bad.name, bad)
    with pytest.raises(EttleError, match=bad.name):
        source(tmp_path).run()
    run = run.rename(run.with_name("2028-02-29"))
    bad = run / bad.name
    bad.write_text(bad.read_text().replace("400.1", ".nan"))
    with pytest.raises(EttleError, match=bad.name):
        source(tmp_path).run()
