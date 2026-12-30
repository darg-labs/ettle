"""Invented bag metadata only. No ROS installation or message files are needed."""

import hashlib
import json
import shutil
from pathlib import Path

import pytest

from ettle import ops
from ettle.connectors import make
from ettle.errors import EttleError
from ettle.sync import sync
from ettle.workspace import SourceConfig

from .conftest import SLUG

BAGS = Path(__file__).parent / "fixtures" / "rosbag"
FIRST = "kp-01_20270208_BEN-031"
SECOND = "kp-02_20270218_BEN-033"


def connector(root, **options):
    return make(SourceConfig(name="runs", type="rosbag", path="bags", **options), root)


def test_versions_and_replay_without_access_to_bags(tmp_path):
    bags = shutil.copytree(BAGS, tmp_path / "bags")
    path = bags / FIRST / "metadata.yaml"
    # The digest covers the source bytes, even with CRLF line endings.
    content = path.read_text().replace("\n", "\r\n").encode()
    path.write_bytes(content)
    source = connector(tmp_path, folder_pattern="{robot}_{date}_*")
    result = source.run()
    assert result.complete and not result.warnings
    a, b = result.records
    assert (a.kind, a.object_id, a.locator) == ("dataset", FIRST, f"bags/{FIRST}/metadata.yaml")
    assert a.data == {
        "uri": f"bags/{FIRST}",
        "version": "5",
        "sha256": hashlib.sha256(content).hexdigest(),
        "storage_identifier": "sqlite3",
        "duration_ns": 650000001,
        "starting_time_ns": 1802088000123456789,
        "message_count": 6,
        "topics": [{"name": "/wheel/odom", "type": "nav_msgs/msg/Odometry", "message_count": 6}],
        "robots": ["kp-01"],
    }
    assert (b.object_id, b.data["version"], b.data["robots"]) == (SECOND, "9", ["kp-02"])
    assert b.data["storage_identifier"] == "mcap"
    assert [t["message_count"] for t in b.data["topics"]] == [3, 2]
    assert path.read_bytes() == content
    shutil.rmtree(bags)
    assert source.normalize(json.loads(json.dumps(result.raw))) == result.records


@pytest.mark.parametrize("broken", ["[", "{}", "null", "rosbag2_bagfile_information: {version: 5}"])
def test_bad_metadata_keeps_good_neighbours(tmp_path, broken):
    bags = shutil.copytree(BAGS, tmp_path / "bags")
    (bags / FIRST / "metadata.yaml").write_text(broken)
    result = connector(tmp_path).run()
    assert not result.complete and FIRST in result.warnings[0]
    (record,) = result.records
    assert record.object_id == SECOND and "robots" not in record.data


def test_sync_links_only_the_dataset_and_preserves_prior_facts_on_read_error(example):
    root = example.project_dir(SLUG)
    bags = shutil.copytree(BAGS, root / "bags")
    with (root / "project.yaml").open("a") as f:
        f.write('\n  - {name: runs, type: rosbag, path: bags, folder_pattern: "{robot}_{date}_{test}"}\n')
    before = ops.show(example, SLUG, "test_run:BEN-031")["fields"]
    assert sync(example, SLUG, only="runs")["written"] == 4
    assert sync(example, SLUG, only="runs")["written"] == 0
    assert ops.show(example, SLUG, "test_run:BEN-031")["fields"] == {**before, "dataset": FIRST}
    (bags / FIRST / "metadata.yaml").write_text("not a map")
    result = sync(example, SLUG, only="runs")
    assert result["written"] == 0 and result["sources"][0]["warnings"]
    assert ops.show(example, SLUG, f"dataset:{FIRST}")["fields"]["message_count"] == 6


def test_ambiguous_link_keeps_both_datasets(tmp_path):
    bags = shutil.copytree(BAGS, tmp_path / "bags")
    (bags / SECOND).rename(bags / "kp-02_20270218_BEN-031")
    result = connector(tmp_path, folder_pattern="{robot}_{date}_{test}").run()
    assert [r.kind for r in result.records] == ["dataset", "dataset"]
    assert not result.complete and "BEN-031" in result.warnings[0]


@pytest.mark.parametrize("pattern", [None, "", "{robot}_{robot}", "{typo}_*"])
def test_invalid_folder_pattern_reports_a_configuration_error(tmp_path, pattern):
    with pytest.raises(EttleError, match="folder_pattern"):
        connector(tmp_path, folder_pattern=pattern).normalize([])


def test_a_failed_directory_scan_is_not_an_empty_source(tmp_path, monkeypatch):
    bags = shutil.copytree(BAGS, tmp_path / "bags")

    def denied(path):
        raise PermissionError("cannot list bag folders")

    monkeypatch.setattr(Path, "iterdir", denied)
    with pytest.raises(EttleError, match="cannot list bag folders"):
        connector(bags.parent).run()


def test_data_files_are_never_opened(tmp_path, monkeypatch):
    bags = shutil.copytree(BAGS, tmp_path / "bags")
    (bags / FIRST / "run_0.db3").touch()
    (bags / SECOND / "run_0.mcap").touch()
    original = Path.open

    def read_metadata_only(path, *args, **kwargs):
        assert path.name == "metadata.yaml"
        return original(path, *args, **kwargs)

    monkeypatch.setattr(Path, "open", read_metadata_only)
    assert len(connector(tmp_path).run().records) == 2
