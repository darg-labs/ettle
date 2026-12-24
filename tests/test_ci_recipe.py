"""The copyable CI recipe in examples/ci, exercised against an example."""

from __future__ import annotations

import os
import subprocess
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
RECIPE = ROOT / "examples" / "ci" / "ettle-gate.yml"


def _gate_step() -> str:
    workflow = yaml.safe_load(RECIPE.read_text(encoding="utf-8"))
    steps = workflow["jobs"]["gate"]["steps"]
    return next(step["run"] for step in steps if step.get("name") == "Check the gate")


def test_recipe_takes_project_and_phase_inputs() -> None:
    workflow = yaml.safe_load(RECIPE.read_text(encoding="utf-8"))
    # YAML 1.1 parses the bare `on:` key as True.
    triggers = workflow.get("on", workflow.get(True))
    inputs = triggers["workflow_dispatch"]["inputs"]
    assert {"root", "project", "to"} <= inputs.keys()
    assert workflow["permissions"] == {"contents": "read"}


@pytest.mark.skipif(os.name != "posix", reason="the recipe step is a bash script")
def test_recipe_gate_step_reports_a_failing_gate(tmp_path: Path) -> None:
    summary = tmp_path / "summary.md"
    env = {
        **os.environ,
        "ETTLE_ROOT": "examples/delivery-pilot",
        "ETTLE_PROJECT": "kerbside-pilot",
        "ETTLE_TO": "field",
        "GITHUB_STEP_SUMMARY": str(summary),
    }
    result = subprocess.run(
        ["bash", "-c", _gate_step()],
        cwd=ROOT,
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )
    # The delivery-pilot gate does not pass yet: exit 7, and the missing
    # items land in the job summary rather than only in the log.
    assert result.returncode == 7, result.stdout + result.stderr
    text = summary.read_text(encoding="utf-8")
    assert "## ettle status: kerbside-pilot" in text
    assert "## ettle gate: kerbside-pilot -> field" in text
    assert "NOT YET" in text
