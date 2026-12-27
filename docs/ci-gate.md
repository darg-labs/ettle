# Block a merge on a gate in CI

Copy [`examples/ci/ettle-gate.yml`](../examples/ci/ettle-gate.yml) to
`.github/workflows/ettle-gate.yml` in the repository that holds your ettle
record.

Set the project in the workflow's `env:` block (`ETTLE_PROJECT`, and
`ETTLE_ROOT` if the workspace is not at the repository root). Set `ETTLE_TO`
to a phase if you want that phase's gate rather than the project's next gate.
The same three values are `workflow_dispatch` inputs (`root`, `project`,
`to`), so you can also run the workflow by hand against another project or
phase without editing the file.

The job installs ettle, writes `ettle status` and the gate result to the job
summary in code blocks whether the gate passes or not, and exits with the
gate's exit code: 0 when it passes, 7 while it does not. Making the
**ettle gate** check required in branch protection therefore blocks merges
until the gate passes, and a failing run's summary lists exactly what is
missing.
