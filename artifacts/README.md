# Local generated artifacts (gitignored)

Canonical locations for machine-generated and experiment workspaces.
Do not place maintained source, fixtures, or design docs here.

| Path | Purpose |
|---|---|
| `experiments/` | Experiment run workspaces (`exp_*`, historical `.fw-*-data`, `.ls-*-data`, …) |
| `datasets/` | Locally acquired or prepared datasets / recordings (when not under a run dir) |
| `runtime/` | Runtime logs and CSVs produced while launching from the repo root |
| `tmp/` | Short-lived scratch files |

Evidence reports belong under `docs/evidence/`. Explicit user `--output-dir` paths remain supported.
