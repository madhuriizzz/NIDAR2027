# Branch rules
- `main` is protected and must always run in simulation.
- Work on `feature/<node>-<what>` (example: `feature/perception-yolo`).
- Merge to `main` by pull request with one reviewer. No direct pushes.
- Merge small and often (every few days) so branches do not drift.
- Tags: `v0-python-fallback` (frozen), `pr2-demo` (frozen before Progress Review 2).
- Do not commit datasets, model weights, bag files or secrets.
