#!/usr/bin/env bash
# Run from the ROOT of your cloned git repo:
#   bash setup_repo.sh path/to/nidar_fallback_python.zip
set -euo pipefail

ZIP="${1:-nidar_fallback_python.zip}"
[ -f "$ZIP" ] || { echo "Zip not found: $ZIP"; exit 1; }
git rev-parse --is-inside-work-tree >/dev/null 2>&1 || { echo "Run this inside your git repo."; exit 1; }
[ -d fallback_python ] && { echo "fallback_python/ already exists, stopping so nothing is overwritten."; exit 1; }

# folder layout
mkdir -p ros2_ws/src docker sim docs hardware
for d in ros2_ws/src docker sim docs hardware; do touch "$d/.gitkeep"; done

# unzip without needing the unzip tool
python3 -m zipfile -e "$ZIP" .

cat > .gitignore <<'EOT'
# Python
__pycache__/
*.pyc
.venv/
# ROS 2 build output
ros2_ws/build/
ros2_ws/install/
ros2_ws/log/
# Logs, recordings, big files (keep datasets and models OUT of git)
logs/
*.bag
*.db3
*.mcap
*.pt
*.onnx
*.hef
datasets/
# Editors and OS
.vscode/
.idea/
.DS_Store
# Secrets
.env
*.pem
EOT

[ -f README.md ] || cat > README.md <<'EOT'
# NIDAR 2026-27 — Mission 1 RescueSwarm

| Folder | Contents |
|---|---|
| `ros2_ws/src/` | ROS 2 nodes, `nidar_msgs`, launch files |
| `docker/` | The ROS 2 Humble image everyone uses |
| `fallback_python/` | Plain-Python version (tag `v0-python-fallback`) |
| `sim/` | SITL launch scripts, fake detector |
| `docs/` | Interface spec, test logs, branch rules |
| `hardware/` | BOM, weight sheet, wiring |
EOT

cat > docs/BRANCH_RULES.md <<'EOT'
# Branch rules
- `main` is protected and must always run in simulation.
- Work on `feature/<node>-<what>` (example: `feature/perception-yolo`).
- Merge to `main` by pull request with one reviewer. No direct pushes.
- Merge small and often (every few days) so branches do not drift.
- Tags: `v0-python-fallback` (frozen), `pr2-demo` (frozen before Progress Review 2).
- Do not commit datasets, model weights, bag files or secrets.
EOT

git add -A
git commit -q -m "Add repo structure and Python fallback"
git tag -a v0-python-fallback -m "Plain-Python fallback (frozen)"
echo
echo "Done. Branch: $(git branch --show-current)"
echo "Now push:  git push -u origin $(git branch --show-current) && git push origin v0-python-fallback"
