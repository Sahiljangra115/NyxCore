#!/usr/bin/env bash
# Reapply NyxCore's vendor patches after micro_ros_src has been fetched.
#
# Why this exists: micro_ros_src/ is gitignored by the micro_ros_espidf_component
# submodule and downloaded at build time, so a patch edited in place there does
# NOT survive a fresh clone (or an `idf.py fullclean` that re-fetches it). It
# used to survive only in one developer's working tree while the README claimed
# it was applied "in this repository". Now the patch is a tracked file and this
# script is the thing that puts it back.
#
# Idempotent: -N makes patch skip hunks that are already applied.
# Run from anywhere; paths resolve against the repo root.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

TARGET="components/micro_ros_espidf_component/micro_ros_src"
if [ ! -d "$TARGET" ]; then
    echo "ERROR: $TARGET is missing."
    echo "It is fetched during the first firmware build. Run 'idf.py build' once, then rerun this."
    exit 1
fi

status=0
for p in "$ROOT"/patches/*.patch; do
    [ -e "$p" ] || continue
    name="$(basename "$p")"
    if patch -p1 -N --dry-run --silent <"$p" >/dev/null 2>&1; then
        patch -p1 -N <"$p" >/dev/null
        echo "applied  $name"
    elif patch -p1 -R --dry-run --silent <"$p" >/dev/null 2>&1; then
        echo "already  $name"
    else
        echo "FAILED   $name (upstream moved? re-cut the patch by hand)"
        status=1
    fi
done
exit $status
