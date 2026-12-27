#!/usr/bin/env bash
# Refreshes the vendored snapshot of the telemetry engine (third_party/telemetry-engine) from a
# checkout of https://github.com/D-L-Narayana/mavlink-telemetry-engine.
#
#   tools/sync-engine.sh ../mavlink-telemetry-engine
#
# Only what the application builds is copied: headers, sources, the build script and the licence.
set -euo pipefail
src="${1:?usage: tools/sync-engine.sh PATH_TO_ENGINE_CHECKOUT}"
dst="$(cd "$(dirname "$0")/.." && pwd)/third_party/telemetry-engine"
rm -rf "$dst"
mkdir -p "$dst"
cp -R "$src/include" "$src/src" "$src/CMakeLists.txt" "$src/LICENSE" "$dst/"
rev="$(git -C "$src" rev-parse HEAD 2>/dev/null || echo unknown)"
tag="$(git -C "$src" describe --tags --exact-match HEAD 2>/dev/null || true)"
printf 'Snapshot of https://github.com/D-L-Narayana/mavlink-telemetry-engine\ncommit %s%s\n\nDo not edit here: change the engine repository and run tools/sync-engine.sh.\n' "$rev" "${tag:+ (tag $tag)}" > "$dst/SNAPSHOT.txt"
echo "vendored $rev${tag:+ ($tag)} into $dst"
