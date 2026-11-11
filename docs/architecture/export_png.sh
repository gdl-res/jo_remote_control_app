#!/usr/bin/env bash
# Exports the standalone SVG diagrams to PNG at 2x (2000 px wide) with headless Firefox.
#   bash docs/architecture/export_png.sh
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
mkdir -p "$HERE/png" "$TMP/profile"
for svg in "$HERE"/0*.svg; do
  name="$(basename "$svg" .svg)"
  read -r w h < <(grep -o 'viewBox="0 0 [0-9]* [0-9]*"' "$svg" | head -1 | tr -dc '0-9 ' | awk '{print $3, $4}')
  W=$((w * 2)); H=$((h * 2))
  printf '<!doctype html><html><body style="margin:0;background:#fff"><img src="file://%s" style="display:block;width:%dpx;height:%dpx"></body></html>' \
    "$svg" "$W" "$H" > "$TMP/$name.html"
  timeout 60 firefox --headless -no-remote --profile "$TMP/profile" --window-size="$W,$H" \
    --screenshot "$HERE/png/$name.png" "file://$TMP/$name.html" >/dev/null 2>&1
  echo "png/$name.png  ${W}x${H}"
done
