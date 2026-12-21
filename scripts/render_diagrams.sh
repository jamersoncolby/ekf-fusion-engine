#!/usr/bin/env bash
# Render docs/diagrams/*.mmd -> docs/media/diagrams/*.svg with mermaid-cli (run on the Mac).
# Each SVG gets a unique id (d01, d02, ...) so they can be inlined together in one HTML page.
#
# Needs mermaid-cli:  npm install -g @mermaid-js/mermaid-cli
# Or point MMDC at a specific binary, e.g.  MMDC="node /path/to/mermaid-cli/src/cli.js" scripts/render_diagrams.sh
set -euo pipefail
cd "$(dirname "$0")/.."

MMDC="${MMDC:-mmdc}"
mkdir -p docs/media/diagrams

for src in docs/diagrams/*.mmd; do
  name="$(basename "${src}" .mmd)"
  ${MMDC} -i "${src}" -o "docs/media/diagrams/${name}.svg" -I "d${name%%_*}" -b white >/dev/null
  echo "rendered ${name}"
done
echo "Next: python3 scripts/build_tech_doc_html.py"
