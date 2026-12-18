#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"

OUTPUT="results/urban_network"
mkdir -p "${OUTPUT}"
python3 scripts/run_urban_network.py --output "${OUTPUT}"
python3 tools/render_urban_network.py --input-dir "${OUTPUT}"
