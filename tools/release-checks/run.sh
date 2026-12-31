#!/usr/bin/env bash
set -euo pipefail
case "$1" in
    tile_add_query) size=4194304 ;;
    recast_input) size=1048576 ;;
    tile_state|f32_import|strict_triangulation) size=512 ;;
    tile_endian|sector_summary|super_record|residency_record|prepared_tile) size=65536 ;;
    heuristic_path) size=256 ;;
    budgeted_query) size=200 ;;
    crowd_update|incremental_bake|bake_job_steps) size=1024 ;;
    *) size=4096 ;;
esac
python3 tools/release-checks/check.py "$1" "$size"
