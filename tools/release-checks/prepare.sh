#!/usr/bin/env bash
set -euo pipefail
cargo build --manifest-path fuzz/Cargo.toml --release --locked --bin seeds --all-features
generator=$PWD/fuzz/target/release/seeds
if [[ $TARGETS == *tile_add_query* || $TARGETS == *tile_endian* ]]; then
    export NAV_CORPUS_DIR=$RUNNER_TEMP/nav-corpus
    bash reference/corpus/fetch.sh --public-only
    cargo build --locked --release -p navmesh-parity --bin nav-port
    for case in nav_test_solo dungeon_tiled; do
        target/release/nav-port bake "reference/cases/$case.case" --records "$RUNNER_TEMP/$case.navrec" > /dev/null
    done
fi
for target in $TARGETS; do
    dir="seeds/$target"
    mkdir -p "$dir"
    case "$target" in
        tile_add_query) "$generator" tiles "$dir" "$RUNNER_TEMP"/*.navrec ;;
        recast_input) "$generator" recast "$dir" "$NAV_CORPUS_DIR"/*.obj; "$generator" recast-grid "$dir" ;;
        tile_endian) "$generator" endian "$dir"; "$generator" tiles "$dir" "$RUNNER_TEMP"/*.navrec ;;
        crowd_update) "$generator" crowd "$dir" ;;
        tilecache_update) "$generator" tilecache "$dir" ;;
        parallel_bake) "$generator" parallel "$dir" ;;
        budgeted_query) "$generator" budget "$dir" ;;
        f32_import) "$generator" f32 "$dir" ;;
        heuristic_path) "$generator" heuristic "$dir" ;;
        strict_triangulation) "$generator" strict "$dir" ;;
        compact_dense) "$generator" dense "$dir" ;;
        incremental_bake|bake_job_steps) "$generator" bake-job "$dir" ;;
        tile_state) "$generator" tilestate "$dir" ;;
        stream_ops) "$generator" stream "$dir" ;;
        residency_record) "$generator" residency "$dir" ;;
        *) continue ;;
    esac
    test "$(find "$dir" -type f | wc -l)" -gt 0
done
