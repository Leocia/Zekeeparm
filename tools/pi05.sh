#!/usr/bin/env bash
set -euo pipefail
workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
command="${1:-help}"
case "$command" in
    doctor|convert|export|stats|train|eval-dataset|eval-real|serve|rtc|bind-cameras)
        exec bash "$workspace_dir/tools/pi05-model.sh" "$@"
        ;;
    *) exec bash "$workspace_dir/tools/collect.sh" "$@" ;;
esac
