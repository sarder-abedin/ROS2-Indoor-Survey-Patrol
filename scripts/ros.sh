#!/usr/bin/env bash
# Runs one command in the project's environment (scripts/env.sh): e.g. scripts/ros.sh ros2 topic list
set -eo pipefail
# shellcheck source=env.sh
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/env.sh"
exec "$@"
