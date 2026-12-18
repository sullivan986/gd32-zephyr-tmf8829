#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
set -euo pipefail

cd "$(dirname "$0")"

# Use a west installed in the workspace venv if it is not already on PATH.
if ! command -v west >/dev/null 2>&1; then
    if [ -x "${HOME}/zephyrproject/.venv/bin/west" ]; then
        export PATH="${HOME}/zephyrproject/.venv/bin:${PATH}"
    else
        echo "west not found; activate your Zephyr environment first" >&2
        exit 1
    fi
fi

west build -p always -b gd32vw553hmq7 . "$@"
