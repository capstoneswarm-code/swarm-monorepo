#!/usr/bin/env bash
# The cooperative runner serves both maps through its existing loopback endpoint.
set -euo pipefail
printf '%s\n' 'The cooperative runner serves the viewer on http://127.0.0.1:8768/.' \
    'On your laptop, run: ssh -NT -L 127.0.0.1:8767:127.0.0.1:8768 USER@ROBOT' \
    'Open http://127.0.0.1:8767/ through that tunnel.'
