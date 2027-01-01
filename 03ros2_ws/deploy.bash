#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "$0")"
/usr/bin/python3 -B verify.py
exec /usr/bin/python3 -B deploy/manage.py deploy "$@"
