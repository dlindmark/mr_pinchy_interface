#!/usr/bin/env bash
set -eo pipefail

cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
sdk="${PINCHY_AGX_ROOT:-/opt/Algoryx/AGX-2.50.0.0}"
if [[ ! -r "$sdk/setup_env.bash" ]]; then
    printf 'Set PINCHY_AGX_ROOT to an AGX Dynamics 2.50 installation.\n' >&2
    exit 1
fi
source "$sdk/setup_env.bash"
exec uv run --no-cache --no-sync --python /usr/bin/python3.12 python "$@"
