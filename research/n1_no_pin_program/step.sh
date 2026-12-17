#!/bin/sh
set -eu
cd "$(dirname "$0")"
. ./output.sh
sh freeze.sh
snapshot
exec sh env.sh advance.py "$1" "${2:-u09}" > "$out/run.log" 2>&1
