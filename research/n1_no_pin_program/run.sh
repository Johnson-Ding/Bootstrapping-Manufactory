#!/bin/sh
set -eu
cd "$(dirname "$0")"
. ./output.sh
label="$1"
shift
sh freeze.sh
snapshot
exec sh env.sh fork33.py 06f --lane tilt --destination "$label" "$@" > "$out/run.log" 2>&1
