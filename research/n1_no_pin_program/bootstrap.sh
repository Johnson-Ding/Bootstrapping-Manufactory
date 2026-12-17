#!/bin/sh
# Rebuild private paths for an existing authorized Maker checkout.
set -eu
cd "$(dirname "$0")"
mkdir -p tmp work evidence
if [ ! -e EXTERNAL_ROOT ]; then
    ext=$(mktemp -d "/mnt/manufactory/n1_no_pin_program.XXXXXXXX")
    mkdir "$ext/tmp" "$ext/evidence"
    printf '%s\n' "$ext" > EXTERNAL_ROOT
fi
dependency() {
    if [ ! -e "$2" ]; then
        ln -s "$1" "$2"
    else
        test "$(readlink "$2")" = "$1"
    fi
}
for name in n1 robot.xml assets checkpoints data current frozen m4lite Maker-T.xml Maker-L.xml robot-L.xml;do
    dependency "../../bh03i/work/$name" "work/$name"
done
for name in surface.py wrap.py elbow.py tactile.py tread.png grain.png; do
    dependency "../bh03i/$name" "$name"
done
for name in N1 L;do
    dependency "../../bh03i/evidence/$name" "evidence/$name"
done
