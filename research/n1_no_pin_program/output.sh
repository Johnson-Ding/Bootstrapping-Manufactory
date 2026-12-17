#!/bin/sh
# Source from the experiment directory. Never reuse an existing output name.
case "$1" in ''|[0-9]*|*[!A-Za-z0-9_]*) exit 2 ;; esac
out="evidence/$1"
ext=$(cat EXTERNAL_ROOT)
test -d "$ext/tmp"
test ! -e "$out" && test ! -L "$out" || exit 2
mkdir "$ext/$out"
ln -s "$ext/$out" "$out"
printf '%s\t%s\n' "$out" "$ext/$out" >> external.tsv
snapshot() {
    mkdir -p "$out/src/.agents/skills/n1-assembly"
    cp *.py *.sh README.md SKILL_USE.md CONTRACT.md SOURCES.sha256 SHA256SUMS "$out/src/"
    cp .agents/skills/n1-assembly/SKILL.md "$out/src/.agents/skills/n1-assembly/"
}
