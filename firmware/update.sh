#!/bin/sh
# Copies the robot's logic from the course repository into firmware/vendor/.
#
#   firmware/update.sh /path/to/TSEA29projekt/code
#
# Copies the .c and .h files of styrmodul/logic, sensormodul/logic and
# protocol, nothing else. In styrmodul and sensormodul each #define with a
# value is wrapped in #ifndef, so a build can set it with -D (tuning) and
# the default stays the firmware's own. Then prints the source commit and
# whether the copied files had uncommitted changes: record both in
# firmware/README.md.
set -eu

src=${1:?usage: firmware/update.sh /path/to/course/code}
here=$(cd "$(dirname "$0")" && pwd)
vendor="$here/vendor"

for dir in styrmodul/logic sensormodul/logic protocol; do
    [ -d "$src/$dir" ] || { echo "not found: $src/$dir" >&2; exit 1; }
done

rm -rf "$vendor"
mkdir -p "$vendor/styrmodul" "$vendor/sensormodul" "$vendor/protocol"
cp "$src"/protocol/protocol.c "$src"/protocol/protocol.h "$vendor/protocol/"

for module in styrmodul sensormodul; do
    for f in "$src/$module"/logic/*.c "$src/$module"/logic/*.h; do
        # "#define NAME value" (not include guards, not function-like macros)
        awk '
            /^[ \t]*#[ \t]*define[ \t]+[A-Za-z_][A-Za-z0-9_]*[ \t]+[^ \t]/ {
                name = $0
                sub(/^[ \t]*#[ \t]*define[ \t]+/, "", name)
                sub(/[ \t].*/, "", name)
                print "#ifndef " name
                print
                print "#endif"
                next
            }
            { print }
        ' "$f" > "$vendor/$module/$(basename "$f")"
    done
done

commit=$(git -C "$src" rev-parse --short HEAD)
if git -C "$src" diff --quiet HEAD -- styrmodul/logic sensormodul/logic protocol; then
    dirty=no
else
    dirty=yes
fi
echo "copied from commit $commit; uncommitted changes in the copied files: $dirty"
