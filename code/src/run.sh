#!/bin/sh
set -e
here=$(cd "$(dirname "$0")" && pwd)
root=$(dirname "$here")
if ! cmp -s "$root/remote_link.h" "$root/remote/firmware/remote/remote_link.h"; then
    echo "remote_link.h differs from remote/firmware/remote/remote_link.h: copy the root one over"
    exit 1
fi
if ! cmp -s "$root/remote_link.h" "$root/marker_cam/remote_link.h"; then
    echo "remote_link.h differs from marker_cam/remote_link.h: copy the root one over"
    exit 1
fi
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
g++ -std=c++17 -Wall -Wextra -Werror -O1 -fsanitize=address,undefined \
    "$here/test_logic.cpp" -o "$out/test_logic"
"$out/test_logic"
