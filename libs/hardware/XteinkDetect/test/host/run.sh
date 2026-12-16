#!/bin/sh
# The two builds from README.md: the X3 stock protocol with the X4 regression checks, and the X4 Pro panel ID.
set -eu
cd "$(dirname "$0")"
BUILD_DIR=$(mktemp -d "${TMPDIR:-/tmp}/freeink-xteink-detect.XXXXXX")
trap 'rm -rf "$BUILD_DIR"' EXIT
build() {
  name=$1
  shift
  c++ -std=c++17 -Wall -Wextra -Werror "$@" \
    -Istubs -I../../../BoardConfig/include -I../../include \
    test_display_probe.cpp ../../src/XteinkDetect.cpp -o "$BUILD_DIR/$name"
  "$BUILD_DIR/$name"
}
build x3_x4 -DFREEINK_DEVICE_X3=1 -DFREEINK_DEVICE_X4=1
build x4pro -DFREEINK_DEVICE_X4PRO=1
