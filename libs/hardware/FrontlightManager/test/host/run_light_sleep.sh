#!/bin/sh
# The X4 Pro's LEDC light with and without FREEINK_FRONTLIGHT_LS.
set -eu
cd "$(dirname "$0")"
BUILD_DIR=$(mktemp -d "${TMPDIR:-/tmp}/freeink-light-sleep.XXXXXX")
trap 'rm -rf "$BUILD_DIR"' EXIT
for flag in "" -DFREEINK_FRONTLIGHT_LS; do
  c++ -std=c++17 -Wall -Wextra -Werror -DFREEINK_DEVICE_X4PRO=1 $flag \
    -Istubs -I../../include -I../../../BoardConfig/include \
    test_light_sleep.cpp ../../src/FrontlightManager.cpp -o "$BUILD_DIR/test_light_sleep"
  "$BUILD_DIR/test_light_sleep"
done
