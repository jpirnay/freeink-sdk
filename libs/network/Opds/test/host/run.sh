#!/bin/sh
set -eu
# Unset: ASan and UBSan. Empty where they do not link (MinGW): SANITIZERS= sh <this script>
SANITIZERS=${SANITIZERS-'-fsanitize=address,undefined'}
cd "$(dirname "$0")"
BUILD_DIR="${TMPDIR:-/tmp}/freeink-opds-host-tests"
mkdir -p "$BUILD_DIR"
c++ -std=c++17 -Wall -Wextra ${CXXFLAGS:-} $SANITIZERS \
  -Istubs -I../../include -I../../../JsonSax/include -I../../../SecureNet/include \
  ../../src/*.cpp ../../../JsonSax/src/StreamingJsonParser.cpp \
  test_client.cpp -lexpat -o "$BUILD_DIR/test_client"
"$BUILD_DIR/test_client"
c++ -std=c++17 -Wall -Wextra -Werror -I../../include test_entries_fitting.cpp -o "$BUILD_DIR/test_entries_fitting"
"$BUILD_DIR/test_entries_fitting"
