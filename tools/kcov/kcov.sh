#!/bin/bash

me=$(python3 -c 'import os; print(os.path.realpath("'"$0"'"))')
WORKSPACE=$(dirname $(dirname $(dirname "${me}")))

# There must be ${WORKSPACE}/MODULE.bazel.
if [ ! -f "${WORKSPACE}/MODULE.bazel" ]; then
  echo "File not found: ${WORKSPACE}/MODULE.bazel"
  exit 1
fi

read -d '' DRAKE_KCOV_COMMAND << eof
kcov \
    "--include-path=${WORKSPACE}" \
    --verify \
    --python-parse=python3 \
    --exclude-pattern=third_party \
    "--replace-src-path=/proc/self/cwd:${WORKSPACE}" \
    "${TEST_UNDECLARED_OUTPUTS_DIR}/kcov"
eof

# Python targets are not instrumented: kcov only analyzes binaries with DWARF
# debugging symbols, and Bazel's Python wrappers do not hand control to kcov.
# (Python tests are filtered out of `--config=kcov` by `--test_lang_filters`;
# this only matters for a Python binary launched via `bazel run`.) Just run the
# target as usual.
if [[ $(file -b --mime -L "$1") == *text/x-*python* ]]; then
    exec "$@"
fi

eval ${DRAKE_KCOV_COMMAND} "$@"
