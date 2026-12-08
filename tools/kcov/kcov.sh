#!/bin/bash

me=$(python3 -c 'import os; print(os.path.realpath("'"$0"'"))')
WORKSPACE=$(dirname $(dirname $(dirname "${me}")))

# There must be ${WORKSPACE}/MODULE.bazel.
if [ ! -f "${WORKSPACE}/MODULE.bazel" ]; then
  echo "File not found: ${WORKSPACE}/MODULE.bazel"
  exit 1
fi

exec kcov \
    "--include-path=${WORKSPACE}" \
    --verify \
    --exclude-pattern=third_party \
    "--replace-src-path=/proc/self/cwd:${WORKSPACE}" \
    "${TEST_UNDECLARED_OUTPUTS_DIR}/kcov" \
    "$@"
