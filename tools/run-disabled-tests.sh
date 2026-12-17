#!/usr/bin/env bash
# Runs the disabled tests of a build (the DISABLED_ tests, which ctest lists
# as "Disabled" and doesn't run) and checks that each one still fails: a
# disabled test waits for the fix of a known bug, so one that passes means
# the bug may be fixed, or the test no longer shows it. Then check the issue
# the test names, and enable the test.
#
# Usage:
#   tools/run-disabled-tests.sh [options] BUILD_DIR
#
#   BUILD_DIR  A build configured with -DBUILD_TESTING=ON and built.
#
# The tests are those ctest registers as disabled, run with the command ctest
# would use (gtest_discover_tests adds --gtest_also_run_disabled_tests to it),
# each in its own process: a test that crashes doesn't stop the others.
#
# Each test is reported as:
#   FAIL       it fails, as expected;
#   CRASH      it was killed by a signal (segfault, failed assertion);
#   SANITIZER  a sanitizer reported an error (use after free, leak);
#   TIMEOUT    it ran longer than its time limit;
#   PASS       it passes: the bug it waits for may be fixed;
#   ERROR(N)   it couldn't be run, or exited with another status N.
# PASS and ERROR count against the exit status. A test that fails may fail for
# another reason than the bug it names: compare its output (-l) with the
# issue.
#
# Options:
#   -C CONFIG  The configuration, for multi-config generators (as ctest -C).
#   -j N       Run N tests at once (default: the number of CPUs).
#   -l DIR     Keep the output of each test in DIR/<test name>.log.
#   -t SEC     Time limit of a test without a TIMEOUT property (default 1500,
#              as ctest's).
#
# Exit status: 0 if every disabled test fails, 1 if one passes, 2 if one
# couldn't be run or on another error.
# Needs ctest, jq and GNU timeout.

set -euo pipefail

usage() { sed -n '2,/^$/s/^# \{0,1\}//p' "$0" >&2; exit 2; }

config=()
jobs=$(nproc 2>/dev/null || echo 2)
logdir=
default_timeout=1500
while getopts "C:j:l:t:h" opt; do
    case $opt in
        C) config=(-C "$OPTARG") ;;
        j) jobs=$OPTARG ;;
        l) logdir=$OPTARG ;;
        t) default_timeout=$OPTARG ;;
        *) usage ;;
    esac
done
shift $((OPTIND - 1))
[ $# -eq 1 ] || usage
build=$1
[ -f "$build/CTestTestfile.cmake" ] || {
    echo "$build is not a build with tests (no CTestTestfile.cmake)" >&2
    exit 2
}

if [ -n "$logdir" ]; then
    mkdir -p "$logdir"
else
    logdir=$(mktemp -d)
    trap 'rm -rf "$logdir"' EXIT
fi

# One line per disabled test, its fields separated by the unit separator
# (\x1f): name, working directory, time limit, environment (';'-separated, as
# ctest stores it), command (a JSON array). Not tabs: read merges adjacent
# whitespace separators, so an empty field would shift the next ones.
sep=$'\x1f'
tests=$(cd "$build" && ctest "${config[@]}" --show-only=json-v1 | jq -r '
    .tests[]
    | (.properties // [] | map({(.name): .value}) | add // {}) as $p
    | select($p.DISABLED == true)
    | [.name, ($p.WORKING_DIRECTORY // ""), ($p.TIMEOUT // 0 | tostring),
       ($p.ENVIRONMENT // [] | join(";")), (.command | tojson)]
    | join("\u001f")')

if [ -z "$tests" ]; then
    echo "No disabled tests in $build."
    exit 0
fi

# Runs one test and prints "<status>\t<name>".
run_one() {
    local name=$1 wd=$2 limit=$3 envs=$4 command=$5
    local log="$logdir/${name//\//_}.log"
    local -a cmd env_args=()
    mapfile -t cmd < <(jq -r '.[]' <<<"$command")
    [ "$limit" = 0 ] && limit=$default_timeout
    if [ -n "$envs" ]; then
        IFS=';' read -ra env_args <<<"$envs"
    fi
    local rc=0
    # The outer redirection hides the shell's own report of a crash
    # ("Segmentation fault"): the table reports it.
    { (cd "${wd:-$build}" &&
        env "${env_args[@]}" timeout "$limit" "${cmd[@]}") >"$log" 2>&1; } \
        2>/dev/null || rc=$?
    local status
    if [ $rc -eq 0 ]; then
        status=PASS
    elif [ $rc -eq 124 ]; then
        status=TIMEOUT
    elif grep -qE '^(==[0-9]+==ERROR: [A-Za-z]+Sanitizer|.*: runtime error: )' "$log"; then
        status=SANITIZER
    elif [ $rc -gt 128 ]; then
        status=CRASH
    elif [ $rc -eq 1 ]; then
        # The exit status of a gtest test that fails.
        status=FAIL
    else
        status="ERROR($rc)"
    fi
    printf '%s\t%s\n' "$status" "$name"
}

results=$(
    while IFS=$sep read -r name wd limit envs command; do
        while [ "$(jobs -rp | wc -l)" -ge "$jobs" ]; do wait -n; done
        run_one "$name" "$wd" "$limit" "$envs" "$command" &
    done <<<"$tests"
    wait
)
results=$(sort -t$'\t' -k2 <<<"$results")

printf '%-10s %s\n' STATUS TEST
while IFS=$'\t' read -r status name; do
    printf '%-10s %s\n' "$status" "$name"
done <<<"$results"

passed=$(awk -F'\t' '$1 == "PASS" {n++} END {print n + 0}' <<<"$results")
errors=$(awk -F'\t' '$1 ~ /^ERROR/ {n++} END {print n + 0}' <<<"$results")
total=$(wc -l <<<"$results")
echo
if [ "$passed" -gt 0 ]; then
    echo "$passed of $total disabled tests pass: the bugs they wait for may" \
         "be fixed. Check their issues and enable the tests."
fi
if [ "$errors" -gt 0 ]; then
    echo "$errors of $total disabled tests couldn't be run (ERROR); see" \
         "their output with -l."
    exit 2
fi
[ "$passed" -eq 0 ] || exit 1
echo "All $total disabled tests still fail."
