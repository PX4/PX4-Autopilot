#!/usr/bin/env bash
# This script runs the fuzz tests from a given binary for a certain amount of time
set -eo pipefail

if [[ "$1" == "--help" || "$1" == "-h" || -z "$1" ]]; then
  echo "Usage: $0 <binary> [<duration>]"
  echo "duration can be for example 5m or 5h"
  exit 0
fi

binary="$1"
duration="$2"
[[ -z "$duration" ]] && duration="1m"

tests=$("$binary" --list_fuzz_tests | sed -n 's/^\[\*\] Fuzz test: //p')
if [[ -z "$tests" ]]; then
  echo "No fuzz tests found in $binary" >&2
  exit 1
fi

while IFS= read -r t; do
  echo "Running $t"
  "$binary" --fuzz="$t" --fuzz_for="$duration"
done <<< "$tests"
