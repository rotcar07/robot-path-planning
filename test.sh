#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")"
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
g++ -std=c++17 -O2 -Wall -Wextra solver.cpp -o "$tmp/solve"
check_case() {
    result=$("$tmp/solve" < "$1.in")
    if [[ "$result" != "$2" ]]; then
        printf '%s.in expected %s, got %s\n' "$1" "$2" "$result" >&2
        exit 1
    fi
    printf '%s.in OK (%s)\n' "$1" "$result"
}
check_case example 12
check_case debt 4
check_case sample 3
check_case counter 13
check_case counter2 17
check_case deep 26
check_case unsat 'No solution!'
