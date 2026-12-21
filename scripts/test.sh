#!/usr/bin/env bash
# Build and run every test in tests/ and every program in examples/ with
# ae: what CI runs, runnable anywhere ae is.
#
#   scripts/test.sh
#
# AE_TEST_SHARD=k/n runs part k of n (from 0): the module checks in part
# 0, the tests and benches whose place in tests/ or bench/ is k modulo n,
# and the examples and the golden trace in part n - 1. CI runs the Linux
# and Windows legs as two parts each, at once: built one after another,
# Windows's tests took 38 of its 45 minutes and Linux's 30 of its 33.
set -uo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root"
# The build's extra C flags (aether.toml), empty unless the caller sets them:
# AETHER_AEPHYSICS_CFLAGS=-mavx2 builds the wide contact solver at eight lanes a register.
export AETHER_AEPHYSICS_CFLAGS="${AETHER_AEPHYSICS_CFLAGS:-}"
mkdir -p target
failures=0
shard="${AE_TEST_SHARD:-0/1}"
part="${shard%/*}"
parts="${shard#*/}"
case "$part/$parts" in
    *[!0-9/]* | /* | */) echo "AE_TEST_SHARD is k/n, got $shard"; exit 2 ;;
esac
if [ "$parts" -lt 1 ] || [ "$part" -ge "$parts" ]; then
    echo "AE_TEST_SHARD is k/n with k < n, got $shard"
    exit 2
fi
last=$((parts - 1))
# The builds run AE_TEST_JOBS at a time (the machine's cores by default):
# one at a time they were most of the Windows leg's 45 minutes, about a
# minute a program. The programs then run one after another, in order, as
# before. xargs -P, not wait -n: macOS's bash is 3.2.
jobs="${AE_TEST_JOBS:-$(getconf _NPROCESSORS_ONLN 2>/dev/null || sysctl -n hw.ncpu 2>/dev/null || echo 2)}"
# The package built once as one library (Aether's docs/emit-lib.md, "A
# package as one library"), and the tests and benches built against it:
# each then compiles only its own code, about 2 s, where from source each
# compiled the whole engine again at -O3 (test_human 36 s on one core).
# ae takes the project of the directory it runs in, so these builds run
# outside the tree. A program the library cannot serve is built from
# source and named: test_determinism's @target("avx2") import, and a test
# calling a function that returns an array view, which the library's ABI
# leaves out. The examples are built from source, as a project uses the
# package. AE_TEST_FROM_SOURCE=1 builds every program from source.
# Until aether#4159, with MSYS2's UCRT64 gcc the library and each program
# link their own copy of the runtime: nothing here crosses it (no panic
# caught across, no actor), and the C library under both is the one
# Universal CRT.
lib_dir=""
outside=""
if [ "${AE_TEST_FROM_SOURCE:-0}" != 1 ]; then
    case "$(uname -s)" in
        MINGW* | MSYS* | CYGWIN*) ext=dll ;;
        Darwin) ext=dylib ;;
        *) ext=so ;;
    esac
    mkdir -p target/lib
    started=$(date +%s)
    if (unset AETHER_LIB_DIR; ae build --emit=lib --package aephysics --shared-runtime --with=fs,os,extern -o "target/lib/libaephysics.$ext") >target/lib/build.log 2>&1; then
        lib_dir="$root/target/lib"
        outside="$(mktemp -d)"
        # ae puts the library beside each program; the loader may look
        # only here.
        export LD_LIBRARY_PATH="$root/target:$lib_dir${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
        export DYLD_LIBRARY_PATH="$root/target:$lib_dir${DYLD_LIBRARY_PATH:+:$DYLD_LIBRARY_PATH}"
        echo "built the package library in $(( $(date +%s) - started )) s"
    else
        echo "the package library did not build (target/lib/build.log), so every program is built from source:"
        grep -i -m 5 "error" target/lib/build.log
    fi
fi
# build_all PREFIX FROM SOURCE...: each SOURCE built into target/PREFIX<name>
# against the library when FROM is lib and there is one (else, or when
# that fails, from source), its log beside it, and target/PREFIX<name>.built
# made when it built. It prints how long the builds took, in all and the
# slowest, which is most of a leg's time: what a CI change to the builds
# is measured by.
build_all() {
    prefix="$1"
    from="$2"
    shift 2
    lib=""
    [ "$from" != lib ] || lib="$lib_dir"
    started=$(date +%s)
    for source in "$@"; do
        name="$(basename "$source" .ae)"
        rm -f "target/$prefix$name.built" "target/$prefix$name.secs" "target/$prefix$name.source"
        printf '%s\n' "$source"
    done | AETHER_LIB_DIR="$root" xargs -P "$jobs" -I{} sh -c '
        name="$(basename "$1" .ae)"
        from=$(date +%s)
        if [ -n "$3" ] && (cd "$4" && unset AETHER_LIB_DIR && ae build "$5/$1" --lib "$3" --shared-runtime -o "$5/target/$2$name") >"target/$2$name.lib.log" 2>&1; then
            : >"target/$2$name.built"
        else
            [ -z "$3" ] || : >"target/$2$name.source"
            if ae build "$1" -o "target/$2$name" >"target/$2$name.log" 2>&1; then : >"target/$2$name.built"; fi
        fi
        echo "$(( $(date +%s) - from )) $name" >"target/$2$name.secs"
    ' sh {} "$prefix" "$lib" "$outside" "$root"
    secs="$(for source in "$@"; do cat "target/$prefix$(basename "$source" .ae).secs" 2>/dev/null; done | sort -rn)"
    kind="${prefix%_}"
    echo "built $# ${kind:-test} programs in $(( $(date +%s) - started )) s, $jobs at a time;" \
        "$(echo "$secs" | awk '{ s += $1 } END { print s }') s of builds, the slowest: $(echo "$secs" | head -3 | awk '{ printf "%s%s %d s", (NR > 1 ? ", " : ""), $2, $1 }')"
    if [ -n "$lib" ]; then
        sourced="$(for source in "$@"; do name="$(basename "$source" .ae)"; [ ! -f "target/$prefix$name.source" ] || printf ' %s' "$name"; done)"
        [ -z "$sourced" ] || echo "built from source, not against the library:$sourced"
    fi
}
# Every module checked whole first, and a warning fails it too. A module
# checked on its own once passed what a program importing it was refused
# (aether#2683, fixed in 0.806.0), so each is also checked as an import:
# the checks of the modules importing it and the tests' builds take every
# function of every imported module (aether#2613), and every module is
# imported by one.
checked=""
[ "$part" -ne 0 ] || checked="$(ls aephysics/*/module.ae)"
started=$(date +%s)
for module in $checked; do
    name="$(basename "$(dirname "$module")")"
    if ! AETHER_LIB_DIR="$root" ae check "$module" >"target/check_$name.log" 2>&1 || grep -q "warning\[" "target/check_$name.log"; then
        echo "FAIL  check $name"
        grep -A3 "error\[\|warning\[" "target/check_$name.log" | head -12
        failures=$((failures + 1))
    fi
done
[ -z "$checked" ] || echo "checked $(echo "$checked" | wc -l | tr -d ' ') modules in $(( $(date +%s) - started )) s"
# The benchmarks are built, not run (scripts/bench.sh runs them against
# the reference): nothing else builds them, so an API change could leave
# one behind unseen (bench/broad_phase.ae was, past AABBf).
# AE_TEST_SKIP_BENCH=1 skips them: one leg that builds them is enough to
# catch that, and the Windows leg, where each build takes a minute, sets
# it (#377). A part builds every n-th from the k-th, as for the tests.
benches=""
if [ "${AE_TEST_SKIP_BENCH:-0}" != 1 ]; then
    index=0
    for bench in bench/*.ae; do
        [ $((index % parts)) -ne "$part" ] || benches="$benches $bench"
        index=$((index + 1))
    done
fi
[ -z "$benches" ] || build_all bench_ lib $benches
for bench in $benches; do
    name="$(basename "$bench" .ae)"
    if [ ! -f "target/bench_$name.built" ]; then
        echo "FAIL  bench $name (build)"
        grep -A3 "error" "target/bench_$name.log" | head -12
        failures=$((failures + 1))
    fi
done
# This part's tests: every n-th from the k-th.
tests=""
index=0
for test in tests/test_*.ae; do
    [ $((index % parts)) -ne "$part" ] || tests="$tests $test"
    index=$((index + 1))
done
[ -z "$tests" ] || build_all "" lib $tests
for test in $tests; do
    name="$(basename "$test" .ae)"
    if [ ! -f "target/$name.built" ]; then
        echo "FAIL  $name (build)"
        grep -i "error" "target/$name.log" | head -5
        failures=$((failures + 1))
        continue
    fi
    exe="target/$name"
    [ -x "$exe" ] || exe="$exe.exe"
    if "$exe"; then
        echo "ok    $name"
    else
        echo "FAIL  $name"
        failures=$((failures + 1))
    fi
done
# The examples the README and docs/guide.md point to, built and run, so
# the documentation's programs keep working.
examples=""
[ "$part" -ne "$last" ] || examples="$(ls examples/*.ae)"
[ -z "$examples" ] || build_all example_ source $examples
for example in $examples; do
    name="$(basename "$example" .ae)"
    if [ ! -f "target/example_$name.built" ]; then
        echo "FAIL  example $name (build)"
        grep -i "error" "target/example_$name.log" | head -5
        failures=$((failures + 1))
        continue
    fi
    exe="target/example_$name"
    [ -x "$exe" ] || exe="$exe.exe"
    if "$exe" >"target/example_$name.out" 2>&1; then
        echo "ok    example $name"
    else
        echo "FAIL  example $name"
        tail -5 "target/example_$name.out"
        failures=$((failures + 1))
    fi
done
# The determinism scenes' every step against the golden trace: the same
# bits on every platform and build (#125). A deliberate change of results
# regenerates it with scripts/golden_trace.sh and says why in its commit.
if [ "$part" -eq "$last" ] && ! scripts/golden_trace.sh check; then
    failures=$((failures + 1))
fi
[ -z "$outside" ] || rmdir "$outside" 2>/dev/null
if [ "$failures" -ne 0 ]; then
    echo "$failures failure(s)"
    exit 1
fi
if [ "$parts" -gt 1 ]; then echo "every test of part $part of $parts passed"; else echo "every test passed"; fi
