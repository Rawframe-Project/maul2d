#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Sirac Ozmen
#
# Runs one libFuzzer target, merges a corpus with it, or times it over a
# corpus, and reports a finding without its input.
#
#   tools/fuzz_target.sh TARGET [LIBFUZZER ARGUMENT...]
#   tools/fuzz_target.sh --merge [--set-cover] TARGET MERGED INPUT_DIR...
#   tools/fuzz_target.sh --times [--slow MS] TARGET INPUT_DIR...
#                        [-- LIBFUZZER ARGUMENT...]
#
# The target runs with an explicit seed, never 0 (which libFuzzer takes
# as "pick one"), and writes its findings to out/fuzz-crashes/NAME/ and
# its log to out/fuzz-logs/NAME.log; OUT overrides out. Both stay on the
# machine that ran it. Every run's log is public in CI, and libFuzzer
# prints a finding's input there as bytes, text and Base64, so on a
# finding this reports only the target, the kind of each finding (crash,
# leak, timeout, oom), the sanitizers' runtime error lines, the
# harness's own "FILE:LINE: expectation failed: ..." lines (the promise
# it broke and the values that broke it, never the input's bytes) and the
# report from its "==PID== ERROR:" line to its "SUMMARY:" line, all
# taken from the log above libFuzzer's first input dump.
#
# Neither the seed nor a finding's file name is printed. A run that
# starts from the committed seeds builds from public sources, so its
# seed would let anyone replay the finding, and the file name is the
# SHA-1 of the input, which gives a short input away. Both stay in the
# log on the machine that ran it.
#
# So that the maintainers can still replay a finding from CI, the
# finding's files and the target's log are sealed with age to the
# maintainers' key in tools/fuzz_recipient.txt, as
# out/fuzz-sealed/NAME.tar.age, which a fuzz job uploads as an artifact
# when it fails. Only the private key, which never leaves the
# maintainers' machine, opens it. Without age on the path the finding is
# not sealed and the report says so.
#
# The report goes to out/fuzz-reports/NAME.txt, written fresh by each
# run, and the script prints an error line and exits 1; it exits 0 when
# the target found nothing. A job that runs targets side by side prints
# the reports once they have all finished, so no report interleaves
# with another at any length, and clears them first, so that only this
# step's targets report:
#
#   rm -rf out/fuzz-reports
#   status=0
#   printf '%s\n' out/fuzz/fuzz_* |
#     xargs -P 4 -I {} tools/fuzz_target.sh {} ... || status=$?
#   cat out/fuzz-reports/*.txt 2>/dev/null || true
#   exit "$status"
#
# --merge minimizes INPUT_DIR... into MERGED with libFuzzer's -merge=1,
# which runs every input again. Its log stays on the machine too, and it
# prints one line. libFuzzer's merge exits 0 even when an input crashes,
# so the script looks for a finding itself (a new file under
# out/fuzz-crashes/NAME/ or a sanitizer report in the log) and reports
# it as a run does, exiting 1, so that a corpus holding a finding is not
# saved. --set-cover merges with -set_cover_merge=1, which keeps fewer
# inputs for the same coverage and takes a little longer.
#
# --times runs every input once and prints numbers alone: how many
# inputs, their seconds, the longest, how many inputs and seconds lie in
# each band of time, and the edges and features they cover together, for
# which it reads them a second time. libFuzzer names each input as it
# times it, so its log stays on the machine as well. With --slow, an
# input that takes longer than MS milliseconds is a finding of the kind
# "slow", kept, sealed and reported like a crash. An input that ends the
# target is kept as "unfinished", since libFuzzer writes no finding for
# an input it was given by name. Without any input the target does not
# run, since libFuzzer would start to fuzz.
#
# AddressSanitizer's register dump is turned off: registers may hold the
# input's bytes.
set -euo pipefail

usage() {
  echo "usage: tools/fuzz_target.sh TARGET [LIBFUZZER ARGUMENT...]" >&2
  echo "       tools/fuzz_target.sh --merge [--set-cover] TARGET MERGED INPUT_DIR..." >&2
  echo "       tools/fuzz_target.sh --times [--slow MS] TARGET INPUT_DIR... [-- LIBFUZZER ARGUMENT...]" >&2
  exit 2
}
mode=run
merge=-merge=1
slow=
case ${1:-} in
  --merge)
    mode=merge
    shift
    if [ "${1:-}" = --set-cover ]; then
      merge=-set_cover_merge=1
      shift
    fi
    [ $# -ge 3 ] || usage
    ;;
  --times)
    mode="times"
    shift
    if [ "${1:-}" = --slow ]; then
      slow=${2:-}
      [[ $slow =~ ^[0-9]+$ ]] || usage
      shift 2
    fi
    [ $# -ge 2 ] || usage
    ;;
esac
[ $# -ge 1 ] || usage
export ASAN_OPTIONS="${ASAN_OPTIONS:+$ASAN_OPTIONS:}dump_registers=0"
target=$1
shift
name=$(basename "$target")
out=${OUT:-out}
crashes="$out/fuzz-crashes/$name"
log="$out/fuzz-logs/$name.log"
report="$out/fuzz-reports/$name.txt"
stamp="$out/fuzz-logs/$name.start"
mkdir -p "$crashes" "$out/fuzz-logs" "$out/fuzz-reports"
rm -f "$report"
touch "$stamp"

# Whether the run that wrote the log left a finding.
found() {
  [ -n "$(find "$crashes" -maxdepth 1 -type f -newer "$stamp")" ] ||
    grep -q -E '^==[0-9]+== *ERROR: |: runtime error: ' "$log"
}

# Keeps the inputs a list on stdin names as findings of the kind $1. The
# list is read from the log, where the target may print what it likes, so
# only a path that was among the inputs is taken, and an error, which
# would name it, goes to the log.
keep() {
  local kind=$1 input sum
  while IFS= read -r input; do
    grep -q -z -F -x -e "$input" "$inputs" || continue
    { sum=$(sha1sum <"$input") && cp -- "$input" "$crashes/$kind-${sum%% *}"; } 2>>"$log" || return 1
  done
}

if [ "$mode" = merge ]; then
  log="$out/fuzz-logs/$name.merge.log"
  merged=$1
  shift
  mkdir -p "$merged"
  if "$target" "$merge" -artifact_prefix="$crashes/" "$merged" "$@" >"$log" 2>&1 &&
    ! found; then
    echo "$name: merged into $(find "$merged" -maxdepth 1 -type f | wc -l) files"
    exit 0
  fi
elif [ "$mode" = times ]; then
  log="$out/fuzz-logs/$name.times.log"
  inputs="$out/fuzz-logs/$name.inputs"
  dirs=()
  while [ $# -gt 0 ] && [ "$1" != -- ]; do
    dirs+=("$1")
    shift
  done
  [ $# = 0 ] || shift
  [ ${#dirs[@]} -gt 0 ] || usage
  find "${dirs[@]}" -type f -print0 | sort -z >"$inputs"
  if [ ! -s "$inputs" ]; then
    echo "$name: no inputs"
    exit 0
  fi
  ran=1
  xargs -0 "$target" "$@" -artifact_prefix="$crashes/" <"$inputs" >"$log" 2>&1 || ran=0
  given=$(tr -d -c '\0' <"$inputs" | wc -c)
  numbers=$(awk -v given="$given" '
    BEGIN { bands = split("10 30 100 300 1000 3000", below, " ") }
    /^Executed .* in [0-9]+ ms$/ {
      ms = $(NF - 1); count++; sum += ms
      if (ms > longest) longest = ms
      for (b = 1; b <= bands && ms >= below[b]; b++);
      n[b]++; time[b] += ms
    }
    END {
      printf "  %d of %d inputs ran, in %.1f s, the longest %d ms\n", count, given, sum / 1000, longest
      for (b = 1; b <= bands + 1; b++)
        printf "  %-13s %6d inputs %9.1f s\n", \
          (b > bands ? "3000 ms on" : "under " below[b] " ms"), n[b], time[b] / 1000
    }' "$log")
  if [ "$ran" = 0 ]; then
    awk '/^Running: / { if (open != "") print open; open = substr($0, 10) }
      /^Executed .* in [0-9]+ ms$/ { open = "" }
      END { if (open != "") print open }' "$log" >"$inputs.unfinished"
    keep unfinished <"$inputs.unfinished" || ran=0
  fi
  if [ -n "$slow" ]; then
    awk -v slow="$slow" '/^Executed .* in [0-9]+ ms$/ && $(NF - 1) + 0 > slow + 0 {
      sub(/^Executed /, ""); sub(/ in [0-9]+ ms$/, ""); print }' "$log" >"$inputs.slow"
    keep slow <"$inputs.slow" || ran=0
  fi
  if [ "$ran" = 1 ]; then
    # The first directory is where libFuzzer writes, so it gets an empty one.
    scratch=$(mktemp -d)
    "$target" "$@" -runs=0 -artifact_prefix="$crashes/" "$scratch" "${dirs[@]}" >>"$log" 2>&1 || ran=0
    rm -r "$scratch"
    covered=$(sed -n -E 's/^#[0-9]+[[:space:]]+INITED cov: ([0-9]+) ft: ([0-9]+) .*/  \1 edges and \2 features covered/p' "$log")
    numbers="$numbers${covered:+$'\n'$covered}"
  fi
  printf '%s\n' "$name:" "$numbers"
  if [ "$ran" = 1 ] && ! found; then
    exit 0
  fi
else
  seed=$(($(od -An -N4 -tu4 /dev/urandom) % 2147483647 + 1))
  echo "seed $seed" >"$log"
  if "$target" -seed="$seed" -artifact_prefix="$crashes/" "$@" >>"$log" 2>&1; then
    echo "$name: no finding"
    exit 0
  fi
fi

# Everything from the first line of libFuzzer's dump of an input on (its
# mutation line, the bytes, where it was written, its Base64) is never
# read. A merge's dump has no mutation line, so each form ends the part
# that is read.
head=$(sed -E '/^(MS: [0-9]|0x[0-9a-fA-F]{1,2},|artifact_prefix=|Base64: )/,$d' "$log")
{
  echo "$name:"
  # Only this run's findings, not those an earlier run left, by kind.
  find "$crashes" -maxdepth 1 -type f -newer "$stamp" -printf '%f\n' |
    sed 's/-.*//' | sort | uniq -c
  grep -E -m 5 '^[^ ]+:[0-9]+:[0-9]+: runtime error: ' <<<"$head" || true
  grep -E -m 5 '^[^ ]+:[0-9]+: expectation failed: ' <<<"$head" || true
  # head may close the pipe early on a long report; that is not an error.
  sed -n '/^==[0-9]*== *ERROR: /,/^SUMMARY: /p' <<<"$head" | head -n 80 || true
} >"$report"
recipient=$(dirname "$0")/fuzz_recipient.txt
sealed="$out/fuzz-sealed/$name.tar.age"
if command -v age >/dev/null && [ -s "$recipient" ]; then
  mkdir -p "$out/fuzz-sealed"
  if { find "$crashes" -maxdepth 1 -type f -newer "$stamp" -print; echo "$log"; } |
    tar -cf - -T - 2>/dev/null | age -R "$recipient" -o "$sealed"; then
    echo "sealed for the maintainers: $sealed" >>"$report"
  else
    rm -f "$sealed"
    echo "not sealed: age failed" >>"$report"
  fi
else
  echo "not sealed: age or $recipient is missing" >>"$report"
fi
echo "::error::$name found something"
exit 1
