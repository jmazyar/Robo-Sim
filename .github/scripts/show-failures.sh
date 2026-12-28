#!/usr/bin/env bash
# Turns what failed in a log into error notes on the run's summary page, so the
# cause can be read without opening (or downloading) the whole log.
#   show-failures.sh cargo LOG          one note per failed test, and build errors
#   show-failures.sh nextest LOG JUNIT  the same for cargo nextest, from its JUnit file
#   show-failures.sh tail LOG TITLE     the last lines of LOG as one note
#   show-failures.sh all LOG TITLE      all of LOG, in as many notes as it takes
set -uo pipefail
kind=$1 log=$2

noted=0
note() { # title, text
  noted=$((noted + 1))
  local text=${2:0:3500}
  text=${text//'%'/'%25'}
  text=${text//$'\r'/}
  text=${text//$'\n'/'%0A'}
  # No carriage returns, from Windows line ends, in the title either: the
  # runner takes one for the end of the line, and drops the broken note.
  local title=${1//$'\r'/}
  title=${title//'%'/'%25'}
  title=${title//:/'%3A'}
  title=${title//,/'%2C'}
  echo "::error title=$title::$text"
}

[[ -f "$log" ]] || exit 0
# Without colours, which would hide the "error" at the start of a line, and
# without the carriage returns of Windows line ends, which would hide the end.
plain=$(mktemp)
sed -E 's/\x1b\[[0-9;]*[A-Za-z]//g; s/\r//g' "$log" > "$plain"
log=$plain
# Compile errors: each "error..." line with the lines that follow it, but not
# the lines that only say that tests failed.
build_errors() {
  local errors
  errors=$(grep -v -E '^error: (test failed|test run failed|[0-9]+ targets? failed)' "$log" | grep -E -A12 '^error(\[|:)' | head -n 80)
  [[ -n "$errors" ]] && note "Build error" "$errors"
}

# One note per block of a file: blocks end with \x1e, and their first line
# names the test. GitHub shows only the first notes of a step, so when
# several tests failed, a first note names them all.
notes() { # file
  local names count
  # On Windows, Python writes Windows line ends.
  sed -i 's/\r//g' "$1"
  names=$(awk -v RS='\x1e' '{ sub(/^\n+/, ""); split($0, line, "\n"); if (line[1] != "") print line[1] }' "$1")
  count=$(grep -c . <<< "$names")
  if (( count > 1 )); then
    note "$count tests failed" "$names"
  fi
  while IFS= read -r -d $'\x1e' block; do
    block=${block#$'\n'}
    [[ -z "$block" ]] && continue
    note "Failed: ${block%%$'\n'*}" "$(tail -n 40 <<< "${block#*$'\n'}")"
  done < "$1"
}

case $kind in
  cargo)
    build_errors
    # Failed tests: the "---- name stdout ----" blocks.
    awk '
      /^---- .* stdout ----$/ { if (name) print "\x1e"; name = $2; print name; next }
      /^failures:$/ || /^test result:/ { if (name) { print "\x1e"; name = "" } next }
      name { print }
    ' "$log" > "$log.blocks"
    notes "$log.blocks"
    ;;
  nextest)
    build_errors
    junit=${3:-}
    # Each failed test, with what it printed and why it failed. The first
    # Python that runs: on Windows, `python3` may be a stub that does nothing.
    python=""
    for candidate in python python3; do
      if command -v "$candidate" > /dev/null && "$candidate" -c "" 2> /dev/null; then
        python=$candidate
        break
      fi
    done
    python_failed=0
    if [[ -f "$junit" && -n "$python" ]]; then
    "$python" - "$junit" > "$log.blocks" << 'EOF' || python_failed=1
import sys
import xml.etree.ElementTree as ET

# UTF-8 with plain line ends, also on Windows, where Python would otherwise
# write the local code page, and fail on any other character a test printed.
sys.stdout.reconfigure(encoding="utf-8", errors="replace", newline="\n")

for case in ET.parse(sys.argv[1]).iter("testcase"):
    why = case.find("failure")
    if why is None:
        why = case.find("error")
    if why is None:
        continue
    parts = [case.find("system-out"), case.find("system-err"), why]
    text = "\n".join((p.text or p.get("message") or "") for p in parts if p is not None)
    sys.stdout.write(f"{case.get('classname')} {case.get('name')}\n{text}\x1e")
EOF
    notes "$log.blocks"
    fi
    # Never silent: without notes from the JUnit file, or when reading it
    # failed half way, the lines of the log that name failed tests and why.
    if (( noted == 0 || python_failed )); then
      failed=$(grep -E -A8 "^\s*(FAIL|SIGSEGV|SIGABRT|TIMEOUT)\b|panicked at" "$log" | head -n 80)
      note "Tests failed" "${failed:-$(tail -n 40 "$log")}"
    fi
    ;;
  tail)
    note "$3" "$(tail -n 40 "$log")"
    ;;
  all)
    # All of it, in notes of up to 3000 characters, as a note holds no more.
    chunk=""
    while IFS= read -r line || [[ -n "$line" ]]; do
      if (( ${#chunk} + ${#line} > 3000 )); then
        note "$3" "$chunk"
        chunk=""
      fi
      chunk+="$line"$'\n'
    done < "$log"
    [[ -n "$chunk" ]] && note "$3" "$chunk"
    ;;
esac
exit 0
