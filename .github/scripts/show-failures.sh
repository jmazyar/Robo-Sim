#!/usr/bin/env bash
# Turns what failed in a log into error notes on the run's summary page, so the
# cause can be read without opening (or downloading) the whole log.
#   show-failures.sh cargo LOG          one note per failed test, and build errors
#   show-failures.sh tail LOG TITLE     the last lines of LOG as one note
set -uo pipefail
kind=$1 log=$2

note() { # title, text
  local text=${2:0:3500}
  text=${text//'%'/'%25'}
  text=${text//$'\r'/}
  text=${text//$'\n'/'%0A'}
  local title=${1//'%'/'%25'}
  title=${title//:/'%3A'}
  title=${title//,/'%2C'}
  echo "::error title=$title::$text"
}

[[ -f "$log" ]] || exit 0
case $kind in
  cargo)
    # Compile errors: each "error..." line with the lines that follow it.
    errors=$(grep -E -A12 '^error(\[|:)' "$log" | grep -v -E '^error: (test failed|[0-9]+ targets? failed)' | head -n 80)
    [[ -n "$errors" ]] && note "Build error" "$errors"
    # Failed tests: the "---- name stdout ----" blocks.
    awk '
      /^---- .* stdout ----$/ { if (name) print "\x1e"; name = $2; print name; next }
      /^failures:$/ || /^test result:/ { if (name) { print "\x1e"; name = "" } next }
      name { print }
    ' "$log" | while IFS= read -r -d $'\x1e' block; do
      block=${block#$'\n'}
      [[ -z "$block" ]] && continue
      note "Failed: ${block%%$'\n'*}" "$(tail -n 40 <<< "${block#*$'\n'}")"
    done
    ;;
  tail)
    note "$3" "$(tail -n 40 "$log")"
    ;;
esac
exit 0
