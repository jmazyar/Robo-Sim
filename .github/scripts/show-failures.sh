#!/usr/bin/env bash
# Turns what failed in a log into error notes on the run's summary page, so the
# cause can be read without opening (or downloading) the whole log.
#   show-failures.sh cargo LOG          one note per failed test, and build errors
#   show-failures.sh tail LOG TITLE     the last lines of LOG as one note
#   show-failures.sh all LOG TITLE      all of LOG, in as many notes as it takes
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
# Without colours, which would hide the "error" at the start of a line.
plain=$(mktemp)
sed -E 's/\x1b\[[0-9;]*[A-Za-z]//g' "$log" > "$plain"
log=$plain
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
  all)
    # All of it, in notes of up to 3000 characters, as a note holds no more.
    chunk=""
    while IFS= read -r line; do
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
