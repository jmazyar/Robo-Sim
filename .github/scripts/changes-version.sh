#!/usr/bin/env bash
# Gives CHANGES.md's "## Unreleased" section the version of a published
# release, and starts a new, empty "## Unreleased" above it.
#   changes-version.sh v1.2.3 CHANGES.md
# Does nothing when the file already has a section for that version, or has
# no Unreleased section, so a release run again changes nothing.
set -euo pipefail

tag="$1"
file="$2"
if grep -qxF "## $tag" "$file"; then
  echo "$file already has a section for $tag."
  exit 0
fi
if ! grep -qxF "## Unreleased" "$file"; then
  echo "$file has no Unreleased section: nothing to name $tag."
  exit 0
fi
awk -v tag="$tag" '
  !done && $0 == "## Unreleased" { print; print ""; print "## " tag; done = 1; next }
  { print }
' "$file" > "$file.new"
mv "$file.new" "$file"
echo "CHANGES.md's Unreleased section is now $tag."
