#!/usr/bin/env bash
# Writes the release page text for a tag: an introduction and a downloads table.
# Usage: release-notes.sh <tag> <repository> <dist-folder>
set -euo pipefail

tag=$1
repository=$2
dist=$3
base="https://github.com/$repository/releases/download/$tag"

size() {
  awk -v bytes="$(wc -c < "$1")" 'BEGIN { printf "%.1f MB", bytes / 1048576 }'
}

row() {
  local platform=$1 file=$2 notes=$3
  if [[ -f "$dist/$file" ]]; then
    echo "| $platform | [$file]($base/$file) | $(size "$dist/$file") | $notes |"
  fi
}

cat <<EOF
Robo-Sim simulates wheeled and walking robots, drones, and robot arms, and drives real ones with the same control program. The app is a single file with no installer.
EOF

# What's new: written by hand in CHANGES.md, never taken from commits. The
# section named like the tag, or else "Unreleased", without its heading.
changes="$(dirname "$0")/../../CHANGES.md"
section() {
  [[ -f "$changes" ]] || return 0
  awk -v want="## $1" '
    /^## / { inside = ($0 == want); next }
    inside { print }
  ' "$changes" | sed -e '/./,$!d' | sed -e ':a' -e '/^\n*$/{$d;N;ba' -e '}'
}
new=$(section "$tag")
[[ -n "$new" ]] || new=$(section Unreleased)
if [[ -n "$new" ]]; then
  printf '\n## What'"'"'s new\n\n%s\n' "$new"
fi

cat <<EOF

## Downloads

| Platform | File | Size | Notes |
| --- | --- | --- | --- |
EOF
row "Windows 10 and 11 (x64)" robo-sim-windows-x64.exe "Most Windows PCs."
row "Windows 11 on ARM" robo-sim-windows-arm64.exe "ARM devices."
row "Linux (x64)" robo-sim-linux-x64.tar.gz "Needs a Vulkan graphics driver."
row "Linux (ARM64)" robo-sim-linux-arm64.tar.gz "Needs a Vulkan graphics driver."
row "macOS 11 and later" robo-sim-macos-universal.zip "Universal app for Apple silicon and Intel Macs."
row "Robot tools, Linux (x64)" robo-tools-linux-x64.tar.gz "Programs without a window, for robots and servers."
row "Robot tools, Linux (ARM64)" robo-tools-linux-arm64.tar.gz "The same for Jetson and Raspberry Pi."

cat <<EOF

[SHA256SUMS.txt]($base/SHA256SUMS.txt) lists a checksum for each file.

## Getting started

1. Put the file in a folder you can write to. On Linux, extract the archive. On macOS, unzip it and move the app out of Downloads.
2. Open it. Windows may show a SmartScreen warning because the file is new and unsigned: choose **More info**, then **Run anyway**. On macOS, Control-click the app and choose **Open** the first time.
3. Turn on **⌖ Click to send** over the 3D view, or press **G**, and click on the floor to send the robot there.
EOF
