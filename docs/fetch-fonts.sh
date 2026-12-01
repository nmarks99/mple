#!/bin/sh
set -eu

rev=02bb50b082dad9ef8a0f33ac393839202b760223
base="https://raw.githubusercontent.com/JetBrains/JetBrainsMono/$rev"
dest="$(dirname "$0")/static/fonts/jetbrains-mono"

mkdir -p "$dest"
curl -fsSL -o "$dest/JetBrainsMono.woff2" "$base/fonts/webfonts/JetBrainsMono%5Bwght%5D.woff2"
curl -fsSL -o "$dest/JetBrainsMono-Italic.woff2" "$base/fonts/webfonts/JetBrainsMono-Italic%5Bwght%5D.woff2"
curl -fsSL -o "$dest/OFL.txt" "$base/OFL.txt"
