#!/bin/bash
# Put four showcase clips of the same scenario side by side (2 x 2, 1920 x 1080).
# Shorter clips hold their last frame until the longest one ends.
#   scripts/showcase_grid.sh docs/showcase/{dwb,rpp,mppi,arc}_dynamic_000.mp4 docs/showcase/compare_000.mp4
set -eu
[ $# -eq 5 ] || { echo "usage: $0 a.mp4 b.mp4 c.mp4 d.mp4 out.mp4"; exit 2; }
longest=0
for f in "$1" "$2" "$3" "$4"; do
  d=$(ffprobe -v error -show_entries format=duration -of csv=p=0 "$f")
  longest=$(python3 -c "print(max($longest, $d))")
done
pad=""
for i in 0 1 2 3; do
  pad+="[$i:v]scale=960:540,tpad=stop_mode=clone:stop_duration=$longest[v$i];"
done
ffmpeg -v error -y -i "$1" -i "$2" -i "$3" -i "$4" -filter_complex \
  "${pad}[v0][v1][v2][v3]xstack=inputs=4:layout=0_0|960_0|0_540|960_540,trim=duration=$longest[out]" \
  -map "[out]" -c:v libx264 -crf 21 -preset medium -pix_fmt yuv420p -movflags +faststart "$5"
echo "wrote $5 (${longest} s)"
