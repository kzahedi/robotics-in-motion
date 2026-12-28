#!/bin/zsh
# zsh motion/film.sh joints/revolute.py joints/planar.py ...: renders each film with two Blenders and makes films/<name>.mp4. Can be stopped and started again.
cd ${0:A:h:h}; B=${BLENDER:-/Applications/Blender.app/Contents/MacOS/Blender}
for f in $@; do n=${f:t:r}; o=films/pictures/$n; mkdir -p $o
  for k in 0 1; do $B -b --factory-startup -P motion/render.py -- $f $o --part $k/2 2>&1 | grep "Error\|line " & done; wait
  ffmpeg -y -loglevel error -framerate 25 -i $o/%05d.png -c:v libx264 -crf 16 -preset slow -pix_fmt yuv420p -movflags +faststart films/$n.mp4 && echo "$(date +%H:%M) $n $(ls $o | wc -l) pictures"
done
