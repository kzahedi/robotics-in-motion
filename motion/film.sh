#!/bin/zsh
# zsh motion/film.sh joints/revolute.py joints/planar.py ...: renders each film with two Blenders and makes films/<name>.mp4. Can be stopped and started again.
cd ${0:A:h:h}; bad=0; B=${BLENDER:-/Applications/Blender.app/Contents/MacOS/Blender}
for f in $@; do n=${f:t:r}; o=films/pictures/$n; mkdir -p $o
  for k in 0 1; do $B -b --factory-startup -P motion/render.py -- $f $o --part $k/2 2>&1 | grep "Error\|line " & done; wait
  have=$(ls $o | grep -c "^[0-9]*.png$"); want=$(cat $o/number.txt); if (( have < want )); then echo "$n is NOT finished: $have of $want pictures"; bad=1; continue; fi
  ffmpeg -y -loglevel error -framerate 25 -i $o/%05d.png -c:v libx264 -crf 16 -preset slow -pix_fmt yuv420p -movflags +faststart films/$n.mp4 && echo "$(date +%H:%M) $n $have pictures"
done
exit $bad
