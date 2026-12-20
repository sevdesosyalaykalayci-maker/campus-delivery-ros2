#!/bin/bash
# compose.sh RAW OUT SPEED : crop the 4 windows out of the screen recording, build a clean 2x2 1920x1080 video with labels
RAW=$1; OUT=$2; SP=${3:-10}; CUT=$4   # CUT: optional "a,b" seconds of the raw to drop
PRE=""; [ -n "$CUT" ] && PRE="select='not(between(t\,${CUT%,*}\,${CUT#*,}))',setpts=N/15/TB,"
F=/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf
lab() { echo "drawtext=fontfile=$F:text='$1':x=14:y=12:fontsize=26:fontcolor=white:box=1:boxcolor=0x14213D@0.75:boxborderw=8"; }
ffmpeg -loglevel error -y -i $RAW -filter_complex "
[0:v]${PRE}setpts=PTS/$SP,fps=30,split=4[a][b][c][d];
[a]crop=748:421:155:102,scale=960:540,$(lab 'Robots map (RViz)  AMCL pose, plans')[tl];
[b]crop=841:473:1036:83,scale=960:540,$(lab 'Simulation (Gazebo), top view')[tr];
[c]crop=841:473:109:605,scale=960:540,$(lab 'heavy (Panther)')[bl];
[d]crop=841:473:1036:605,scale=960:540,$(lab 'agile (Jackal)')[br];
[tl][tr]hstack[top];[bl][br]hstack[bot];[top][bot]vstack,
drawtext=fontfile=$F:text='${SP}x speed':x=w-tw-16:y=h-th-14:fontsize=28:fontcolor=white:box=1:boxcolor=black@0.6:boxborderw=8[v]" \
 -map "[v]" -c:v libx264 -preset slow -crf 22 -pix_fmt yuv420p -movflags +faststart $OUT
