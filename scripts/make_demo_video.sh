#!/bin/bash
# Compose the demo video from a docker/run.sh recording.
#
#   bash scripts/make_demo_video.sh DEMO_OUTPUT_DIR [TARGET_SECONDS]
#
# Inputs (from docker/sar_demo.sh): gazebo.mp4 [+ gazebo_b.mp4], onboard.mp4,
#   times.txt, logs/chase_rec*.log, logs/onboard_rec.log
# Optional env:
#   SYNC_END=<epoch>  use the recordings only up to this wall-clock time, then append
#   TAIL=<seconds>    the last TAIL seconds of each recording (e.g. the landing) -
#                     for runs where the host was overloaded part-way through and the
#                     recorders stopped keeping wall-clock time.
# Outputs in DEMO_OUTPUT_DIR:
#   sar_demo_1080p.mp4   1920x1080 H.264 + silent AAC (LinkedIn / full quality)
#   sar_demo_github.mp4  1280x720, < 10 MB (GitHub README upload limit)
set -euo pipefail
D="$(realpath "$1")"; TARGET=${2:-150}
FONT=/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf
FONTB=/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf
py() { python3 -c "print($1)"; }
epoch() { grep -o 'start_epoch=[0-9.]*' "$1" | cut -d= -f2; }
dur() { ffprobe -v error -show_entries format=duration -of csv=p=0 "$1"; }
enc="-c:v libx264 -preset veryfast -crf 16 -pix_fmt yuv420p"

# --- 1. one continuous main-view file (chase camera, possibly restarted once) ------------
if [ -f "$D/logs/chase_rec.log" ]; then t_gz=$(epoch "$D/logs/chase_rec.log"); else t_gz=$(awk '/^record_start/{print $2}' "$D/times.txt"); fi
if [ -f "$D/gazebo_b.mp4" ]; then
  cut=$(py "round($(epoch "$D/logs/chase_rec_b.log") - $t_gz, 3)")
  ffmpeg -loglevel error -y -i "$D/gazebo.mp4" -i "$D/gazebo_b.mp4" -filter_complex \
    "[0:v]trim=0:$cut,setpts=PTS-STARTPTS,scale=1920:1080,fps=15[a];[1:v]setpts=PTS-STARTPTS,scale=1920:1080,fps=15[b];[a][b]concat=n=2:v=1[v]" \
    -map "[v]" $enc "$D/_chase.mp4"
else
  ffmpeg -loglevel error -y -i "$D/gazebo.mp4" -vf scale=1920:1080,fps=15 $enc "$D/_chase.mp4"
fi
t_ob=$(epoch "$D/logs/onboard_rec.log")
ss_gz=$(py "max(0.0, round($t_ob - $t_gz, 3))")      # align both on the wall clock
ss_ob=$(py "max(0.0, round($t_gz - $t_ob, 3))")

# --- 2. picture-in-picture: chase view + onboard YOLO view --------------------------------
pip() {  # $1 out, $2 chase start, $3 onboard start, $4 length ('' = to the end)
  local len=${4:+-t $4}
  ffmpeg -loglevel error -y -ss "$2" $len -i "$D/_chase.mp4" -ss "$3" $len -i "$D/onboard.mp4" -filter_complex \
    "[1:v]scale=560:-2,pad=iw+8:ih+8:4:4:color=white[p];[0:v][p]overlay=W-w-24:24:shortest=1,fps=15[v]" \
    -map "[v]" $enc "$1"
}
if [ -n "${SYNC_END:-}" ]; then
  TAIL=${TAIL:-60}
  pip "$D/_p1.mp4" "$ss_gz" "$ss_ob" "$(py "round($SYNC_END - max($t_gz, $t_ob), 3)")"
  pip "$D/_p2.mp4" "$(py "$(dur "$D/_chase.mp4") - $TAIL")" "$(py "$(dur "$D/onboard.mp4") - $TAIL")" ""
  printf "file '%s'\n" "$D/_p1.mp4" "$D/_p2.mp4" > "$D/_plist.txt"
  ffmpeg -loglevel error -y -f concat -safe 0 -i "$D/_plist.txt" -c copy "$D/_pip.mp4"
else
  pip "$D/_pip.mp4" "$ss_gz" "$ss_ob" ""
fi
speed=$(py "max(1.0, round($(dur "$D/_pip.mp4") / $TARGET, 2))")
echo "picture-in-picture $(dur "$D/_pip.mp4")s -> speed x$speed"

# --- 3. captions + time-lapse --------------------------------------------------------------
# (the simulation runs slower than real time in the container, so no speed factor is shown)
ffmpeg -loglevel error -y -i "$D/_pip.mp4" -vf "
    drawbox=x=0:y=ih-64:w=iw:h=64:color=black@0.55:t=fill,
    drawtext=fontfile=$FONTB:text='Autonomous UAV Search and Rescue':x=24:y=h-52:fontsize=26:fontcolor=white,
    drawtext=fontfile=$FONT:text='ArduPilot SITL  |  ROS 2 Humble  |  Gazebo Harmonic  |  YOLOv8n-pose':x=24:y=h-22:fontsize=17:fontcolor=white@0.85,
    drawtext=fontfile=$FONTB:text='Time-lapse':x=w-tw-24:y=h-44:fontsize=24:fontcolor=0xFFC14D,
    setpts=PTS/${speed},fps=30,format=yuv420p" -c:v libx264 -preset medium -crf 20 "$D/_main.mp4"

# --- 4. title and end cards ------------------------------------------------------------------
card() {  # $1 out  $2 title  $3 line2  $4 line3
  ffmpeg -loglevel error -y -f lavfi -i "color=c=0x0d1b2a:s=1920x1080:d=4:r=30" -vf "
    drawtext=fontfile=$FONTB:text='$2':x=(w-tw)/2:y=h/2-110:fontsize=58:fontcolor=white,
    drawtext=fontfile=$FONT:text='$3':x=(w-tw)/2:y=h/2:fontsize=34:fontcolor=0xBFD7EA,
    drawtext=fontfile=$FONT:text='$4':x=(w-tw)/2:y=h/2+70:fontsize=28:fontcolor=0x8FA9BF,
    fade=t=in:st=0:d=0.6,fade=t=out:st=3.4:d=0.6,format=yuv420p" \
    -c:v libx264 -preset medium -crf 18 "$1"
}
card "$D/_title.mp4" "Vision-Based Autonomous UAV Search and Rescue" \
     "ArduPilot SITL + ROS 2 + YOLOv8n-pose person detection" \
     "Dena Qatry  -  MSc Artificial Intelligence, BSBI  -  2026"
card "$D/_end.mp4" "Take-off  >  Search  >  Verify  >  Report  >  Return  >  Land" \
     "Fully autonomous, no manual intervention" \
     "github.com/Dena7Qatry/ardupilot-ros2-uav-sar"

# --- 5. final files ----------------------------------------------------------------------------
printf "file '%s'\n" "$D/_title.mp4" "$D/_main.mp4" "$D/_end.mp4" > "$D/_list.txt"
ffmpeg -loglevel error -y -f concat -safe 0 -i "$D/_list.txt" \
  -f lavfi -i anullsrc=channel_layout=stereo:sample_rate=48000 \
  -map 0:v -map 1:a -shortest -c:v libx264 -preset medium -crf 20 -pix_fmt yuv420p \
  -c:a aac -b:a 128k -movflags +faststart "$D/sar_demo_1080p.mp4"

len=$(dur "$D/sar_demo_1080p.mp4")
kbps=$(py "int(9.0*8*1024/$len)")
( cd "$D" && ffmpeg -loglevel error -y -i sar_demo_1080p.mp4 -vf scale=1280:-2 -c:v libx264 -b:v ${kbps}k -pass 1 -an -f mp4 /dev/null \
  && ffmpeg -loglevel error -y -i sar_demo_1080p.mp4 -vf scale=1280:-2 -c:v libx264 -b:v ${kbps}k -pass 2 -an -movflags +faststart sar_demo_github.mp4 \
  && rm -f ffmpeg2pass-0.log* )
rm -f "$D"/_*.mp4 "$D"/_*list.txt
ls -la "$D"/sar_demo_*.mp4
