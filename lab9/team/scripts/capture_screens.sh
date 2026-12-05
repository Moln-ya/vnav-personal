#!/usr/bin/env bash
# Re-run one SLAM system on a private virtual X display and save a screenshot every few
# seconds (for the report's "system running" figures). results/ and output/ are not touched.
#   usage: scripts/capture_screens.sh orbslam|kimera|ldso
#   env:   EVERY=8 (seconds between shots; use EVERY=1 for kimera, which takes ~30 s)
#           ZOOM_OUT=n (mouse-wheel steps on the 3D view)
# Needs: xvfb xdotool x11-utils xauth ffmpeg.  Frames -> .build/shots/<system>/NNNN.png
set -euo pipefail
LAB=$(cd "$(dirname "$0")/.." && pwd)
SYS=${1:?usage: $0 orbslam|kimera|ldso}
B=$LAB/.build/shots
OUT=$B/$SYS
HOST_HOME=${VNAV_HOST_HOME:-/srv/vnav2023/homes/xby}
HOST_LAB=$HOST_HOME${LAB#/root}
NUM=${XVFB_NUM:-99}
AUTH=$B/x/Xauth
SIZE=1920x1200
rm -rf "$OUT"; mkdir -p "$OUT" "$B/x" "$B/output/orbslam" "$B/output/kimera"

# virtual display, reachable over TCP by the SLAM containers (cookie authentication)
export DISPLAY=:$NUM XAUTHORITY=$AUTH
if ! xdpyinfo >/dev/null 2>&1; then
  rm -f "$AUTH"; touch "$AUTH"
  xauth -f "$AUTH" add ":$NUM" . "$(od -An -N16 -tx1 /dev/urandom | tr -d ' \n')"
  xauth -f "$AUTH" nlist ":$NUM" | sed 's/^..../ffff/' | xauth -f "$AUTH" nmerge -
  setsid Xvfb ":$NUM" -screen 0 ${SIZE}x24 -listen tcp -auth "$AUTH" >"$B/x/xvfb.log" 2>&1 </dev/null &
  sleep 2
fi

NAME=lab9-shot-$SYS
docker_run() {  # image [cmd...]
  docker rm -f "$NAME" >/dev/null 2>&1 || true
  docker run -d --name "$NAME" --network "${LAB9_NET:-robot-exp1_default}" \
    -v "$HOST_HOME/datasets/vnav":/datasets:ro -v "$HOST_LAB/.build/shots/output":/output \
    -v "$HOST_LAB/params":/kimera_params:ro -v "$HOST_LAB/.build/shots/x":/xauth:ro \
    -e DISPLAY="$(hostname -s | sed 's/^xby-vnav$/vnav-xby/'):$NUM" -e XAUTHORITY=/xauth/Xauth \
    -e LIBGL_ALWAYS_SOFTWARE=1 "$@" >/dev/null
}

case $SYS in
  orbslam) docker_run orbslam:latest ;;
  kimera)  docker_run kimera:latest bash run_kimera.sh -p /datasets/MH_01_easy_kimera ;;
  ldso)
    LDSO=${LDSO_DIR:-$HOME/vnav-builds/ldso}
    (cd "$LDSO" && exec env LD_LIBRARY_PATH="$HOME/vnav-builds/pangolin/lib" LIBGL_ALWAYS_SOFTWARE=1 \
      ./bin/run_dso_euroc preset=0 files="$HOME/datasets/vnav/MH_01_easy/mav0/cam0" \
      output="$OUT/results.txt") >"$OUT/run.log" 2>&1 &
    PID=$! ;;
  *) echo "unknown system $SYS" >&2; exit 1 ;;
esac

alive() {
  if [[ $SYS == ldso ]]; then kill -0 "$PID" 2>/dev/null && [[ ! -s $OUT/results.txt.noloop ]]
  else [[ $(docker inspect -f '{{.State.Running}}' "$NAME" 2>/dev/null) == true ]]; fi
}
stop() {
  if [[ $SYS == ldso ]]; then kill "$PID" 2>/dev/null || true
  else docker logs "$NAME" >"$OUT/run.log" 2>&1 || true; docker rm -f "$NAME" >/dev/null 2>&1 || true; fi
}
trap stop EXIT

win() { xwininfo -root -children | awk -v t="$1" '$0 ~ t && !/10x10/ {print $1; exit}'; }
arrange() {  # no window manager: put the windows side by side and zoom the 3D views out
  if [[ $SYS == orbslam ]]; then
    xdotool windowmove "$(win 'Current Frame')" 1040 0
    xdotool mousemove 13 16 click 1; sleep 1       # tick "Follow Camera"
    xdotool mousemove 85 70 click 1; sleep 1       # "Top View"
    xdotool mousemove 600 400 click --repeat "${ZOOM_OUT:-12}" --delay 150 5
    xdotool mousemove 1900 1190
  elif [[ $SYS == kimera ]]; then
    xdotool windowmove "$(win 'feature_tracks')" 0 0
    xdotool windowmove "$(win '3D Visualizer')" 780 0
    sleep 0.5; xdotool mousemove 1260 300 click --repeat "${ZOOM_OUT:-6}" --delay 100 5
    xdotool mousemove 1900 1190
  fi
}

i=0
while alive; do
  sleep "${EVERY:-8}"
  i=$((i + 1))
  if [[ $i == 2 ]]; then arrange || true; sleep 2; fi
  f=$(printf '%s/%04d' "$OUT" "$i")
  # top-level windows (id, geometry, title), kept next to each frame so figures can be cropped
  xwininfo -root -children | awk '/^ +0x/ && !/10x10|1x1\+/' >"$f.windows"
  ffmpeg -loglevel error -y -f x11grab -draw_mouse 0 -video_size $SIZE -i ":$NUM" -frames:v 1 "$f.png"
done
echo "→ $i frames in ${OUT#$LAB/}"
