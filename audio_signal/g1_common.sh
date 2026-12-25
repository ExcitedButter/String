# g1_common.sh : sourced by the make_clips.sh of the G1 + dice scenes (diceshake, footsteps, dicedrop, diceclutter).
A=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); PY=${PY:-$A/../String_World_Solver/env/bin/python}; RUNS=$A/../String_World_Solver/FEM/output/output; GPU=${GPU:-0}
mux() { ffmpeg -y -loglevel error -i "$1" -i "$2" -c:v copy -c:a aac -b:a 192k -shortest "$3"; }     # mux VIDEO WAV OUT
abl() { local o=${2%.mp4}                                                                             # abl IN.mp4 OUT.mp4 : _mute / _mono / _swap next to OUT
  ffmpeg -y -loglevel error -i "$1" -c:v copy -af "volume=0" -c:a aac -b:a 192k ${o}_mute.mp4
  ffmpeg -y -loglevel error -i "$1" -c:v copy -af "pan=stereo|c0=0.5*c0+0.5*c1|c1=0.5*c0+0.5*c1" -c:a aac -b:a 192k ${o}_mono.mp4
  ffmpeg -y -loglevel error -i "$1" -c:v copy -af "pan=stereo|c0=c1|c1=c0" -c:a aac -b:a 192k ${o}_swap.mp4; }
mux_pad() { ffmpeg -y -loglevel error -i "$1" -i "$2" -c:v copy -af apad -c:a aac -b:a 192k -shortest "$3"; }  # mux_pad VIDEO WAV OUT : the video is longer than the sound; the sound is padded with silence
