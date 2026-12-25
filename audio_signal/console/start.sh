#!/bin/bash
# start.sh [GPU] : (re)start the String_World console on 127.0.0.1:8791
cd /home/ubuntu/av_eval/string_world_audio/console
source /home/ubuntu/String_World/String_World_Solver/env_local.sh
setsid nohup python server.py --port 8791 --gpu ${1:-0} > server.log 2>&1 &
