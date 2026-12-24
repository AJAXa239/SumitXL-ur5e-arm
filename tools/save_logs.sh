#!/bin/bash
d=~/mission_logs/$(date +%Y%m%d_%H%M)
mkdir -p "$d"
cp /tmp/{bt,pick,nav2,moveit,sim,fingers}.log /tmp/nav_trace.csv "$d"/ 2>/dev/null
ls "$d"
