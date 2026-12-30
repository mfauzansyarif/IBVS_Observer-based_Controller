#!/bin/bash
# Tandai kejadian di rekaman (rekam_uji.sh merekam /uji/penanda). Pakai: bash tandai.sh pasang_heave4 | lepas_heave4 | dorong_x ...
source /opt/ros/jazzy/setup.bash
TEKS=${1:?teks penanda, mis. pasang_heave4}
timeout 10 ros2 topic pub --once -w 1 /uji/penanda std_msgs/msg/String "{data: '$TEKS'}" >/dev/null && echo "[$(date +%H:%M:%S)] penanda: $TEKS" || echo "[GAGAL] penanda tidak terkirim (rekam_uji.sh jalan?)"
