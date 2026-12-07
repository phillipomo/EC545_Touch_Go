#!/bin/sh
# Builds tagcore + patched apriltag as a Windows DLL for test_tagcore.py.
# usage: sh build_host.sh <apriltag source dir>
set -e
A=${1:-/c/esp/touchgo/apriltag}
D=$(cd "$(dirname "$0")" && pwd)
gcc -shared -O2 -std=gnu11 -w -fsingle-precision-constant -I"$A" -I"$A/common" -o "$D/tagcore.dll" \
  "$D/tagdet/tagcore.c" "$A"/apriltag.c "$A"/apriltag_quad_thresh.c "$A"/tag36h11.c \
  "$A"/common/g2d.c "$A"/common/homography.c "$A"/common/image_u8.c "$A"/common/image_u8_parallel.c \
  "$A"/common/image_u8x3.c "$A"/common/matd.c "$A"/common/pam.c "$A"/common/pjpeg.c "$A"/common/pjpeg-idct.c \
  "$A"/common/pnm.c "$A"/common/pthreads_cross.c "$A"/common/string_util.c "$A"/common/svd22.c \
  "$A"/common/time_util.c "$A"/common/workerpool.c "$A"/common/zarray.c "$A"/common/zhash.c \
  "$A"/common/zmaxheap.c -static -lpthread -lws2_32 -lwinmm
