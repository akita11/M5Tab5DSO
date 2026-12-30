#!/bin/sh
# 画面の確認用PNGを作る(PC, g++ と SDL2)。M5GFXの場所を M5GFX で指定
cd "$(dirname "$0")" ; : "${M5GFX:=../.pio/libdeps/tab5/M5GFX}"; mkdir -p /tmp/uio "${1:-shots}"
F="-O1 -std=gnu++17 -DM5GFX_BOARD=board_M5Tab5 -I$M5GFX/src $(sdl2-config --cflags)"
for f in $(find $M5GFX/src -name '*.cpp' -o -name '*.c'); do o=/tmp/uio/$(echo $f | tr '/.' '__').o; [ -f $o ] || case $f in *.c) gcc -O1 -I$M5GFX/src $(sdl2-config --cflags) -c $f -o $o;; *) g++ $F -c $f -o $o;; esac & done; wait
g++ $F -Wall ui_shot.cpp ../src/app.cpp ../src/ui.cpp ../src/acq.cpp ../src/scope_math.cpp /tmp/uio/*.o $(sdl2-config --libs) -lpthread -o /tmp/uis && /tmp/uis "${1:-shots}"
