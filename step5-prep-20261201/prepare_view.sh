#!/usr/bin/env bash
set -euo pipefail
root=/home/misys/shared_dir/adp-step5-prep-20261201
view="$root/map-view"
mkdir "$view"
mkdir -p "$view/install/stack_master" "$view/stack_master/maps"
system_stack=/home/misys/forza_ws/race_stack/install/stack_master
for item in share lib; do ln -s "$system_stack/$item" "$view/install/stack_master/$item"; done
ln -s "$root/berlin" "$view/stack_master/maps/berlin"
