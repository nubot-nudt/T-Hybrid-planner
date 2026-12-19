#!/bin/sh
# g++ wrapper: path_planner/CMakeLists.txt forces -std=c++11, but PCL 1.10
# (Ubuntu 20.04 / ROS Noetic) requires C++14. Rewrite the flag, keep the rest.
for a in "$@"; do
  shift
  case "$a" in
    -std=c++11|-std=c++0x) set -- "$@" -std=c++14 ;;
    *) set -- "$@" "$a" ;;
  esac
done
exec /usr/bin/g++ "$@"
