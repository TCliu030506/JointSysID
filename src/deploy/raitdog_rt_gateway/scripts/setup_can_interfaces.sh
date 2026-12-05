#!/bin/sh
set -eu

if [ "$#" -eq 0 ]; then
  echo "usage: $0 can2 [can3 can4 can5]" >&2
  exit 64
fi

for interface in "$@"; do
  case "$interface" in
    can2|can3|can4|can5) ;;
    *)
      echo "refusing unsupported CAN interface: $interface" >&2
      exit 64
      ;;
  esac
done

for interface in "$@"; do
  ip link set "$interface" down
  ip link set "$interface" type can bitrate 1000000 berr-reporting on restart-ms 100
  ip link set "$interface" up
  ip -s -details link show "$interface"
done
