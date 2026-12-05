#!/bin/sh
set -eu

if [ "$#" -lt 1 ] || [ "$#" -gt 3 ]; then
  echo "usage: $0 root@host [identification-binary] [identification-config]" >&2
  exit 64
fi

target=$1
script_dir=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
repo_root=$(CDPATH= cd -- "$script_dir/../../../../" && pwd)
binary=${2:-"$repo_root/build/raitdog_parameter_identification_aarch64/single_module_identification"}
config=${3:-"$repo_root/src/tools/raitdog_parameter_identification/config/tronlong_can2_motor_04_identification.yaml"}

case "$target" in
  *@*) ;;
  *) echo "target must use user@host form" >&2; exit 64 ;;
esac

if [ ! -f "$binary" ]; then
  echo "identification binary not found: $binary" >&2
  exit 66
fi
if [ ! -f "$config" ]; then
  echo "identification config not found: $config" >&2
  exit 66
fi

can_setup_script="$script_dir/setup_can_interfaces.sh"
if [ ! -f "$can_setup_script" ]; then
  echo "CAN setup script not found: $can_setup_script" >&2
  exit 66
fi

deploy_dir=/root/raitdog_parameter_identification
ssh "$target" "mkdir -p '$deploy_dir' '$deploy_dir/config' '$deploy_dir/raw'"
scp "$binary" "$target:$deploy_dir/single_module_identification"
scp "$config" "$target:$deploy_dir/config/tronlong_identification.yaml"
scp "$can_setup_script" "$target:$deploy_dir/setup_can_interfaces.sh"
ssh "$target" "chmod +x '$deploy_dir/single_module_identification' '$deploy_dir/setup_can_interfaces.sh'"

echo "Files copied; no CAN interface or motor process was started."
echo "On the board, inspect and run the commands in:"
echo "  $deploy_dir/config/tronlong_identification.yaml"
echo "  $deploy_dir/single_module_identification --config $deploy_dir/config/tronlong_identification.yaml --dry-run"
