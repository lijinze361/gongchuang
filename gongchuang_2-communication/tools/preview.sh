#!/usr/bin/env bash
set -euo pipefail

# 允许从任意目录运行，也可以通过 ~/.local/bin 下的软链接运行。
script=$(readlink -f -- "${BASH_SOURCE[0]}")
cd "$(dirname "$script")/.."
unit=gongchuang-preview

case "${1:-start}" in
  ensure-preview)
    if systemctl --user is-active --quiet "$unit.service"; then exit 0; fi
    exec bash "$script" start preview
    ;;
  start-task|reset-task)
    # ROS Humble 的环境脚本会读取尚未设置的变量。
    set +u
    source /opt/ros/humble/setup.bash
    source install/local_setup.bash
    set -u
    service=/task/start
    if [[ $1 == reset-task ]]; then service=/match/reset; fi
    exec timeout 8s ros2 service call "$service" std_srvs/srv/Trigger '{}'
    ;;
  start-getobj|stop-getobj|reset-getobj|start-deliver|stop-deliver|reset-deliver)
    test_mode=${1##*-}
    action=${1%-*}
    test_description='Gongchuang getobj real'
    if [[ $test_mode == deliver ]]; then test_description='Gongchuang deliver real '*; fi
    if ! systemctl --user is-active --quiet "$unit.service" ||
       [[ $(systemctl --user show "$unit.service" -p Description --value) != $test_description ]]; then
      echo "请先启动 $test_mode 测试的实车串口模式" >&2
      exit 1
    fi
    set +u
    source /opt/ros/humble/setup.bash
    source install/local_setup.bash
    set -u
    export ROS_DOMAIN_ID=0
    exec timeout 8s ros2 service call "/${test_mode}_test/$action" std_srvs/srv/Trigger '{}'
    ;;
  start)
    if [[ ! -f install/local_setup.bash ]]; then
      echo "请先运行 bash "$PWD/tools/build.sh"" >&2
      exit 1
    fi
    mode=${2:-preview}
    launch_mode=$mode
    args=(source:=usb)
    config="$PWD/src/robot_launch/config/robot.yaml"
    args+=("config:=$config")
    ros_domain=${ROS_DOMAIN_ID:-0}
    description="Gongchuang $mode"
    case "$mode" in
      preview)
        args+=(safety_detector:=true)
        ;;
      camera_test) ;;
      task)
        team=${3:-}
        if [[ $team != red && $team != blue ]]; then
          echo '请选择红方或蓝方' >&2
          exit 2
        fi
        launch_mode=preview
        args+=(uart:=/dev/ttyS6 "team:=$team" safety_detector:=true)
        description+=" $team"
        ;;
      track)
        if [[ ${3:-real} != real ]]; then
          echo '用法: preview.sh start track' >&2
          exit 2
        fi
        if [[ ! -c /dev/ttyS6 || ! -r /dev/ttyS6 || ! -w /dev/ttyS6 ]]; then
          echo '无法访问实车串口 /dev/ttyS6' >&2
          exit 1
        fi
        args+=(safety_detector:=true uart:=/dev/ttyS6)
        ros_domain=0
        description+=' real'
        ;;
      getobj|deliver)
        if [[ $mode == deliver && ${3:-} != red && ${3:-} != blue ]]; then
          echo '用法: preview.sh start deliver red|blue' >&2
          exit 2
        fi
        if [[ $mode == getobj && ${3:-real} != real ]]; then
          echo '用法: preview.sh start getobj' >&2
          exit 2
        fi
        if [[ ! -c /dev/ttyS6 || ! -r /dev/ttyS6 || ! -w /dev/ttyS6 ]]; then
          echo '无法访问实车串口 /dev/ttyS6' >&2
          exit 1
        fi
        args+=(safety_detector:=true uart:=/dev/ttyS6)
        ros_domain=0
        description+=' real'
        if [[ $mode == deliver ]]; then
          args+=("team:=$3")
          description+=" $3"
        fi
        ;;
      *) echo "未知启动模式: $mode" >&2; exit 2 ;;
    esac

    if systemctl --user is-active --quiet "$unit.service"; then
      if [[ $(systemctl --user show "$unit.service" -p Description --value) == "$description" ]]; then
        echo "$mode 已在运行"
        exit 0
      fi
      systemctl --user stop "$unit.service"
    fi
    systemd-run --user --unit="$unit" --collect --description="$description" \
      --working-directory="$PWD" --setenv=OPENCV_VIDEOIO_V4L_SELECT_TIMEOUT=2 \
      --setenv=PYTHONUNBUFFERED=1 \
      --setenv=ROS_DOMAIN_ID="$ros_domain" \
      --setenv=FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/tools/preview_fastdds.xml" \
      /bin/bash "$PWD/tools/run.sh" "mode:=$launch_mode" "${args[@]}"
    ;;
  stop)
    systemctl --user stop "$unit.service"
    ;;
  status)
    systemctl --user status "$unit.service" --no-pager
    ;;
  *)
    echo "用法: bash $script [start [preview|track|getobj|deliver red|deliver blue|camera_test|task red|task blue]|start-getobj|stop-getobj|reset-getobj|start-deliver|stop-deliver|reset-deliver|start-task|reset-task|ensure-preview|stop|status]" >&2
    exit 2
    ;;
esac
