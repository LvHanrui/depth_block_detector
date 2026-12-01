#!/usr/bin/env bash
# 一键运行脚本（相机 / 检测节点 / RViz 全在这里）
#
#   ./scripts/run.sh          启动全部：清场 → 相机 → 检测节点 + RViz（Ctrl-C 结束全部）
#   ./scripts/run.sh stop     停掉所有相关进程（重复启动、画面卡顿时用）
#   ./scripts/run.sh camera   只启动相机（后台），另开终端跑检测节点用
#
# 前置：Astra 相机插在 USB 上，且已 colcon build 过。
set +u   # 关键：ROS 2 的 setup.bash 内部使用未定义变量，开 set -u 会直接报错退出

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CAM_PROC='astra_camera::OBCameraNodeFactory'
CAM_LOG=/tmp/block_camera.log


_ros_env() {
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
  if [ -f "$HOME/astra_ws/install/setup.bash" ]; then
    # shellcheck disable=SC1091
    source "$HOME/astra_ws/install/setup.bash"
  else
    echo "⚠️  找不到 ~/astra_ws/install/setup.bash，请确认 astra_camera 的编译位置" >&2
  fi
  # shellcheck disable=SC1091
  source "$WS/install/setup.bash"
  # 用户级 site-packages 里的 numpy 2.x 会和系统 cv_bridge 的 ABI 冲突
  export PYTHONNOUSERSITE=1
}


stop_all() {
  pkill -f 'rviz2' 2>/dev/null
  pkill -f 'block_detector.launch.py' 2>/dev/null
  pkill -f 'lib/block_detector/block_detector' 2>/dev/null
  pkill -f "$CAM_PROC" 2>/dev/null
  pkill -f 'standalone_container_' 2>/dev/null
  sleep 2
  # 相机对 SIGTERM 不响应（卡在 USB 读取里），rviz2 的 Qt 事件循环也退得慢，
  # 所以 TERM 之后必须补 KILL，否则设备不释放、下次打不开
  pkill -9 -f 'rviz2' 2>/dev/null
  pkill -9 -f 'lib/block_detector/block_detector' 2>/dev/null
  pkill -9 -f "$CAM_PROC" 2>/dev/null
  pkill -9 -f 'standalone_container_' 2>/dev/null
  sleep 1
  return 0
}


start_camera() {
  # 驱动板/线材松动时 lsusb 里就没有 2bc5:xxxx，此时驱动只会无限打印
  # "wait for device connect..."，看不出是硬件问题，所以先查设备
  if command -v lsusb > /dev/null 2>&1 && ! lsusb 2>/dev/null | grep -qi '2bc5'; then
    echo "❗ lsusb 里找不到 Astra 相机（2bc5:xxxx）。请检查："
    echo "   1) USB 线两端插紧，换直连口（别用 hub）"
    echo "   2) 换一根数据线（有些线只供电、不传数据）"
    echo "   3) lsusb | grep 2bc5 能看到设备后再试"
    return 1
  fi
  # depth_align:=true 必须开：检测用彩色像素坐标查深度，不对齐查到的是错位位置的深度
  # enable_ir:=false 省 USB 2.0 带宽：color+depth+ir 三路会互相抢带宽掉帧
  echo "[相机] 640x480 color+depth，深度对齐到彩色，关 IR（日志：$CAM_LOG）"
  setsid ros2 component standalone astra_camera astra_camera::OBCameraNodeFactory \
    -n camera --node-namespace /camera \
    -p color_width:=640 -p color_height:=480 -p color_fps:=30 -p enable_color:=true \
    -p enable_ir:=false \
    -p depth_width:=640 -p depth_height:=480 -p depth_fps:=30 -p enable_depth:=true \
    -p depth_align:=true -p depth_scale:=1 \
    -p serial_number:="" -p number_of_devices:=1 \
    -p publish_tf:=true -p tf_publish_rate:=10.0 -p reconnect_timeout:=6.0 \
    > "$CAM_LOG" 2>&1 < /dev/null &
}


case "${1:-start}" in
  stop)
    stop_all
    echo "已停止全部相关进程。"
    ;;

  camera)
    _ros_env
    stop_all
    start_camera || exit 1
    sleep 9
    if pgrep -f "$CAM_PROC" > /dev/null 2>&1; then
      echo "✅ 相机已启动。观察日志：tail -f $CAM_LOG"
    else
      echo "❌ 相机没起来。日志末尾："
      tail -12 "$CAM_LOG"
      exit 1
    fi
    ;;

  start | "")
    _ros_env
    echo "===== 1/3 清理旧进程 ====="
    stop_all
    # Ctrl-C / 启动失败时也把后台相机收掉，避免设备被占用
    trap 'echo; echo "[清理] 停止全部进程..."; stop_all' EXIT
    echo "===== 2/3 启动相机 ====="
    start_camera || exit 1
    sleep 9
    if ! pgrep -f "$CAM_PROC" > /dev/null 2>&1; then
      echo "❌ 相机没起来。日志末尾："
      tail -12 "$CAM_LOG"
      exit 1
    fi
    echo "✅ 相机已启动"
    echo "===== 3/3 检测节点 + RViz ====="
    echo "    （本终端会一直占用，Ctrl-C 结束全部）"
    ros2 launch block_detector block_detector.launch.py use_rviz:=true
    ;;

  *)
    echo "用法：$0 [start|stop|camera]"
    exit 1
    ;;
esac
