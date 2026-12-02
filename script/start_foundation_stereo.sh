#!/usr/bin/env bash
# Capture one synchronized bright/bleft pair, infer depth, and show the preview.
set -eo pipefail
desktop=false
open_preview=true
four_pairs=false
fast=false
live=false
native=false
while (($#)); do
    case "$1" in
        --desktop) desktop=true ;;
        --no-open) open_preview=false ;;
        --four-pairs) four_pairs=true ;;
        --fast) four_pairs=true; fast=true ;;
        --live) live=true ;;
        --native-live) live=true; native=true ;;
        --help|-h) echo "用法：$0 [--four-pairs | --fast | --live | --native-live] [--no-open] [推理参数]"; exit 0 ;;
        *) break ;;
    esac
    shift
done

driver_pid=
stop_owned_driver() {
    if [[ -n "$driver_pid" ]]; then
        kill -INT "$driver_pid" 2>/dev/null || true
        wait "$driver_pid" || true
        driver_pid=
    fi
}
cleanup() {
    local status=$?
    trap - EXIT
    stop_owned_driver
    if (( status != 0 )) && "$desktop" && [[ -t 0 ]]; then
        read -r -p "启动未完成。请查看上面的信息，按回车关闭。" || true
    fi
    exit "$status"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

workspace="$HOME/ros2_ws"
export PATH="/usr/bin:$PATH"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-11}"
source /opt/ros/humble/setup.bash
source "$workspace/install/seeker/share/seeker/local_setup.bash"
model_python="$HOME/.venvs/seeker-fs/bin/python"
model_script="$workspace/src/seeker1/script/run_foundation_pair.py"
result_name=foundation
if "$four_pairs" && ! "$live"; then
    model_script="$workspace/src/seeker1/script/run_foundation_four.py"
    result_name=foundation_four
    if "$fast"; then
        result_name=fast_foundation_four
        set -- --fast "$@"
    fi
fi
output_root="$HOME/seeker-stereo-samples"
mkdir -p "$output_root"
exec 9>"$output_root/.capture.lock"
if ! flock -n 9; then
    echo "已有一键采集任务正在运行，请等待其完成。" >&2
    exit 1
fi

echo "正在检查相机（ROS 域 $ROS_DOMAIN_ID）…"
nodes=$(ros2 node list --no-daemon --spin-time 2)
if grep -Fxq '/seeker_node' <<< "$nodes"; then
    required=pub_fisheye_raw
    if "$native"; then required=pub_disparity_img; fi
    raw=$(timeout 8 ros2 param get /seeker_node "$required")
    if [[ "$raw" != *True* ]]; then
        echo "现有驱动未开启 $required。请在原驱动终端按 Ctrl+C，然后重新运行本脚本，它会自动启用原图。" >&2
        exit 1
    fi
    echo "复用正在运行的 Seeker 驱动。"
elif pgrep -x seeker_node >/dev/null; then
    echo "本机已有 Seeker 驱动，但在 ROS 域 $ROS_DOMAIN_ID 未发现。请使用该驱动所在的 ROS_DOMAIN_ID 重试。" >&2
    exit 1
else
    echo "正在启动 Seeker 相机…"
    # Restore SIGINT in the background process so ros2 launch can shut down its children.
    env --default-signal=INT ros2 launch seeker 1seeker.launch.py \
        undistort_fov_scale:=3.5 pub_fisheye_raw:=true pub_disparity_img:="$native" 9>&- &
    driver_pid=$!
fi

if "$live"; then
    live_args=()
    if ! "$open_preview"; then live_args+=(--headless); fi
    if "$native"; then
        OPENBLAS_NUM_THREADS=1 /usr/bin/python3 -s "$workspace/src/seeker1/script/native_four.py" "${live_args[@]}"
        exit 0
    fi
    OPENBLAS_NUM_THREADS=1 "$model_python" "$workspace/src/seeker1/script/live_foundation_four.py" "${live_args[@]}" "$@"
    exit 0
fi

sample_dir="$output_root/$(date +%Y%m%d-%H%M%S-%N)"
echo "正在采集并校正 bright / bleft 双目图像…"
ros2 run seeker capture_foundation_pair.py "$sample_dir"
echo "正在运行 FoundationStereo…"
"$model_python" "$model_script" "$sample_dir" "$@"
preview="$sample_dir/$result_name/preview.jpg"
echo "结果已保存：$sample_dir/$result_name"
if "$open_preview" && [[ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]]; then
    gio open "$preview" 9>&- || echo "请手动打开预览：$preview" >&2
    stop_owned_driver
    flock -u 9
    if "$four_pairs"; then
        /usr/bin/python3 -s "$workspace/src/seeker1/script/view_foundation_four.py" "$sample_dir/$result_name"
    else
        /usr/bin/python3 -s "$workspace/src/seeker1/script/foundation_cloud.py" "$sample_dir/foundation/cloud.ply"
    fi
fi
