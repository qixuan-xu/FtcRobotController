#!/bin/bash
set -Eeuo pipefail

log_file="$(mktemp -t ftc-deploy)"
exec > >(tee -a "$log_file") 2>&1

finish() {
    local status=$?
    if (( status != 0 )); then
        printf '\n上传流程中止（退出码 %s）。请查看上方最后一步的输出。\n' "$status"
    fi
    printf '日志：%s\n' "$log_file"
    if [[ -t 0 ]]; then
        read -r -p '按 Return 关闭窗口… ' || true
    fi
}
trap finish EXIT

timings=''; step_name=''; step_start=$SECONDS
end_step() {
    if [[ -n "$step_name" ]]; then
        timings+="  ${step_name}：$(( SECONDS - step_start ))s"$'\n'
    fi
}
step() { end_step; step_name=$1; step_start=$SECONDS; printf '\n== %s ==\n' "$1"; }
fail() { printf '错误：%s\n' "$1" >&2; exit 1; }

# --- 进度显示（用到的 adb_path / hub 在后面定义，调用时才读取）---
mb() { awk -v b="$1" 'BEGIN { printf "%.1f", b / 1048576 }'; }

# draw_bar 已传字节 总字节 已用秒数：在同一行刷新进度条
draw_bar() {
    local cur=$1 total=$2 secs=$3 width=30 pct filled
    if (( cur > total )); then cur=$total; fi
    pct=$(( cur * 100 / total ))
    filled=$(( cur * width / total ))
    printf '\r  [%s%s] %3d%%  %s / %s MB  %ds ' \
        "$(printf '%*s' "$filled" '' | tr ' ' '#')" \
        "$(printf '%*s' $(( width - filled )) '' | tr ' ' '-')" \
        "$pct" "$(mb "$cur")" "$(mb "$total")" "$secs"
}

# push_apk 本地文件 设备路径：后台 adb push，同时每 0.3 秒读一次设备上文件的大小来画进度条
push_apk() {
    local src=$1 dst=$2 total cur start pid out status=0
    total="$(stat -f '%z' "$src")"
    out="$(mktemp -t ftc-push)"
    "$adb_path" -s "$hub" shell "rm -f $dst" </dev/null >/dev/null 2>&1 || true
    "$adb_path" -s "$hub" push "$src" "$dst" >"$out" 2>&1 </dev/null &
    pid=$!
    start=$SECONDS
    while kill -0 "$pid" 2>/dev/null; do
        cur="$("$adb_path" -s "$hub" shell "wc -c < $dst" </dev/null 2>/dev/null | tr -d '\r' || true)"
        cur="${cur//[[:space:]]/}"
        [[ "$cur" =~ ^[0-9]+$ ]] || cur=0
        draw_bar "$cur" "$total" $(( SECONDS - start ))
        sleep 0.3
    done
    wait "$pid" || status=$?
    if (( status == 0 )); then
        draw_bar "$total" "$total" $(( SECONDS - start ))
        printf '\n'
        tail -n 1 "$out"
    else
        printf '\n'
        cat "$out"
    fi
    rm -f "$out"
    return "$status"
}

# install_apk 设备路径：后台 pm install。设备要做 dex 优化，没有百分比，只显示转圈和已用时间
install_apk() {
    local dst=$1 start pid out i=0 status=0 frames='|/-\'
    out="$(mktemp -t ftc-install)"
    "$adb_path" -s "$hub" shell "pm install -r $dst" >"$out" 2>&1 </dev/null &
    pid=$!
    start=$SECONDS
    while kill -0 "$pid" 2>/dev/null; do
        printf '\r  %s 设备正在安装并优化… 已用 %ds ' "${frames:$(( i++ % 4 )):1}" $(( SECONDS - start ))
        sleep 0.2
    done
    wait "$pid" || status=$?
    printf '\r  设备安装用时 %ds%20s\n' $(( SECONDS - start )) ''
    cat "$out"
    # 旧版 pm 失败时退出码不可靠，所以同时看输出里有没有 Success
    grep -q '^Success' "$out" || status=1
    rm -f "$out"
    return "$status"
}

project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
cd "$project_dir"
step '1/5 检查项目和工具'
printf '时间：%s\n项目：%s\n' "$(date '+%Y-%m-%d %H:%M:%S %Z')" "$project_dir"
[[ -x ./gradlew && -f TeamCode/build.gradle ]] || fail '请把脚本放在 FtcRobotController 项目根目录。'
export JAVA_HOME
JAVA_HOME="$(/usr/libexec/java_home -v 17)" || fail '找不到 JDK 17。'
printf 'Java：%s\n' "$JAVA_HOME"
"$JAVA_HOME/bin/java" -version

adb_default="${ANDROID_HOME:-${ANDROID_SDK_ROOT:-$HOME/Library/Android/sdk}}/platform-tools/adb"
adb_path="${FTC_ADB_PATH:-$adb_default}"
if [[ ! -x "$adb_path" ]]; then
    adb_path="$(command -v adb || true)"
fi
[[ -n "$adb_path" && -x "$adb_path" ]] || fail '找不到 ADB。请在 Android Studio 的 SDK Manager 安装 Android SDK Platform-Tools。'
"$adb_path" version

step '2/5 查找通过 USB 连接的 Control Hub'
devices="$("$adb_path" devices -l)"
printf '%s\n' "$devices"
targets="$(printf '%s\n' "$devices" | awk '$2 == "device" && / usb:/ && /model:Control_Hub/ { print $1 }')"
[[ -n "$targets" ]] || fail '没有找到已授权的 USB Control Hub。确认 Hub 已开机，数据线接在 Control Hub 的 USB-C 口。'
[[ "$targets" != *$'\n'* ]] || fail '连了多台 Control Hub，请只保留要上传的那台。'
hub="$targets"
model="$("$adb_path" -s "$hub" shell getprop ro.product.model | tr -d '\r')"
[[ "$model" == Control*Hub* ]] || fail "设备型号不符：$model"
printf '安装目标：%s（%s）\n' "$model" "$hub"

step '3/5 编译 TeamCode debug APK'
printf '执行：./gradlew :TeamCode:assembleDebug --console=plain\n'
./gradlew :TeamCode:assembleDebug --console=plain
apk="$project_dir/TeamCode/build/outputs/apk/debug/TeamCode-debug.apk"
[[ -s "$apk" ]] || fail '编译结束，但找不到 TeamCode-debug.apk。'
printf 'APK：%s\n大小：%s 字节\n' "$apk" "$(stat -f '%z' "$apk")"

step '4/5 覆盖安装并打开 Robot Controller'
remote_apk=/data/local/tmp/ftc-deploy.apk
printf '传输 APK 到 Control Hub…\n'
push_apk "$apk" "$remote_apk" || fail '传输 APK 失败。请看上方 ADB 错误，检查 USB 线后重试。'
if ! install_apk "$remote_apk"; then
    "$adb_path" -s "$hub" shell "rm -f $remote_apk" </dev/null >/dev/null 2>&1 || true
    fail '安装失败。请看上方 pm 的错误。如果提示签名不匹配，先确认当前 APK 的签名和设备上的版本。'
fi
"$adb_path" -s "$hub" shell "rm -f $remote_apk" </dev/null >/dev/null 2>&1 || true
"$adb_path" -s "$hub" shell am start -n com.qualcomm.ftcrobotcontroller/org.firstinspires.ftc.robotcontroller.internal.FtcRobotControllerActivity

step '5/5 核对设备上的 APK'
installed_path="$("$adb_path" -s "$hub" shell pm path com.qualcomm.ftcrobotcontroller | tr -d '\r' | sed -n '1s/^package://p')"
[[ "$installed_path" == /*/base.apk ]] || fail '未找到设备上的 Robot Controller APK。'
local_sha="$(shasum -a 256 "$apk" | awk '{ print $1 }')"
# 优先让 Hub 自己算哈希（不用把整个 APK 再下载一遍）；Hub 没有 sha256sum 时才退回下载
hub_sha="$("$adb_path" -s "$hub" shell "sha256sum $installed_path" </dev/null 2>/dev/null | tr -d '\r' | awk '{ print $1 }' || true)"
if [[ ! "$hub_sha" =~ ^[0-9a-f]{64}$ ]]; then
    printf 'Hub 上没有可用的 sha256sum，改为把 APK 下载回来核对（较慢）…\n'
    hub_sha="$("$adb_path" -s "$hub" exec-out cat "$installed_path" | shasum -a 256 | awk '{ print $1 }')"
fi
printf '本地 APK SHA-256：%s\n设备 APK SHA-256：%s\n' "$local_sha" "$hub_sha"
[[ "$local_sha" == "$hub_sha" ]] || fail '设备上的 APK 和本地文件不同。'
end_step
printf '\n各步骤用时：\n%s  总计：%ss\n' "$timings" "$SECONDS"
printf '\n上传完成。请在 Driver Station 里选择你的 OpMode。\n'
