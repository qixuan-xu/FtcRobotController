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

step() { printf '\n== %s ==\n' "$1"; }
fail() { printf '错误：%s\n' "$1" >&2; exit 1; }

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
"$adb_path" -s "$hub" install -r "$apk" || fail '安装失败。请看上方 ADB 错误。如果提示签名不匹配，先确认当前 APK 的签名和设备上的版本。'
"$adb_path" -s "$hub" shell am start -n com.qualcomm.ftcrobotcontroller/org.firstinspires.ftc.robotcontroller.internal.FtcRobotControllerActivity

step '5/5 核对设备上的 APK'
installed_path="$("$adb_path" -s "$hub" shell pm path com.qualcomm.ftcrobotcontroller | tr -d '\r' | sed -n '1s/^package://p')"
[[ "$installed_path" == /*/base.apk ]] || fail '未找到设备上的 Robot Controller APK。'
local_sha="$(shasum -a 256 "$apk" | awk '{ print $1 }')"
hub_sha="$("$adb_path" -s "$hub" exec-out cat "$installed_path" | shasum -a 256 | awk '{ print $1 }')"
printf '本地 APK SHA-256：%s\n设备 APK SHA-256：%s\n' "$local_sha" "$hub_sha"
[[ "$local_sha" == "$hub_sha" ]] || fail '设备上的 APK 和本地文件不同。'
printf '\n上传完成。请在 Driver Station 里选择你的 OpMode。\n'
