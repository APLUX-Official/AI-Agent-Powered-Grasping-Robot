#!/usr/bin/env bash
set -euo pipefail

fail() {
    printf 'IQ8 motion and vision: %s\n' "$*" >&2
    exit 1
}

usage() {
    printf 'Usage: bash %s ARCHIVE.tar.gz [NEW_WORKSPACE]\n' "$(basename "$0")"
}

if [[ ${1:-} == --help ]]; then
    usage
    exit 0
fi
if (( $# < 1 || $# > 2 )); then
    usage
    exit 2
fi

archive=$(realpath -e -- "$1") || fail "archive not found: $1"
workspace=${2:-$HOME/iq8-openclaw-dev}
if [[ -e "$workspace" || -L "$workspace" ]]; then
    fail "workspace already exists: $workspace"
fi
workspace=$(realpath -m -- "$workspace")

if (( EUID == 0 )); then
    fail 'run as the developer account with sudo access'
fi
source /etc/os-release
if [[ ${ID:-} != ubuntu || ${VERSION_CODENAME:-} != noble || $(dpkg --print-architecture) != arm64 ]]; then
    fail 'requires VENTUNO Q Ubuntu 24.04 ARM64 (Noble)'
fi
[[ -r /proc/device-tree/model ]] || fail 'VENTUNO Q device tree is missing'
board_model=$(tr -d '\000' < /proc/device-tree/model)
[[ $board_model == *Monaco*Monza* ]] || fail "unexpected IQ8 board model: $board_model"

workspace_parent=$(dirname -- "$workspace")
if [[ ! -d "$workspace_parent" || ! -w "$workspace_parent" ]]; then
    fail "workspace parent must exist and be writable: $workspace_parent"
fi

stage=$(mktemp -d /var/tmp/iq8-motion-vision.XXXXXXXX)
trap 'rm -rf -- "$stage"' EXIT

# 解包时定期显示已读取的数据量。Report bytes read during extraction.
printf '正在解包 %s\n' "$(basename "$archive")"
tar --no-same-owner --no-same-permissions \
    --checkpoint=16384 '--checkpoint-action=echo=解包进度 %{已读取,,}T' \
    -xf "$archive" -C "$stage" iq8-motion-vision
printf '解包完成，正在准备离线依赖\n'

payload="$stage/iq8-motion-vision"
apt_lock="$payload/apt-lock.tsv"
wheel_lock="$payload/wheels.tsv"
if [[ ! -s "$apt_lock" || ! -s "$wheel_lock" ]]; then
    fail 'archive package lists are missing'
fi

# 用包名和架构查当前版本。厂商镜像上的兼容新库可以保留，ROS 和 Qualcomm 推理组件继续使用固定版本。
# Look up installed versions by package and architecture. Keep newer Ubuntu
# libraries when APT accepts them, and keep ROS and Qualcomm inference packages pinned.
declare -A installed_versions=()
while IFS=$'\t' read -r package arch status version; do
    if [[ $status == installed ]]; then
        installed_versions["$package:$arch"]=$version
    fi
done < <(dpkg-query -W -f='${Package}\t${Architecture}\t${db:Status-Status}\t${Version}\n')

debs=()
while IFS=$'\t' read -r package version arch filename _; do
    [[ $package == package ]] && continue
    deb="$payload/apt/$filename"
    [[ -f "$deb" ]] || fail "missing APT package $package:$arch=$version ($filename)"

    installed_version=${installed_versions["$package:$arch"]:-}
    if [[ $installed_version == "$version" ]]; then
        continue
    fi
    if [[ -n $installed_version ]] && dpkg --compare-versions "$installed_version" gt "$version"; then
        case "$package" in
            ros-jazzy-* | ros-dev-tools | qairt-* | libtensorflow-lite-*-qcom* | libtensorflow-lite-qcom-*)
                fail "$package:$arch=$version required; found $installed_version. No downgrade will be performed."
                ;;
        esac
        continue
    fi
    debs+=("$deb")
done < "$apt_lock"

while IFS=$'\t' read -r package version filename; do
    [[ $package == package ]] && continue
    [[ -f "$payload/wheels/$filename" ]] || fail "missing Python wheel $package==$version ($filename)"
done < "$wheel_lock"

# 这次 APT 事务只看板上已安装的包和归档里的 .deb，临时配置与系统软件源分开。
# Let APT resolve against the installed packages and bundled .debs using a private config.
apt_dir="$stage/apt"
mkdir -p "$apt_dir/lists/partial" "$apt_dir/archives/partial" "$apt_dir/empty"
apt_config="$apt_dir/apt.conf"
cat > "$apt_config" <<EOF
Dir::Etc::Parts "$apt_dir/empty";
Dir::Etc::main "/dev/null";
Dir::Etc::sourcelist "/dev/null";
Dir::Etc::sourceparts "$apt_dir/empty";
Dir::Etc::preferences "/dev/null";
Dir::Etc::preferencesparts "$apt_dir/empty";
Dir::State::lists "$apt_dir/lists";
Dir::Cache::archives "$apt_dir/archives";
Dir::Cache::pkgcache "";
Dir::Cache::srcpkgcache "";
APT::Sandbox::User "root";
APT::Install-Recommends "false";
APT::Install-Suggests "false";
EOF

sudo -v
if (( ${#debs[@]} )); then
    sudo env APT_CONFIG="$apt_config" DEBIAN_FRONTEND=noninteractive \
        apt-get --yes --no-remove install "${debs[@]}"
fi

mkdir -- "$workspace"
tar --no-same-owner -xf "$payload/project.tar" --strip-components=1 -C "$workspace"
tar --no-same-owner -xf "$payload/project-assets.tar" -C "$workspace"
install -D -m 0644 "$payload/panthera-ht-sdk-source.zip" \
    "$workspace/third_party/panthera/panthera-ht-sdk-source.zip"
install -D -m 0644 "$payload/env.bash" "$workspace/offline/env.bash"

# 运行库用随包的补丁版 QIR。给一同交付的源码也应用同一补丁，方便后续开发。
# Use the bundled patched QIR libraries and apply the same patch to the source for developers.
runtime="$workspace/.iq8-runtime"
qir_source="$runtime/qir-source"
mkdir -p "$qir_source"
tar --no-same-owner -xzf "$payload/qir-prefix.tar.gz" -C "$runtime"
tar --no-same-owner -xzf "$payload/qir-source-000e897.tar.gz" --strip-components=1 -C "$qir_source"
patch --directory="$qir_source" --batch -p1 < "$workspace/third_party/iq8_qnn/qir-bool8.patch"

# 虚拟环境复用系统的 ROS Python 模块，其他依赖从本地 wheel 目录装入。
# Reuse the system ROS Python modules and install the remaining dependencies from local wheels.
venv="$workspace/.venv"
python3.12 -m venv --system-site-packages "$venv"
PIP_CONFIG_FILE=/dev/null "$venv/bin/python" -m pip --isolated install \
    --disable-pip-version-check --no-cache-dir --no-index --ignore-installed --only-binary=:all: \
    --find-links "$payload/wheels" -r "$payload/requirements.txt"

# 保留现有的 Aurora 规则，最后只对 Aurora USB 设备重发 udev 事件。
# Preserve an existing Aurora rule and trigger udev only for Aurora USB devices.
rule_source="$workspace/third_party/aurora930/99-aurora930.rules"
rule_target=/etc/udev/rules.d/99-aurora930.rules
if [[ -e "$rule_target" ]]; then
    cmp -s "$rule_source" "$rule_target" || fail "existing udev rule differs: $rule_target"
else
    sudo install -m 0644 "$rule_source" "$rule_target"
    sudo udevadm control --reload-rules
fi
sudo udevadm trigger --action=change --settle --subsystem-match=usb \
    --attr-match=idVendor=3251 --attr-match=idProduct=1930

cp -- "$apt_lock" "$wheel_lock" "$workspace/offline/"
printf 'Installed motion and vision at %s. Run the documented colcon build in a new terminal.\n' "$workspace"
