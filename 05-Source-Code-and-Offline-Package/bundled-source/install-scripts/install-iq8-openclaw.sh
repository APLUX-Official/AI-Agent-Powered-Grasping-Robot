#!/usr/bin/env bash
set -euo pipefail

fail() {
    printf 'IQ8 OpenClaw: %s\n' "$*" >&2
    exit 1
}

usage() {
    printf 'Usage: bash %s ARCHIVE.tar.gz [NEW_OPENCLAW_DIR [ROS_WORKSPACE]]\n' "$(basename "$0")"
    printf '       bash %s --register-cli\n' "$(basename "$0")"
}

register_cli() {
    local launcher="$1/openclaw.sh"
    local cli="$HOME/.local/bin/openclaw"
    local path_line='[[ ":$PATH:" == *":$HOME/.local/bin:"* ]] || export PATH="$HOME/.local/bin:$PATH"'
    local cli_script

    [[ -x "$launcher" ]] || fail "OpenClaw is not installed at $1"
    mkdir -p -- "$(dirname -- "$cli")"

    # 保留归档自带的 Node 和配置目录。Use the bundled Node and the installed configuration.
    printf -v cli_script '#!/usr/bin/env bash\nexec %q "$@"\n' "$launcher"
    if [[ -e "$cli" || -L "$cli" ]]; then
        cmp -s -- "$cli" <(printf '%s' "$cli_script") || fail "another command already exists at $cli"
    else
        (set -o noclobber; printf '%s' "$cli_script" > "$cli")
    fi
    chmod +x "$cli"

    if ! grep -Fxq -- "$path_line" "$HOME/.bashrc" 2>/dev/null; then
        printf '\n# IQ8 OpenClaw command\n%s\n' "$path_line" >> "$HOME/.bashrc"
    fi
    printf 'OpenClaw CLI is available in a new Bash terminal.\n'
}

if [[ ${1:-} == --help ]]; then
    usage
    exit 0
fi
if (( $# < 1 || $# > 3 )); then
    usage
    exit 2
fi

if (( EUID == 0 )); then
    fail 'run as the developer account'
fi
default_dir=$(realpath -m -- "$HOME/iq8-openclaw")
if [[ $1 == --register-cli ]]; then
    (( $# == 1 )) || fail 'use --register-cli without an archive'
    register_cli "$default_dir"
    exit 0
fi

archive=$(realpath -e -- "$1") || fail "archive not found: $1"
install_dir=${2:-$default_dir}
if [[ -e "$install_dir" || -L "$install_dir" ]]; then
    fail "directory already exists: $install_dir"
fi
install_dir=$(realpath -m -- "$install_dir")
ros_workspace=$(realpath -m -- "${3:-$HOME/iq8-openclaw-dev}")

source /etc/os-release
if [[ ${ID:-} != ubuntu || ${VERSION_CODENAME:-} != noble || $(dpkg --print-architecture) != arm64 ]]; then
    fail 'requires VENTUNO Q Ubuntu 24.04 ARM64 (Noble)'
fi

# 先在安装目录旁解包，生成好新机配置再移入。
# Unpack beside the destination and move the install into place after creating its configuration.
stage=$(mktemp -d "$(dirname -- "$install_dir")/.iq8-openclaw.XXXXXXXX")
trap 'rm -rf -- "$stage"' EXIT
payload="$stage/iq8-openclaw"
tar --no-same-owner -xf "$archive" -C "$stage" iq8-openclaw

# Node 使用归档内的 libatomic，解包即可，避免改动系统 APT 包。
# Extract the bundled libatomic for Node without changing the system APT packages.
dpkg-deb --extract "$payload/runtime-libatomic.deb" "$payload/runtime"
rm -- "$payload/runtime-libatomic.deb"
tar --no-same-owner -xJf "$payload/node-v26.13.1-linux-arm64.tar.xz" -C "$payload"
rm -- "$payload/node-v26.13.1-linux-arm64.tar.xz"
tar --no-same-owner -xzf "$payload/openclaw-npm.tar.gz" -C "$payload"
rm -- "$payload/openclaw-npm.tar.gz"

# 生成 Gateway 令牌和局域网配置，并写入插件使用的 ROS 工作区。
# Set up LAN access and a fresh Gateway token, and write the plugin's ROS workspace.
python3 "$payload/prepare-openclaw.py" "$install_dir" "$ros_workspace"
chmod +x "$payload/openclaw.sh"

mv -T --no-clobber -- "$payload" "$install_dir"
[[ ! -e "$payload" ]] || fail "directory already exists: $install_dir"
if [[ $install_dir == "$default_dir" ]]; then
    register_cli "$install_dir"
    printf 'Start OpenClaw in a new terminal with: openclaw gateway run\n'
else
    printf 'Installed OpenClaw. Start with bash %q gateway run\n' "$install_dir/openclaw.sh"
fi
