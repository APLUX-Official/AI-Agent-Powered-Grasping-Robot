#!/usr/bin/env bash
set -euo pipefail

fail() {
    printf 'IQ8 GenieX: %s\n' "$*" >&2
    exit 1
}

usage() {
    printf 'Usage: bash %s ARCHIVE.tar.gz [NEW_GENIEX_DIR [EXTRACTED_MODEL_DIR]]\n' "$(basename "$0")"
}

if [[ ${1:-} == --help ]]; then
    usage
    exit 0
fi
if (( $# < 1 || $# > 3 )); then
    usage
    exit 2
fi

archive=$(realpath -e -- "$1") || fail "archive not found: $1"
install_dir=${2:-$HOME/iq8-geniex}
if [[ -e "$install_dir" || -L "$install_dir" ]]; then
    fail "directory already exists: $install_dir"
fi
install_dir=$(realpath -m -- "$install_dir")

if (( EUID == 0 )); then
    fail 'run as the developer account'
fi
source /etc/os-release
if [[ ${ID:-} != ubuntu || ${VERSION_CODENAME:-} != noble || $(dpkg --print-architecture) != arm64 ]]; then
    fail 'requires VENTUNO Q Ubuntu 24.04 ARM64 (Noble)'
fi

# 先在安装目录旁解包，成功后再移入，失败时只清理临时文件。
# Unpack beside the destination and move the completed install into place.
stage=$(mktemp -d "$(dirname -- "$install_dir")/.iq8-geniex.XXXXXXXX")
trap 'rm -rf -- "$stage"' EXIT

# 解包时定期显示已读数据量，SSH 和 ADB 终端都能看到。
# Report bytes read at regular intervals during extraction.
tar_progress=(--checkpoint=16384 '--checkpoint-action=echo=解包进度 %{已读取,,}T')
printf '[1/4] 正在解包 %s\n' "$(basename "$archive")"
tar --no-same-owner "${tar_progress[@]}" -xf "$archive" -C "$stage" iq8-geniex
payload="$stage/iq8-geniex"

# 归档已带有可直接加载的私有运行库。确认软链接指向的文件已随档解包。
# The archive carries ready-to-load private libraries. Check each symlink target.
runtime_libs="$payload/runtime/usr/lib/aarch64-linux-gnu"
for library in libatomic.so.1 libOpenCL.so.1; do
    [[ -s "$runtime_libs/$library" ]] || fail "missing $library; copy the GenieX archive from the current release"
done
rm -f -- "$payload/runtime-libatomic.deb" "$payload/runtime-opencl.deb"

# 两种归档都带有 GenieX 注册文件。只装运行时的归档从解压后的模型目录读取权重和词表。
# Both archives supply the GenieX registration file. With the runtime-only
# archive, provide the weights and tokenizer files in a separate directory.
model_dir="$payload/geniex-data/models/qualcomm/Qwen3-4B-Instruct-2507"
[[ -f "$model_dir/geniex.json" ]] || fail 'model registration file is missing'
model_source=${3:-$model_dir}
model_files=(
    part1_of_4.bin part2_of_4.bin part3_of_4.bin part4_of_4.bin
    genie_config.json htp_backend_ext_config.json metadata.json config.json
    tokenizer.json tokenizer_config.json added_tokens.json special_tokens_map.json
    merges.txt vocab.json sample_prompt.txt
)
for file in "${model_files[@]}"; do
    [[ -f "$model_source/$file" ]] ||
        fail "missing model file $file in $model_source; use the full archive or pass the extracted model directory"
done
if (( $# == 3 )); then
    printf '[2/4] 正在复制 Qwen 模型\n'
    for file in "${model_files[@]}"; do
        if [[ $file == part*_of_4.bin ]]; then
            printf '  正在复制 %s\n' "$file"
        fi
        cp -- "$model_source/$file" "$model_dir/$file"
    done
else
    printf '[2/4] 使用离线包内的 Qwen 模型\n'
fi

printf '[3/4] 正在解包 GenieX 运行时\n'
tar --no-same-owner "${tar_progress[@]}" -xzf "$payload/geniex.tar.gz" -C "$payload"
rm -- "$payload/geniex.tar.gz"
chmod +x "$payload/geniex.sh"

printf '[4/4] 正在部署到 %s\n' "$install_dir"
mv -T --no-clobber -- "$payload" "$install_dir"
[[ ! -e "$payload" ]] || fail "directory already exists: $install_dir"
printf 'Installed GenieX and Qwen. Start with bash %q\n' "$install_dir/geniex.sh"
