#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
SOURCE="$ROOT/docs/course.md"
PDF_DIR="$ROOT/build/docs/pdf"
PPTX_DIR="$ROOT/build/docs/pptx"
FONT="${DOCS_CJK_FONT:-Noto Sans CJK SC}"
PPTX_REFERENCE="${PPTX_REFERENCE:-}"

if ! command -v pandoc >/dev/null 2>&1; then
  echo "[提示] 未安装 Pandoc，原始教材仍可直接阅读：$SOURCE"
  echo "Ubuntu 安装：sudo apt install pandoc texlive-xetex fonts-noto-cjk"
  exit 0
fi

mkdir -p "$PDF_DIR" "$PPTX_DIR"
PPTX_ARGS=()
if [[ -n "$PPTX_REFERENCE" ]]; then
  if [[ ! -f "$PPTX_REFERENCE" ]]; then
    echo "[错误] PPTX_REFERENCE 指向的母版不存在：$PPTX_REFERENCE" >&2
    exit 1
  fi
  PPTX_ARGS+=(--reference-doc="$PPTX_REFERENCE")
fi

pandoc "$SOURCE" \
  --from=markdown --to=pptx --slide-level=2 \
  --resource-path="$ROOT/docs" \
  "${PPTX_ARGS[@]}" \
  --output="$PPTX_DIR/openclaw-grasp-course.pptx"
echo "[完成] PPTX：$PPTX_DIR/openclaw-grasp-course.pptx"

if ! command -v xelatex >/dev/null 2>&1; then
  echo "[提示] 未安装 xelatex，已跳过 PDF；安装 texlive-xetex 后重新运行。"
  exit 0
fi
pandoc "$SOURCE" \
  --from=markdown --pdf-engine=xelatex \
  --resource-path="$ROOT/docs" \
  -V papersize=a4 -V geometry:margin=2.2cm \
  -V CJKmainfont="$FONT" \
  --output="$PDF_DIR/openclaw-grasp-course.pdf"
echo "[完成] PDF：$PDF_DIR/openclaw-grasp-course.pdf"
