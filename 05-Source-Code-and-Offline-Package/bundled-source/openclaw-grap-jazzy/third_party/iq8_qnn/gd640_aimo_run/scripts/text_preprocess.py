# -*- coding: utf-8 -*-
"""GroundingDINO 文本分支预处理 —— **零第三方依赖**（只用标准库 + numpy）。

板端（IQ8）只有 python3 + numpy，没有 torch / transformers，所以这里把官方
`tokenizer(...) + generate_masks_with_special_tokens_and_transfer_map` 的语义
完整重写为纯 Python/numpy：

  * BERT basic tokenizer：小写、去重音、按空白/标点/CJK 切分（与 HF `BasicTokenizer` 同规则）；
  * WordPiece：最长匹配 + `##` 续接，词表来自本目录 `../bert_tokenizer/vocab.txt`；
  * 特殊 token（`[CLS] [SEP] . ?`）切短语块 → `position_ids` 与 `text_self_attention_masks`，
    与官方 `generate_masks_with_special_tokens_and_transfer_map` 逐元素等价
    （pad 位置的对角线为 True，与官方 `torch.eye` 初始化一致）。

输出均为 numpy：int32 的 ids / attention / token_type / position，bool 的 mask。
"""
import unicodedata

import numpy as np

CLS_ID, SEP_ID, PAD_ID, UNK_ID = 101, 102, 0, 100
SPECIAL_IDS = (CLS_ID, SEP_ID, 1012, 1029)          # [CLS] [SEP] . ?
MAX_CHARS_PER_WORD = 100


# --------------------------------------------------------------------------- 词表 / 分词
def load_vocab(path):
    """vocab.txt -> {token: id}"""
    with open(path, encoding="utf-8") as f:
        return {line.rstrip("\n"): i for i, line in enumerate(f)}


def _is_punctuation(ch):
    cp = ord(ch)
    if 33 <= cp <= 47 or 58 <= cp <= 64 or 91 <= cp <= 96 or 123 <= cp <= 126:
        return True
    return unicodedata.category(ch).startswith("P")


def _is_cjk(ch):
    cp = ord(ch)
    return (0x4E00 <= cp <= 0x9FFF or 0x3400 <= cp <= 0x4DBF
            or 0x20000 <= cp <= 0x2A6DF or 0x2A700 <= cp <= 0x2B73F
            or 0x2B740 <= cp <= 0x2B81F or 0x2B820 <= cp <= 0x2CEAF
            or 0xF900 <= cp <= 0xFAFF or 0x2F800 <= cp <= 0x2FA1F)


def _strip_accents(text):
    return "".join(c for c in unicodedata.normalize("NFD", text)
                   if unicodedata.category(c) != "Mn")


def basic_tokenize(text):
    """HF BasicTokenizer(do_lower_case=True, tokenize_chinese_chars=True, strip_accents=None)"""
    text = _strip_accents(text.lower())
    out, buf = [], []
    for ch in text:
        if ch.isspace():
            if buf:
                out.append("".join(buf))
                buf = []
        elif _is_cjk(ch):
            if buf:
                out.append("".join(buf))
                buf = []
            out.append(ch)
        elif _is_punctuation(ch):
            if buf:
                out.append("".join(buf))
                buf = []
            out.append(ch)
        else:
            buf.append(ch)
    if buf:
        out.append("".join(buf))
    return out


def wordpiece(word, vocab):
    """HF WordpieceTokenizer：贪心最长匹配，续接片段加 `##` 前缀。"""
    if len(word) > MAX_CHARS_PER_WORD:
        return ["[UNK]"]
    chars, out, start = list(word), [], 0
    while start < len(chars):
        end, cur = len(chars), None
        while start < end:
            sub = "".join(chars[start:end])
            if start > 0:
                sub = "##" + sub
            if sub in vocab:
                cur = sub
                break
            end -= 1
        if cur is None:
            return ["[UNK]"]
        out.append(cur)
        start = end
    return out


def preprocess_caption(caption):
    """官方 `inference.py` 的 `preprocess_caption`：小写 + 去首尾空白 + 补 `.`"""
    result = caption.lower().strip()
    return result if result.endswith(".") else result + "."


def tokenize(caption, vocab, max_text_len=64):
    """caption -> token id 列表（含 [CLS]/[SEP]，超长按官方 truncation 截断保留 [SEP]）"""
    caption = preprocess_caption(caption)
    toks = ["[CLS]"]
    for w in basic_tokenize(caption):
        toks.extend(wordpiece(w, vocab))
    toks.append("[SEP]")
    ids = [vocab.get(t, UNK_ID) for t in toks]
    if len(ids) > max_text_len:
        ids = ids[: max_text_len - 1] + [SEP_ID]
    return ids


# --------------------------------------------------------------------------- mask / position
def masks_and_positions(ids, max_text_len=64, special_ids=SPECIAL_IDS):
    """等价于官方 `generate_masks_with_special_tokens_and_transfer_map` + pad 到 max_text_len。

    返回 text_self_attention_masks [1,max,max]（bool，可见为 True）与 position_ids [1,max]（int32）。
    """
    n = len(ids)
    mask = np.eye(max_text_len, dtype=bool)[None]          # 含 pad 位置的对角线 True
    pos = np.zeros((1, max_text_len), dtype=np.int32)
    specials = [(0, c) for c in range(n) if ids[c] in special_ids]
    previous_col = 0
    for row, col in specials:
        if col == 0 or col == max_text_len - 1:
            mask[row, col, col] = True
            pos[row, col] = 0
        else:
            mask[row, previous_col + 1: col + 1, previous_col + 1: col + 1] = True
            pos[row, previous_col + 1: col + 1] = np.arange(0, col - previous_col)
        previous_col = col
    return mask, pos


def encode_caption(caption, vocab, max_text_len=64):
    """caption -> 主图所需的全部文本张量（numpy，无 torch/transformers）。"""
    ids = tokenize(caption, vocab, max_text_len)
    n = len(ids)
    input_ids = np.zeros((1, max_text_len), np.int32)
    attention = np.zeros((1, max_text_len), np.int32)
    token_type = np.zeros((1, max_text_len), np.int32)
    input_ids[0, :n] = ids
    attention[0, :n] = 1
    mask, position = masks_and_positions(ids, max_text_len)
    return {
        "input_ids": input_ids,
        "attention_mask": attention,
        "token_type_ids": token_type,
        "position_ids": position,
        "text_self_attention_masks": mask,
    }