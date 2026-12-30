# run_gd_640_device — 640×640 AIMO ctx 的 IQ8 板端全流程（全部在板端执行）

2026-11-17。模型：`ctx/groundingdino_qcs8550_fp16.qnn248.ctx.bin`
（QNN 2.48 FP16 context binary，graph `groundingdino_qcs8550`，sha256 `bf7da7e6…`，
438,865,288 B，dsp_arch v73 / soc_id 66 = QCS8550 准备）。板端：**IQ8 / QCS8275（HTP v75）**。

**整个目录就是运行根目录**：把 `run_gd_640_device/` 拷到板端任意位置，`cd` 进去
`python3 run.py` 即可。前处理（tokenize + resize/归一化）→ 推理 → profiling → 后处理（解码 + 画框）
全部在本机完成，代码里**没有任何 ssh / rsync / 推送模型**的逻辑，也不需要连别的设备。

## 结论

| 项 | 结果 |
|---|---|
| 板端执行 | ✅ 前处理 + **每图一次推理（5 次）** + 后处理全部在 IQ8 上完成（`Finished Executing Graphs`） |
| 单帧耗时（HTP execute 均值，`Execute Stats (Average)` → NetRun） | **592.2 ms**（min 589.9 / max 596.7 ms），**IPS 1.635 inf/s ≈ 1.64 fps**（5 次推理，每图一次） |
| 进程墙钟 | 4.68 s（5 次推理 = 每图一次，含 Init/Prepare、profiling、出图） |
| 检出数（阈值 0.35，提示词统一 `cat . dog .`） | 2、5、1、2、2 —— 与图内容一致 |

逐样本（`inputs/meta.json` 顺序 = 文件名排序）：

| # | 图 | 原始尺寸 | 检出 | 分数 |
|---|---|---|---|---|
| 0 | cat_dog.jpeg | 1200×901 | 2 | cat 0.888 / dog 0.678 |
| 1 | cats.png | 854×479 | 5 | cat 0.702, 0.697, 0.696, 0.696, 0.689 |
| 2 | dog.jpg | 768×576 | 1 | dog 0.806 |
| 3 | dogs.jpg | 640×640 | 2 | dog 0.595 / 0.537 |
| 4 | person_dog_cat.png | 448×480 | 2 | dog 0.876 / cat 0.680 |

图例：`vis/<tag>.jpg` 绿框 = IQ8 板端结果，框上方 `短语 分数`，底部黑条写提示词 / 检出数 / 板端单帧耗时。

## 目录结构

```
run_gd_640_device/             整目录拷到板端，在板端原地跑（无外部依赖路径）
├── run.py                     唯一入口：前处理 → qnn-net-run → profiling → 后处理出图
├── README.md                  本文
├── imgs/                      输入图片（5 张）
├── ctx/                       模型 ctx（418 MB）
├── bert_tokenizer/            BERT 词表（vocab.txt + tokenizer_config.json，30522 词）
├── inputs/                    生成：native raw（5 图 × 6 输入）+ input_list.txt + meta.json + vocab.json
├── outputs/                   生成：qnn-net-run 的 Result_0..4 + profiling log
├── prof/                      生成：profile_summary.txt / profile_*.txt / netrun.log / power_burst.json / qnn_config.json
├── vis/                       生成：结果图 cat_dog / cats / dog / dogs / person_dog_cat .jpg
├── results.json               生成：逐样本检出（短语/分数/像素框/归一化框）+ 耗时
└── scripts/
    ├── text_preprocess.py     纯 numpy 的 BERT WordPiece + mask/position 生成（无 torch/transformers）
    ├── preprocess.py          caption + 图片 → native raw（可单独 CLI 调用）
    └── postprocess.py         读 raw → sigmoid/阈值/短语/像素框 → 出图 + results.json（可单独 CLI 调用）
```

`inputs/ outputs/ prof/ vis/ results.json` 都是运行产物，删掉后 `python3 run.py` 会重新生成。

## 板端环境（已实测满足）

| 项 | 板端实际 |
|---|---|
| 系统 / 架构 | Ubuntu 24.04.4 LTS，aarch64，8 核 |
| Python | 3.12.3 |
| 依赖 | numpy 1.26.4、Pillow 10.2.0（scipy 4.x 也有，但没用到；**无 torch / transformers**） |
| 工具 | PIL 字体 `/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf` |
| QNN 运行时 | `../qnn-248-sdk`：`qnn-net-run`、`qnn-profile-viewer`、`libQnnHtp.so`、`libQnnHtpV75Skel.so`（用 `--runtime` 或 `QNN_RUNTIME` 覆盖） |
| 内存 / 磁盘 | MemAvailable 10.1 GiB；`/` 剩 17 GB（整目录 437 MB，含 418 MB ctx） |

因为板端没有 torch/transformers，前处理被重写成**零第三方依赖**（标准库 + numpy + Pillow）：
BERT basic tokenizer / WordPiece 自行实现，mask 与 position 用 numpy 复刻官方
`generate_masks_with_special_tokens_and_transfer_map`。与官方 HF 实现逐元素核对过（见 §2）。

## 1. 模型接口（ctx native IO，见 `*.io.json`）

| 名字 | dtype | shape | 说明 |
|---|---|---|---|
| `image` | FLOAT_16 | `[1,640,640,3]` | **NHWC**（不是 NCHW），ImageNet mean/std 归一化后 |
| `input_ids` | INT_32 | `[1,64]` | BERT 词 id，`[CLS] cat . dog . [SEP]` + pad 0 |
| `attention_mask` | INT_32 | `[1,64]` | 1 = 有效 token |
| `token_type_ids` | INT_32 | `[1,64]` | 全 0 |
| `position_ids` | INT_32 | `[1,64]` | GroundingDINO 文本自注意力位置编码 |
| `text_self_attention_masks` | BOOL_8 | `[1,64,64]` | 文本自注意力可见性（True=可见，单位阵 + 每个短语块） |
| `pred_boxes` | FLOAT_16 | `[1,900,4]` | 归一化 cxcywh（相对 640×640 方形画布） |
| `pred_logits` | FLOAT_16 | `[1,900,256]` | 每 query 对 256 个 token 的 logit；前 64 列对应输入文本 |

**graph name = `groundingdino_qcs8550`**，`--native_input_tensor_names` 必须写成
`groundingdino_qcs8550:image,input_ids,attention_mask,token_type_ids,position_ids,text_self_attention_masks`
（写错会得到误导性的 "Graph Execution failure"；输入文件路径不存在同样会报这个错）。

## 2. 前处理（`scripts/preprocess.py` + `scripts/text_preprocess.py`，板端运行）

图片（官方 `GroundingDinoImageProcessor(size=640×640)` 语义）：

1. RGB 读取，**直接 resize 到 640×640**（`resample=2` = PIL BILINEAR），**不保比例、不 letterbox**；
2. `/255` rescale → ImageNet mean `[0.485,0.456,0.406]` / std `[0.229,0.224,0.225]`；
3. HWC float32 → 转 **NHWC fp16**（`[1,640,640,3]`，不做 transpose 成 NCHW）。

文本（板端纯 Python/numpy 实现，语义等同官方）：

1. caption 统一 `"cat . dog ."` —— 小写 + 去首尾空白 + 保证以 `.` 结尾（官方 `preprocess_caption`）；
2. BERT basic tokenizer（去重音、按空白/标点/CJK 切分）+ WordPiece 最长匹配（`##` 续接），词表 `bert_tokenizer/vocab.txt`；
3. 首尾加 `[CLS]/[SEP]`，超长按官方 `truncation` 截到 63 token + `[SEP]`，pad 0 到 64；
4. 特殊 token（`[CLS] [SEP] . ?`）切短语块 → `position_ids` 与 `text_self_attention_masks`，
   再 pad 到 64×64（pad 位置对角 True，与官方 `torch.eye` 初始化一致）；
5. 落盘 int32 的 ids / attention / token_type / position 与 uint8 的 mask（BOOL_8）。

### 与官方前处理的一致性

对照官方 transformers 实现（`GroundingDinoProcessor(size={"height":640,"width":640})` +
`padding="max_length", max_length=64, truncation=True`）逐元素核对：

| 张量 | 最大绝对差 |
|---|---|
| `input_ids` / `attention_mask` / `token_type_ids` / `position_ids` / `text_self_attention_masks` | **0**（含大写、重音、标点、超长截断等用例） |
| `image`（NHWC） | 9.7e-4 = **fp16 存储的量化上界**（fp32 下为 0） |

反例校验：把 resize 换成 BICUBIC 时像素差达 4.24（归一化空间），说明 resample 必须是官方双线性。
细节：`preprocessor_config.json` 的 `resample: 2` 就是 PIL `BILINEAR`；`do_pad: true` 是 batch 维度 padding，不做图像 letterbox。

与 AIMO 参考（`cbfcaab9-…/run_qcs8550/data`）对比：**30/30 个 raw 逐字节一致**，
板端重新生成的 raw 也与之一致。

**唯一偏离官方的两点，都来自 ctx 的固定形状**：

| 项 | 官方 repo `inference.py` | 本 ctx | 说明 |
|---|---|---|---|
| 图像尺寸 | 保比例 resize 到短边 800、长边 ≤1333 | **640×640 直接 resize** | 固定 shape 的 ctx 不能喂变长输入；`GroundingDinoImageProcessor` 给定显式 H/W 时官方实现本身就是「直接 resize」 |
| 文本长度 | `max_text_len=256` | **64** | 同上，ctx 的 BERT 位置编码固定 64；超长 caption 按官方 `truncation=True` 截断（保留 `[CLS]/[SEP]`） |

## 3. 在板端跑全流程

```bash
python3 run.py                     # 默认每张图各推理一次（= 图片数），直接出结果
python3 run.py --inferences 20     # 可选：重复推理 20 次做更稳的计时
python3 run.py --caption "person . car ." --box-thr 0.3
python3 run.py --runtime /path/to/qnn-2.48     # 运行时不在默认位置时
```

`run.py` 是唯一入口，纯 Python（只用标准库 + numpy + Pillow），依次执行：

1. 导入 `scripts/preprocess.py` → `inputs/*.raw` + `input_list.txt` + `meta.json` + `vocab.json`；
2. 生成 `prof/power_burst.json`（`burst`，`rpc_control_latency: 100`）与 `prof/qnn_config.json`
   （挂 `libQnnHtpNetRunExtensions.so`，`enable_graphs: ["groundingdino_qcs8550"]`）；
3. 检查 `MemAvailable ≥ 4 GiB`（避免 OOM，**不重启设备**），然后推理：

```bash
LD_LIBRARY_PATH=$RT ADSP_LIBRARY_PATH="$RT;/usr/lib/rfsa/adsp;/dsp" \
$RT/qnn-net-run --backend $RT/libQnnHtp.so \
  --retrieve_context ctx/groundingdino_qcs8550_fp16.qnn248.ctx.bin \
  --config_file prof/qnn_config.json \
  --input_list inputs/input_list.txt --output_dir outputs \
  --native_input_tensor_names=groundingdino_qcs8550:image,input_ids,... \
  --perf_profile burst --profiling_level basic \
  --num_inferences $NS --keep_num_outputs $NS --log_level error   # 每图一次
```

4. `qnn-profile-viewer --input_log outputs/qnn-profiling-data_0.log` → `prof/profile_*.txt`，
   **Execute Stats (Average) → NetRun** 即单帧耗时（`--keep_num_outputs 5` 保留前 5 次输出 = 5 张图各一次）；
5. 导入 `scripts/postprocess.py` → `vis/*.jpg` + `results.json`。

`ADSP_LIBRARY_PATH` 必须是**分号**分隔。`qnn-net-run` / `qnn-profile-viewer` 不在板端 PATH 上，
`run.py` 用运行时目录里的绝对路径调用，子进程的 `LD_LIBRARY_PATH` / `ADSP_LIBRARY_PATH` 由 `run.py` 设置。

## 4. 后处理（`scripts/postprocess.py`，板端运行）

1. `pred_logits.raw`（float32 落盘，900×256）取**前 64 列**（= 输入 token 位置），
   sigmoid（clip ±60 防溢出）→ 分数；`attention_mask=0` 的 pad 列置 −1；
2. 每个 query 取其中最大 token 分数作为该框分数，**阈值 0.35**；
3. `pred_boxes` 是相对 640×640 画布归一化的 `cxcywh`；因为前处理是「直接 resize 到方图」，
   像素坐标 = `x×原图宽, y×原图高`，即 `xyxy = ((cx∓w/2)·W, (cy∓h/2)·H)`（先 clip 到 [0,1]）；
4. 标签：该 query 分数 ≥0.5 的 token 中，去掉特殊 token / `##` 前缀后拼成短语（本任务即 `cat` / `dog`）；
5. 画框 + 短语 + 分数，底部写提示词 / 检出数 / 板端单帧耗时；每图一张 `vis/<tag>.jpg`，
   数字汇总到 `results.json`。后处理用 `inputs/vocab.json` 反查词，不需要 tokenizer 库。

## 5. 与参考运行的一致性

与 AIMO 参考 IQ8 运行（`cbfcaab9-…/run_iq8`，同 sha ctx、同 5 图、同提示词）结果一致：

| 图 | 参考分数 | 本次分数 |
|---|---|---|
| cat_dog | cat 0.888 / dog 0.678 | cat 0.888 / dog 0.678 |
| cats | 5 × cat ≈0.68–0.70 | 5 × cat 0.689–0.702 |
| dog | dog 0.806 | dog 0.806 |
| dogs | 0.595 / 0.537 | 0.595 / 0.537 |
| person_dog_cat | dog 0.876 / cat 0.680 | dog 0.876 / cat 0.680 |

耗时：参考 620.7 ms/frame；本目录早期「host 推送 + 板端推理」流程测得 618.9–620.1 ms；
改为**全板端流程**后稳定在 **591–592 ms**；默认每图只推理一次时（5 次）测得 **592.2 ms**（589.9–596.7 ms），检出完全不变。

## 6. 备注

- 默认「每张图只推理一次」，直接出结果；需要稳定计时统计时再传重复次数（如 20）。
- 这是 **QCS8550（v73/soc 66）** 准备的 ctx，在 IQ8（HTP v75）上可以跑（`qnn-248-sdk` 只带 V75 skel，
  实测正常）；正式交付 IQ8 建议按 v75 重导以发挥 HTP 优化。
- 板端没有 torch/transformers，所以前处理是零依赖实现；换其他 caption 时也要维持这一点
  （不要 import transformers，否则板端跑不了）。
- `outputs/`（约 4.5 MB）是中间产物，可随时删除；结论在 `vis/` + `results.json`。
- 本目录不再有 `tokenizer/`（后处理只用 `inputs/vocab.json`）和汇总图 `summary.png`。