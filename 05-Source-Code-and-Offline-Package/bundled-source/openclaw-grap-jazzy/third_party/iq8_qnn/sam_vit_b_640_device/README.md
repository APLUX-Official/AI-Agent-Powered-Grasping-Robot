# run_sam_vit_b_640_device — SAM ViT-B 640 的 IQ8 板端全流程（全部在板端执行）

模型：`ctx/sam_vit_b_640.bin`（QNN 2.48 context，2 张图：encoder + decoder，
127,579,552 B，sha256 `18ef1dc7…bedbdc`）。板端：IQ8 / QCS8275（HTP v75）。

**整个目录就是运行根目录**：把 `run_sam_vit_b_640_device/` 拷到板端任意位置，
`cd` 进去 `python3 run.py` 即可。前处理（resize/归一化/补零/box 映射）→ 推理 →
profiling → 后处理（mask 恢复 + 叠加图）全部在本机完成，代码里**没有任何 bash /
rsync / 推送模型**的逻辑。

## 用法

```bash
python3 run.py                      # 默认每张图推理一次
python3 run.py --inferences 10      # 每张图 10 次（更稳的计时）
python3 run.py --only dog           # 只跑一张
python3 run.py --box 20,230,420,530 # 覆盖 box（原图坐标，一般配合 --only）
python3 run.py --skip-preprocess    # 复用 inputs/
python3 run.py --check-only         # 只做环境自检
python3 run.py --runtime /path/to/qnn-2.48
```

板端依赖：`python3` + `numpy` + `Pillow`；运行时默认
`../qnn-248-sdk`（`--runtime` 或 `QNN_RUNTIME` 覆盖）。

## 目录结构

```
run_sam_vit_b_640_device/      整目录拷到板端，在板端原地跑
├── run.py                     唯一入口：前处理 → encoder/decoder 两次 qnn-net-run
│                              → profiling → 后处理出图
├── README.md                  本文
├── imgs/                      输入图片（dog / groceries / truck）
├── ctx/sam_vit_b_640.bin      模型 ctx（2 张图）
├── inputs/                    生成：<tag>_image.raw / <tag>_box.raw / input_list.txt /
│                              input_list_decoder.txt / meta.json
├── outputs/                   生成：encoder/Result_0..N-1、decoder/Result_0..N-1
│                              + qnn-profiling-data_*.log
├── prof/                      生成：power_burst.json / qnn_config_{encoder,decoder}.json /
│                              netrun_*.log / profile_*.txt / profile_summary.txt
├── vis/                       生成：结果图 dog / groceries / truck .jpg
├── results.json               生成：逐样本 box / iou_pred / mask 面积 / 耗时
├── deploy.py                  可选：主机侧纯 Python 推送 + 触发（不影响板上运行）
├── device_ip.txt              可选：deploy.py 读的设备地址
├── legacy_host/               归档：旧的 run_sam.py / run_device.py / run_all.sh 和历史产物
└── scripts/
    ├── preprocess.py          图片 + box → native raw（可单独 CLI 调用）
    └── postprocess.py         读 raw → 双线性恢复 → mask/叠加图 + results.json
```

`inputs/ outputs/ prof/ vis/ results.json` 都是运行产物，删掉后 `python3 run.py` 会重新生成。

## 模型接口（ctx native IO）

| 名字 | dtype | shape | 说明 |
|---|---|---|---|
| `image` | FLOAT_32 | `[1,640,640,3]` | **NHWC**，最长边缩放到 640、ImageNet mean/std、右下补零 |
| `box` | FLOAT_32 | `[1,1,4]` | xyxy，640 坐标系（prompt 由原图 box 乘 scale 得到） |
| `image_embeddings` | FLOAT_32 | `[1,40,40,256]` | encoder 输出，直接喂 decoder |
| `low_res_masks` | FLOAT_32 | `[1,1,160,160]` | decoder 输出 logits（未阈值） |
| `iou_pred` | FLOAT_32 | `[1,1]` | 预测 IoU |

`run.py` 的两次推理：

1. **encoder**：`--input_list inputs/input_list.txt`，每行一张图 → `outputs/encoder/Result_i/`
2. **decoder**：`inputs/input_list_decoder.txt` 每行 = 上一行对应的
   `image_embeddings.raw` + `box.raw` → `outputs/decoder/Result_i/`

两次都用 `--keep_num_outputs N`（N = 图片数或 `--inferences`），所以每张图的结果按
`Result_<index>` 落盘；profiling 取 `Execute Stats (Average)` 的 NetRun 均值。

## 后处理

`160×160 logits → 双线性放大到 640（等价 torch `align_corners=False`）→ 裁掉右下
补零区 → 放大回原图 → `logits > 0` 得 mask → 叠红色 + 画 box → 底部写 box/iou/面积/耗时`。
原始 numpy 实现与 torch 版逐像素一致（历史三图 mask 面积 75876 / 11285 / 630463，
本次复跑完全一致）。

## 历史实测（2026-11-13，旧分段流程，同一份 ctx）

| 图片 | encoder | decoder | 合计 | IoU_pred | mask 面积 |
|---|---:|---:|---:|---:|---:|
| dog.jpg | 224.428 ms | 3.670 ms | 228.098 ms | 0.9966 | 75,876 px |
| groceries.jpg | 223.951 ms | 4.459 ms | 228.410 ms | 0.9790 | 11,285 px |
| truck.jpg | 224.343 ms | 3.495 ms | 227.838 ms | 0.9995 | 630,463 px |

精度（对 PyTorch FP32）：logits 余弦 0.9994–0.9999，原图 mask IoU 0.9933 / 0.9959 / 0.9838。

⚠️ 重构后的 `run.py`（两次批量 qnn-net-run）只在本地用桩运行时走通过全流程
（输入/输出与历史 raw 一致，mask 面积完全对上），**尚未在真板上执行**：
2026-11-18 板子 `192.168.112.204` 不可达（No route to host）。上板后应把实测值
更新到 `results.json`。

## 注意事项

1. `image` 必须是 NHWC；喂 NCHW 不报错但 embedding 余弦只有 0.49。
2. raw 一律按 float32 读写（与 ctx 内部 fp16/uint16 无关）。
3. `qnn-net-run` 的输出目录会累积 `qnn-profiling-data_N.log`，`run.py` 每次先清掉。
4. 内存 `< 4 GiB` 时直接退出，不重启设备。
5. box 按文件名登记在 `scripts/preprocess.py` 的 `BOXES` 里（原图坐标）；
   未登记的图用整幅图作 prompt。