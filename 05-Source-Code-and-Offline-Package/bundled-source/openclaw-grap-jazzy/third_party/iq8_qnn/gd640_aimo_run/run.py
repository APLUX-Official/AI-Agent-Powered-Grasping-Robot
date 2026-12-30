#!/usr/bin/env python3
"""GroundingDINO 640 (QNN 2.48 ctx) 板端一键运行 —— 纯 Python，无 bash/ssh/rsync。

整个目录就是运行根目录：代码、ctx、BERT 词表、图片都在里面，
前处理 → qnn-net-run → profiling → 后处理出图全部在本机（板端）完成。

依赖：python3 + numpy + Pillow + QNN 2.48 运行时（qnn-net-run / qnn-profile-viewer）。
默认每张图只推理一次，直接出结果。

用法：
    python3 run.py                      # 默认每图一次
    python3 run.py --inferences 20      # 重复推理 20 次（更稳的计时）
    python3 run.py --caption "cat . dog ." --box-thr 0.35
    python3 run.py --runtime /path/to/qnn-2.48
"""
import argparse
import json
import os
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(ROOT, "scripts"))

from postprocess import parse_netrun_ms, render          # noqa: E402
from preprocess import preprocess                       # noqa: E402

GRAPH = "groundingdino_qcs8550"
TENSORS = ",".join(["image", "input_ids", "attention_mask", "token_type_ids",
                    "position_ids", "text_self_attention_masks"])
DEFAULT_RUNTIME = "./qnn-248-sdk"


def check_env(runtime):
    problems = []
    for tool in ("qnn-net-run", "qnn-profile-viewer"):
        if not os.access(os.path.join(runtime, tool), os.X_OK):
            problems.append(f"missing {runtime}/{tool}")
    if not os.access(os.path.join(runtime, "libQnnHtp.so"), os.R_OK):
        problems.append(f"missing {runtime}/libQnnHtp.so")
    try:
        import numpy, PIL                                   # noqa: F401
    except ImportError as e:
        problems.append(f"missing python dep: {e}")
    if problems:
        raise SystemExit("环境不满足：\n  " + "\n  ".join(problems))


def mem_available_kb():
    with open("/proc/meminfo") as f:
        for line in f:
            if line.startswith("MemAvailable"):
                return int(line.split()[1])
    return 0


def main():
    ap = argparse.ArgumentParser(description="GroundingDINO 640 QNN 板端全流程")
    ap.add_argument("--inferences", type=int, default=0, help="推理次数，0 = 每张图一次")
    ap.add_argument("--caption", default="cat . dog .")
    ap.add_argument("--text-len", type=int, default=64)
    ap.add_argument("--size", type=int, default=640)
    ap.add_argument("--box-thr", type=float, default=0.35)
    ap.add_argument("--runtime", default=os.environ.get("QNN_RUNTIME", DEFAULT_RUNTIME))
    ap.add_argument("--ctx", default=os.path.join(ROOT, "ctx",
                                                  "groundingdino_qcs8550_fp16.qnn248.ctx.bin"))
    ap.add_argument("--imgs", default=os.path.join(ROOT, "imgs"))
    ap.add_argument("--inputs", default=os.path.join(ROOT, "inputs"))
    ap.add_argument("--outputs", default=os.path.join(ROOT, "outputs"))
    ap.add_argument("--prof", default=os.path.join(ROOT, "prof"))
    ap.add_argument("--vis", default=os.path.join(ROOT, "vis"))
    ap.add_argument("--results", default=os.path.join(ROOT, "results.json"))
    ap.add_argument("--skip-preprocess", action="store_true",
                    help="复用已有 inputs/（默认每次都重新生成）")
    args = ap.parse_args()

    for d in (args.prof, args.vis, os.path.dirname(args.results)):
        os.makedirs(d, exist_ok=True)
    check_env(args.runtime)
    print(f"== env  python {sys.version.split()[0]}  runtime {args.runtime}", flush=True)

    # ---------- 1. 前处理 ----------
    if args.skip_preprocess:
        meta = json.load(open(os.path.join(args.inputs, "meta.json")))
        print(f"== preprocess  (reuse {args.inputs})", flush=True)
    else:
        print("== preprocess", flush=True)
        meta = preprocess(args.imgs, args.inputs, args.caption, args.text_len,
                          args.size, None, args.inputs)
    n = len(meta["samples"])
    num_inf = args.inferences if args.inferences > 0 else n   # 默认每图一次

    # ---------- 2. qnn-net-run 配置 ----------
    power = os.path.join(args.prof, "power_burst.json")
    config = os.path.join(args.prof, "qnn_config.json")
    with open(power, "w") as f:
        json.dump({"devices": [{"cores": [{"perf_profile": "burst",
                                           "rpc_control_latency": 100}]}]}, f, indent=2)
    with open(config, "w") as f:
        json.dump({"backend_extensions": {
                        "shared_library_path": f"{args.runtime}/libQnnHtpNetRunExtensions.so",
                        "config_file_path": power},
                   "context_configs": {"enable_graphs": [GRAPH]}}, f, indent=2)

    avail = mem_available_kb()
    if avail < 4 * 1024 * 1024:
        raise SystemExit(f"内存不足：MemAvailable {avail} kB < 4 GiB")
    print(f"== qnn-net-run x{num_inf}  (samples={n}, MemAvailable {avail // 1024} MB)", flush=True)

    # ---------- 3. 推理 ----------
    env = os.environ.copy()
    env["LD_LIBRARY_PATH"] = args.runtime
    env["ADSP_LIBRARY_PATH"] = f"{args.runtime};/usr/lib/rfsa/adsp;/dsp"   # 分号分隔
    cmd = [os.path.join(args.runtime, "qnn-net-run"),
           "--backend", os.path.join(args.runtime, "libQnnHtp.so"),
           "--retrieve_context", args.ctx,
           "--config_file", config,
           "--input_list", os.path.join(args.inputs, "input_list.txt"),
           "--output_dir", args.outputs,
           "--native_input_tensor_names", f"{GRAPH}:{TENSORS}",
           "--perf_profile", "burst", "--profiling_level", "basic",
           "--num_inferences", str(num_inf), "--keep_num_outputs", str(n),
           "--log_level", "error"]
    t0 = time.time()
    proc = subprocess.run(cmd, env=env, capture_output=True, text=True)
    wall = time.time() - t0
    with open(os.path.join(args.prof, "netrun.log"), "w") as f:
        f.write(proc.stdout + proc.stderr)
    if proc.returncode:
        tail = "\n".join((proc.stdout + proc.stderr).splitlines()[-15:])
        raise SystemExit(f"qnn-net-run 失败 (exit {proc.returncode})\n{tail}")
    print(f"   done in {wall:.2f}s", flush=True)

    # ---------- 4. profiling ----------
    summary = os.path.join(args.prof, "profile_summary.txt")
    open(summary, "w").close()
    for name in sorted(os.listdir(args.outputs)):
        if not name.startswith("qnn-profiling-data"):
            continue
        log = os.path.join(args.outputs, name)
        view = subprocess.run([os.path.join(args.runtime, "qnn-profile-viewer"),
                               "--input_log", log],
                              env=env, capture_output=True, text=True)
        txt = view.stdout
        with open(os.path.join(args.prof, f"profile_{name}.txt"), "w") as f:
            f.write(txt)
        if "Execute Stats" in txt:
            with open(summary, "a") as f:
                lines, keep = txt.splitlines(), False
                for line in lines:
                    keep = keep or "Execute Stats" in line
                    if keep:
                        f.write(line + "\n")
    ms = parse_netrun_ms(args.prof)
    if ms is not None:
        print(f"   单帧耗时 (Execute Stats Average -> NetRun): {ms:.1f} ms  "
              f"({1000 / ms:.3f} fps)", flush=True)

    # ---------- 5. 后处理出图 ----------
    print("== postprocess", flush=True)
    render(args.inputs, args.outputs, args.vis, args.results, ms=ms, wall=round(wall, 2),
           box_thr=args.box_thr, graph=GRAPH)
    print(f"== done  结果图 {args.vis}  明细 {args.results}  "
          f"耗时 {ms:.1f} ms/帧" if ms else f"== done  结果图 {args.vis}")


if __name__ == "__main__":
    main()