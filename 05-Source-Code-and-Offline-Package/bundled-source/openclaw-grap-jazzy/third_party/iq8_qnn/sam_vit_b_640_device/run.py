#!/usr/bin/env python3
"""SAM ViT-B 640 (QNN 2.48 ctx) 板端一键运行 —— 纯 Python，无 bash/ssh/rsync。

整个目录就是运行根目录：代码、ctx、图片都在里面，
前处理 → qnn-net-run（encoder / decoder 各一次）→ profiling → 后处理出图
全部在本机（板端）完成。

依赖：python3 + numpy + Pillow + QNN 2.48 运行时（qnn-net-run / qnn-profile-viewer）。
默认每张图推理一次，直接出结果。

用法：
    python3 run.py                      # 默认每图一次
    python3 run.py --inferences 20      # 重复推理 20 次（更稳的计时）
    python3 run.py --only dog           # 只跑一张
    python3 run.py --box 20,230,420,530 # 覆盖 box（原图坐标，配合 --only）
    python3 run.py --runtime /path/to/qnn-2.48
"""
import argparse
import json
import os
import shutil
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(ROOT, "scripts"))

from postprocess import netrun_ms, render          # noqa: E402
from preprocess import preprocess                  # noqa: E402

ENCODER = "sam_vit_b_encoder_00_12_640_g4_q200_piqaro_safe_w8a16"
DECODER = "sam_vit_b_decoder_box_640_piqaro_fp16"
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


def write_configs(prof_dir, runtime):
    power = os.path.join(prof_dir, "power_burst.json")
    with open(power, "w") as f:
        json.dump({"devices": [{"cores": [{"perf_profile": "burst",
                                           "rpc_control_latency": 100}]}]}, f, indent=2)
    configs = {}
    for stage, graph in (("encoder", ENCODER), ("decoder", DECODER)):
        path = os.path.join(prof_dir, f"qnn_config_{stage}.json")
        with open(path, "w") as f:
            json.dump({"backend_extensions": {
                            "shared_library_path": f"{runtime}/libQnnHtpNetRunExtensions.so",
                            "config_file_path": power},
                       "context_configs": {"enable_graphs": [graph]}}, f, indent=2)
        configs[stage] = path
    return configs


def run_graph(stage, graph, config, input_list, out_dir, ctx, runtime, prof_dir,
              inferences, keep):
    """一次 qnn-net-run；num_inferences 次推理，保留 keep 份 Result_i（i = 每行输入）。"""
    os.makedirs(out_dir, exist_ok=True)
    for name in os.listdir(out_dir):                 # 清掉上一次的日志与 Result_i
        if name.startswith("qnn-profiling-data"):
            os.remove(os.path.join(out_dir, name))
        elif name.startswith("Result_"):
            shutil.rmtree(os.path.join(out_dir, name))

    env = os.environ.copy()
    env["LD_LIBRARY_PATH"] = runtime
    env["ADSP_LIBRARY_PATH"] = f"{runtime};/usr/lib/rfsa/adsp;/dsp"   # 分号分隔
    cmd = [os.path.join(runtime, "qnn-net-run"),
           "--backend", os.path.join(runtime, "libQnnHtp.so"),
           "--retrieve_context", ctx,
           "--config_file", config,
           "--input_list", input_list,
           "--output_dir", out_dir,
           "--perf_profile", "burst", "--profiling_level", "basic",
           "--num_inferences", str(inferences), "--keep_num_outputs", str(keep),
           "--use_mmap", "--log_level", "error"]
    t0 = time.time()
    proc = subprocess.run(cmd, env=env, capture_output=True, text=True)
    wall = time.time() - t0
    log = os.path.join(prof_dir, f"netrun_{stage}.log")
    with open(log, "w") as f:
        f.write(proc.stdout + proc.stderr)
    if proc.returncode:
        tail = "\n".join((proc.stdout + proc.stderr).splitlines()[-15:])
        raise SystemExit(f"qnn-net-run 失败 [{stage}] (exit {proc.returncode})\n{tail}")

    ms = None
    summary = os.path.join(prof_dir, "profile_summary.txt")
    for name in sorted(os.listdir(out_dir)):
        if not name.startswith("qnn-profiling-data"):
            continue
        log_path = os.path.join(out_dir, name)
        view = subprocess.run([os.path.join(runtime, "qnn-profile-viewer"),
                               "--input_log", log_path],
                              env=env, capture_output=True, text=True)
        txt = view.stdout
        with open(os.path.join(prof_dir, f"profile_{stage}_{name}.txt"), "w") as f:
            f.write(txt)
        if "Execute Stats" in txt:
            with open(summary, "a") as f:
                f.write(f"[{stage}] {name}\n")
                keep = False
                for line in txt.splitlines():
                    keep = keep or "Execute Stats" in line
                    if keep:
                        f.write(line + "\n")
        stage_ms = netrun_ms(txt)
        ms = stage_ms if stage_ms is not None else ms
    print(f"   {stage} done in {wall:.2f}s"
          + (f"  NetRun {ms:.1f} ms/frame" if ms else ""), flush=True)
    return {"wall_seconds": round(wall, 2), "graph_ms": round(ms, 3) if ms else None}


def main():
    ap = argparse.ArgumentParser(description="SAM ViT-B 640 QNN 板端全流程")
    ap.add_argument("--inferences", type=int, default=0, help="每张图推理次数，0 = 一次")
    ap.add_argument("--size", type=int, default=640)
    ap.add_argument("--only", default=None, help="只跑指定图片（文件名不含扩展名）")
    ap.add_argument("--box", default=None,
                    help="覆盖 box（原图坐标 x0,y0,x1,y1），一般配合 --only")
    ap.add_argument("--runtime", default=os.environ.get("QNN_RUNTIME", DEFAULT_RUNTIME))
    ap.add_argument("--encoder-ctx",
                    default=os.path.join(ROOT, "ctx", "sam_vit_b_encoder_640.bin"))
    ap.add_argument("--decoder-ctx",
                    default=os.path.join(ROOT, "ctx", "sam_vit_b_decoder_640.bin"))
    ap.add_argument("--imgs", default=os.path.join(ROOT, "imgs"))
    ap.add_argument("--inputs", default=os.path.join(ROOT, "inputs"))
    ap.add_argument("--outputs", default=os.path.join(ROOT, "outputs"))
    ap.add_argument("--prof", default=os.path.join(ROOT, "prof"))
    ap.add_argument("--vis", default=os.path.join(ROOT, "vis"))
    ap.add_argument("--results", default=os.path.join(ROOT, "results.json"))
    ap.add_argument("--skip-preprocess", action="store_true",
                    help="复用已有 inputs/（默认每次都重新生成）")
    ap.add_argument("--check-only", action="store_true", help="只做环境自检")
    args = ap.parse_args()

    for d in (args.prof, args.vis, args.outputs, os.path.dirname(args.results)):
        os.makedirs(d, exist_ok=True)
    check_env(args.runtime)
    print(f"== env  python {sys.version.split()[0]}  runtime {args.runtime}", flush=True)
    if not os.path.exists(args.encoder_ctx):
        raise SystemExit(f"缺少模型 {args.encoder_ctx}")
    if not os.path.exists(args.decoder_ctx):
        raise SystemExit(f"缺少模型 {args.decoder_ctx}")
    if not os.access(os.path.join(args.runtime, "qnn-net-run"), os.X_OK):
        raise SystemExit(f"缺少运行时 {args.runtime}/qnn-net-run")
    if args.check_only:
        import numpy, PIL
        print(f"== check  numpy {numpy.__version__}  pillow {PIL.__version__}", flush=True)
        for p in (args.encoder_ctx, args.decoder_ctx):
            print(f"== check  ctx {p} ({os.path.getsize(p) / 2**20:.0f} MiB)", flush=True)
        print(f"== check  MemAvailable {mem_available_kb() // 1024} MB", flush=True)
        print("== check  OK", flush=True)
        return

    # ---------- 1. 前处理 ----------
    if args.skip_preprocess:
        meta = json.load(open(os.path.join(args.inputs, "meta.json")))
        print(f"== preprocess  (reuse {args.inputs})", flush=True)
    else:
        print("== preprocess", flush=True)
        images = None
        boxes = None
        if args.only or args.box:
            names = sorted(p for p in os.listdir(args.imgs)
                           if os.path.splitext(p)[0] == args.only)
            if args.only and not names:
                raise SystemExit(f"{args.imgs} 里没有 {args.only}")
            images = names or None
            if args.box:
                tags = [os.path.splitext(n)[0] for n in (names or
                        sorted(os.listdir(args.imgs)))]
                boxes = {tag: [float(v) for v in args.box.split(",")] for tag in tags}
        meta = preprocess(args.imgs, args.inputs, args.size, images, boxes)
    n = len(meta["samples"])
    num_inf = args.inferences if args.inferences > 0 else n

    # ---------- 2. qnn-net-run 配置 ----------
    configs = write_configs(args.prof, args.runtime)
    avail = mem_available_kb()
    if avail < 4 * 1024 * 1024:
        raise SystemExit(f"内存不足：MemAvailable {avail} kB < 4 GiB")
    open(os.path.join(args.prof, "profile_summary.txt"), "w").close()
    print(f"== qnn-net-run x{num_inf}  (samples={n}, MemAvailable {avail // 1024} MB)",
          flush=True)

    # ---------- 3. 推理 ----------
    # encoder：一次跑完全部图片，输出 outputs/encoder/Result_i/image_embeddings.raw
    enc_list = os.path.join(args.inputs, "input_list.txt")
    timings = run_graph("encoder", ENCODER, configs["encoder"], enc_list,
                        os.path.join(args.outputs, "encoder"), args.encoder_ctx,
                        args.runtime, args.prof, num_inf, n)

    # decoder：每行 = 一张图的 embedding + box，输出 outputs/decoder/Result_i/
    lines = []
    for s in meta["samples"]:
        embedding = os.path.join(args.outputs, "encoder", f"Result_{s['index']}",
                                 "image_embeddings.raw")
        if not os.path.exists(embedding):
            raise SystemExit(f"encoder 没有输出 {embedding}")
        lines.append(f"{embedding} {s['box_raw']}")
    dec_list = os.path.join(args.inputs, "input_list_decoder.txt")
    with open(dec_list, "w") as f:
        f.write("\n".join(lines) + "\n")
    dec_timing = run_graph("decoder", DECODER, configs["decoder"], dec_list,
                           os.path.join(args.outputs, "decoder"), args.decoder_ctx,
                           args.runtime, args.prof, num_inf, n)

    # ---------- 4. 后处理出图 ----------
    print("== postprocess", flush=True)
    per_image = {}
    for s in meta["samples"]:
        per_image[s["tag"]] = {
            "graph_ms": (round(timings["graph_ms"] + dec_timing["graph_ms"], 3)
                         if timings["graph_ms"] and dec_timing["graph_ms"] else None),
            "inference_ms": round((timings["wall_seconds"] + dec_timing["wall_seconds"]) * 1000, 1),
            "total_ms": round((timings["graph_ms"] + dec_timing["graph_ms"]), 3)
                         if timings["graph_ms"] and dec_timing["graph_ms"] else None,
        }
    render(meta, args.outputs, args.vis, args.results, timings=per_image,
           size=args.size, graph=ENCODER,
           stage_ms={stage: t["graph_ms"] for stage, t in
                     (("encoder", timings), ("decoder", dec_timing))})
    print(f"== done  结果图 {args.vis}  明细 {args.results}", flush=True)


if __name__ == "__main__":
    main()