#!/usr/bin/env python3
"""将分离输出／更新的 Linux 动态库与同输入 Normal 基准按主步快照比较。"""
import argparse
import csv
import ctypes as ct
import hashlib
import json
from pathlib import Path
import re
import subprocess
import sys

import numpy as np
from validate_linux import ROOT, Output, flatten


def normalized_source(path):
    source = re.sub(r"/\*.*?\*/", "", path.read_text(), flags=re.S)
    return re.sub(r"\s+", "", source)


def tolerance(column):
    """验收容差在比较前按物理量指定，未根据本次差值放宽。"""
    if column.startswith("rpm."):
        return 1e-3, 1e-7, "RPM"
    if column == "atmosphere.AirPressure_Pa":
        return 1e-3, 1e-9, "Pa"
    if column.startswith("atmosphere."):
        return 1e-7, 1e-8, "字段对应 SI 单位"
    if column.startswith("force_moment.M_b_Nm"):
        return 1e-6, 1e-7, "N m"
    if column.startswith("force_moment.F_b_N"):
        return 1e-5, 1e-7, "N"
    if column.startswith("state.DCM_n2b") or column.startswith("state.q["):
        return 1e-7, 1e-7, "无量纲"
    if column in ("state.phi_rad", "state.theta_rad", "state.psi_rad"):
        return 1e-7, 1e-7, "rad"
    if column.startswith("state.PosGPS_vec[") and column != "state.PosGPS_vec[3]":
        return 1e-8, 1e-10, "deg"
    if column.endswith("_dot"):
        return 1e-4, 1e-7, "字段对应 SI 导数单位"
    return 1e-6, 1e-7, "字段对应单位"


def generate_trace(library, input_file, output_file, scale):
    lib = ct.CDLL(str(library))
    ptr = ct.POINTER(ct.c_double)
    lib.cj_g2_step.argtypes = [ptr, ptr, ct.POINTER(Output)]
    lib.cj_g2_output_size.restype = ct.c_size_t
    lib.cj_g2_sample_time.restype = ct.c_double
    lib.cj_g2_time.restype = ct.c_double
    assert ct.sizeof(Output) == lib.cj_g2_output_size()
    assert lib.cj_g2_initialize() == 0
    assert lib.cj_g2_initialize() == -1
    inputs = np.loadtxt(input_file, delimiter=",", skiprows=1)
    rows = []
    names = []
    for row in inputs:
        y = Output()
        motors = (ct.c_double * 4)(*(row[1:5] * scale))
        terrain = (ct.c_double * 15)(*row[5:20])
        assert lib.cj_g2_step(motors, terrain, ct.byref(y)) == 0
        flat = flatten(y)
        sample_time = lib.cj_g2_sample_time()
        assert abs(sample_time-row[0]) < 1e-10
        assert abs(lib.cj_g2_time()-sample_time-.001) < 1e-10
        names = ["time", *flat.keys()]
        values = [sample_time, *flat.values()]
        assert np.isfinite(values).all()
        rows.append(values)
    with output_file.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(names)
        writer.writerows(rows)


def run(library, output, scale=1):
    command = [sys.executable, __file__, "--worker", "--library", str(library),
               "--output", str(output), "--scale", str(scale)]
    result = subprocess.run(command, capture_output=True, text=True, timeout=60)
    assert result.returncode == 0, result.stderr or result.stdout
    return output


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--worker", action="store_true")
    parser.add_argument("--library", type=Path, default=ROOT / "build_split/libcj_g2_plant.so")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--scale", type=float, default=1)
    args = parser.parse_args()
    input_file = ROOT / "matlab/g2_reference_input.csv"
    if args.worker:
        generate_trace(args.library, input_file, args.output, args.scale)
        return
    # 当前接口结构与物理常量一致；生成器输出的注释不作为数值差异。
    for name in ("G2_CJ_Plant_Export_types.h", "G2_CJ_Plant_Export_data.c"):
        assert normalized_source(ROOT / "packaged_code" / name) == normalized_source(ROOT / "split_code" / name), name
    folder = ROOT / "_local/results/split_comparison"
    folder.mkdir(exist_ok=True, parents=True)
    actual_path = run(args.library, folder / "linux_reference.csv")
    baseline_path = ROOT / "results/matlab_reference/g2_reference_baseline.csv"
    with actual_path.open() as f:
        columns = next(csv.reader(f))
    with baseline_path.open() as f:
        reference_columns = next(csv.reader(f))
    assert columns == reference_columns
    actual = np.loadtxt(actual_path, delimiter=",", skiprows=1)
    reference = np.loadtxt(baseline_path, delimiter=",", skiprows=1)
    assert actual.shape == reference.shape == (2001, 76)
    assert np.isfinite(actual).all() and np.isfinite(reference).all()
    np.testing.assert_allclose(actual[:, 0], reference[:, 0], rtol=0, atol=1e-10)
    metrics = []
    for i, column in enumerate(columns[1:], 1):
        absolute, relative, unit = tolerance(column)
        difference = np.abs(actual[:, i]-reference[:, i])
        allowed = absolute+relative*np.abs(reference[:, i])
        worst = int(np.argmax(difference))
        metrics.append({"signal": column, "max_abs_error": float(difference[worst]),
                        "rmse": float(np.sqrt(np.mean(difference**2))),
                        "worst_time_s": float(reference[worst, 0]),
                        "max_allowed_fraction": float(np.max(difference/allowed)),
                        "abs_tolerance": absolute, "rel_tolerance": relative,
                        "unit": unit, "passed": bool(np.all(difference <= allowed))})
    # 分离入口仍为全局单实例：以真正独立的进程验证两种输入的并发隔离。
    other_solo = run(args.library, folder / "linux_other_solo.csv", .8)
    processes = []
    for label, scale in (("reference", 1), ("other", .8)):
        path = folder / f"linux_{label}_parallel.csv"
        processes.append((path, subprocess.Popen([sys.executable, __file__, "--worker",
            "--library", str(args.library), "--output", str(path), "--scale", str(scale)],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)))
    for path, process in processes:
        stdout, stderr = process.communicate(timeout=60)
        assert process.returncode == 0, stderr or stdout
    assert actual_path.read_bytes() == (folder / "linux_reference_parallel.csv").read_bytes()
    assert other_solo.read_bytes() == (folder / "linux_other_parallel.csv").read_bytes()
    assert actual_path.read_bytes() != other_solo.read_bytes()
    report = {"samples": len(actual), "output_scalars": 75,
              "all_outputs_finite": True, "all_signals_passed": all(m["passed"] for m in metrics),
              "passed_signals": sum(m["passed"] for m in metrics),
              "model_version": "1.3", "solver": "ode4", "step_s": .001,
              "snapshot": "set inputs -> output -> copy Y/time -> update",
              "initial_quaternion": actual[0, [columns.index(f"state.q[{i}]") for i in range(1, 5)]].tolist(),
              "process_isolation_passed": True,
              "source_zip_sha256": "f78af1fabb96567d91b62ab5eb875d049ba14ae39e053f370bd14c65652e5cc4",
              "library_sha256": hashlib.sha256(args.library.read_bytes()).hexdigest(),
              "reference_csv_sha256": hashlib.sha256(baseline_path.read_bytes()).hexdigest(),
              "input_csv_sha256": hashlib.sha256(input_file.read_bytes()).hexdigest(),
              "metrics": metrics}
    (folder / "comparison.json").write_text(json.dumps(report, ensure_ascii=False, indent=2)+"\n")
    with (folder / "comparison_by_signal.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(metrics[0]))
        writer.writeheader()
        writer.writerows(metrics)
    print(f"通过 {report['passed_signals']}/75 个输出，2001 个主步时间点")
    for m in sorted(metrics, key=lambda x: x["max_allowed_fraction"], reverse=True)[:8]:
        print(m["signal"], "max_abs", m["max_abs_error"], "fraction", m["max_allowed_fraction"], "pass", m["passed"])
    assert report["all_signals_passed"], "存在差异；请检查逐字段报告，不自动放宽容差。"


if __name__ == "__main__":
    main()
