#!/usr/bin/env python3
"""同一当前风模型的两组 Normal/Linux 主步快照对照与零风回归。"""
import argparse
import configparser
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
from compare_reference import tolerance, normalized_source

HANDOFF = ROOT / "wind_current"
RESULTS = ROOT / "_local/results/wind_comparison"
INPUTS = {"zero": "g2_reference_input.csv", "wind": "g2_wind_input.csv"}


def read_csv(path):
    with path.open() as f:
        names = next(csv.reader(f))
    values = np.loadtxt(path, delimiter=",", skiprows=1)
    assert np.isfinite(values).all()
    return names, values


def worker(case, library, output):
    names, inputs = read_csv(HANDOFF / INPUTS[case])
    assert inputs.shape == (2001, 23)
    assert names == ["time", *[f"motor{i}" for i in range(1, 5)],
                     *[f"terrain{i}" for i in range(1, 16)], "wind_n", "wind_e", "wind_d"]
    lib = ct.CDLL(str(library))
    ptr = ct.POINTER(ct.c_double)
    lib.cj_g2_step_wind.argtypes = [ptr, ptr, ptr, ct.POINTER(Output)]
    lib.cj_g2_sample_time.restype = ct.c_double
    lib.cj_g2_time.restype = ct.c_double
    lib.cj_g2_output_size.restype = ct.c_size_t
    assert lib.cj_g2_output_size() == ct.sizeof(Output)
    assert lib.cj_g2_initialize() == 0
    assert lib.cj_g2_initialize() == -1
    # 非法风输入不得推进时间或污染有效计算；仅检查宿主边界。
    assert lib.cj_g2_step_wind((ct.c_double * 4)(0, 0, 0, 0),
        (ct.c_double * 15)(100, *([0]*14)),
        (ct.c_double * 3)(float("nan"), 0, 0), ct.byref(Output())) == -2
    assert lib.cj_g2_time() == 0
    rows = []
    for row in inputs:
        y = Output()
        assert lib.cj_g2_step_wind((ct.c_double * 4)(*row[1:5]),
            (ct.c_double * 15)(*row[5:20]), (ct.c_double * 3)(*row[20:23]), ct.byref(y)) == 0
        result = flatten(y)
        sample_time = lib.cj_g2_sample_time()
        assert abs(sample_time-row[0]) < 1e-10
        assert abs(lib.cj_g2_time()-sample_time-.001) < 1e-10
        values = [sample_time, *result.values()]
        assert np.isfinite(values).all()
        rows.append(values)
    with output.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["time", *result.keys()])
        writer.writerows(rows)


def compare(label, actual, reference, columns):
    assert actual.shape == reference.shape == (2001, 76)
    np.testing.assert_allclose(actual[:, 0], reference[:, 0], rtol=0, atol=1e-10)
    metrics = []
    for i, name in enumerate(columns[1:], 1):
        absolute, relative, unit = tolerance(name)
        error = np.abs(actual[:, i]-reference[:, i])
        worst = int(np.argmax(error))
        allowed = absolute+relative*np.abs(reference[:, i])
        metrics.append({"signal": name, "max_abs_error": float(error[worst]),
                        "rmse": float(np.sqrt(np.mean(error**2))),
                        "worst_time_s": float(reference[worst, 0]),
                        "max_allowed_fraction": float(np.max(error/allowed)),
                        "abs_tolerance": absolute, "rel_tolerance": relative,
                        "unit": unit, "passed": bool(np.all(error <= allowed))})
    report = {"samples": 2001, "output_scalars": 75,
              "passed_signals": sum(m["passed"] for m in metrics),
              "all_passed": all(m["passed"] for m in metrics), "metrics": metrics}
    (RESULTS / f"{label}_comparison.json").write_text(json.dumps(report, ensure_ascii=False, indent=2)+"\n")
    with (RESULTS / f"{label}_by_signal.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(metrics[0]))
        writer.writeheader()
        writer.writerows(metrics)
    print(label, f"{report['passed_signals']}/75")
    for m in sorted(metrics, key=lambda x: x["max_allowed_fraction"], reverse=True)[:3]:
        print(" ", m["signal"], "max_abs", m["max_abs_error"], "fraction", m["max_allowed_fraction"])
    return report


def invariants(values, inputs, names):
    index = {n: i for i, n in enumerate(names)}
    vec = lambda prefix, n: values[:, [index[f"{prefix}[{i}]"] for i in range(1, n+1)]]
    c = vec("state.DCM_n2b", 9).reshape(-1, 3, 3).transpose(0, 2, 1)
    vb = values[:, [index[n] for n in ("state.u_b_mps", "state.v_b_mps", "state.w_b_mps")]]
    va = vb - np.einsum("nij,nj->ni", c, inputs[:, 20:23])
    navigation = values[:, [index[n] for n in ("state.x_n_dot", "state.y_n_dot", "state.z_n_dot")]]
    errors = {
        "relative_air_velocity_mps": float(np.max(np.abs(vec("state.WindB_vec", 3)-va))),
        "TAS_mps": float(np.max(np.abs(values[:, index["state.V_TAS_mps"]]-np.linalg.norm(va, axis=1)))),
        "true_navigation_velocity_mps": float(np.max(np.abs(navigation-np.einsum("nji,nj->ni", c, vb)))),
        "specific_force_mps2": float(np.max(np.abs(vec("state.Accb_mps2", 3)-
            np.einsum("nij,nj->ni", c, vec("state.gravity_vec", 3))-vec("force_moment.F_b_N", 3)/5))),
        "quaternion_norm": float(np.max(np.abs(np.linalg.norm(vec("state.q", 4), axis=1)-1)))}
    assert max(errors.values()) < 1e-9, errors
    return errors


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--worker", choices=["zero", "wind"])
    parser.add_argument("--library", type=Path, default=ROOT / "build_wind/libcj_g2_plant.so")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.worker:
        worker(args.worker, args.library, args.output)
        return
    RESULTS.mkdir(exist_ok=True, parents=True)
    config = configparser.ConfigParser()
    config.read(HANDOFF / "validation_status.ini")
    assert config["validation"]["status"] == "passed"
    assert normalized_source(ROOT / "wind_code/G2_CJ_Plant_Export_types.h") == \
           normalized_source(ROOT / "split_code/G2_CJ_Plant_Export_types.h")
    assert normalized_source(ROOT / "wind_code/G2_CJ_Plant_Export_data.c") == \
           normalized_source(ROOT / "split_code/G2_CJ_Plant_Export_data.c")
    reports = {}
    data = {}
    expected_columns = None
    for case in ("zero", "wind"):
        path = RESULTS / f"linux_{case}.csv"
        result = subprocess.run([sys.executable, __file__, "--worker", case,
            "--library", str(args.library), "--output", str(path)],
            capture_output=True, text=True, timeout=60)
        assert result.returncode == 0, result.stderr or result.stdout
        names, actual = read_csv(path)
        ref_names, reference = read_csv(HANDOFF / f"{case}_reference_baseline.csv")
        assert names == ref_names
        if expected_columns is None:
            expected_columns = names
        assert names == expected_columns
        _, inputs = read_csv(HANDOFF / INPUTS[case])
        reports[case] = compare(case, actual, reference, names)
        reports[case]["invariant_errors"] = invariants(actual, inputs, names)
        data[case] = actual
    # 不另存或运行零风模型；仅复用已固化数值基准核对当前模型的零风行为。
    old_names, old_reference = read_csv(ROOT / "results/matlab_reference/g2_reference_baseline.csv")
    assert old_names == expected_columns
    reports["zero_regression"] = compare("zero_regression", data["zero"], old_reference, expected_columns)
    index = {n: i for i, n in enumerate(expected_columns)}
    force = [index[f"force_moment.F_b_N[{i}]"] for i in range(1, 4)]
    force_delta = float(np.max(np.abs(data["wind"][:, force]-data["zero"][:, force])))
    assert force_delta > 1e-8
    transition_rows = []
    _, wind_reference = read_csv(HANDOFF / "wind_reference_baseline.csv")
    for row in (499, 500, 501, 999, 1000, 1001):
        for signal in ("state.V_TAS_mps", "state.WindB_vec[1]", "state.WindB_vec[2]", "force_moment.F_b_N[1]"):
            i = index[signal]
            transition_rows.append({"time_s": float(data["wind"][row, 0]), "signal": signal,
                "linux": float(data["wind"][row, i]), "matlab": float(wind_reference[row, i]),
                "abs_error": float(abs(data["wind"][row, i]-wind_reference[row, i]))})
    with (RESULTS / "wind_transition_samples.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(transition_rows[0]))
        writer.writeheader()
        writer.writerows(transition_rows)
    summary = {"model_version": "1.5", "cases": reports,
        "all_passed": all(r["all_passed"] for r in reports.values()),
        "max_zero_vs_wind_force_difference_N": force_delta,
        "first_wind_TAS_mps": float(data["wind"][0, index["state.V_TAS_mps"]]),
        "first_quaternion": data["wind"][0, [index[f"state.q[{i}]"] for i in range(1, 5)]].tolist(),
        "library_sha256": hashlib.sha256(args.library.read_bytes()).hexdigest(),
        "source_zip_sha256": "e7e9aa427ca68bd5e17c0c9addbd55539d40b2680d775c83f2e1e9e29559cba9",
        "snapshot_contract": "set motors/terrain/wind -> output -> copy Y/time -> update",
        "scope": "CJ 独立风接口；尚未接通 Gazebo 风设置到 CJ 的实时传递"}
    (RESULTS / "comparison.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2)+"\n")
    assert summary["all_passed"], "发现差异，检查报告；不自动放宽容差。"
    print("两组动态库/Normal 对照、零风回归及风阶跃时刻检查均通过。")
    print("有风合力最大变化", force_delta, "N；初始TAS", summary["first_wind_TAS_mps"], "m/s")


if __name__ == "__main__":
    main()
