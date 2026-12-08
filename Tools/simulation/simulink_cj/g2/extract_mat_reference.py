#!/usr/bin/env python3
"""只读提取本次 R2025b v7.3 MAT 中的 Dataset 数值记录。

不执行 MATLAB 对象代码；逐条核对记录尺寸、时间、字段以及已知输入。
仅支持本次文件使用的 double / signal stream v1 / 压缩等距时间表示。
"""
import argparse
import csv
import ctypes as ct
import hashlib
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent))
from check_workspace import assert_workspace
assert_workspace()
import h5py
import numpy as np
from validate_linux import Output


def text(node):
    assert node.attrs.get("MATLAB_class") == b"char", node.name
    if node.attrs.get("MATLAB_empty", 0):
        return ""
    return "".join(chr(int(x)) for x in node[()].flat)


def scalar(node):
    assert not node.attrs.get("MATLAB_empty", 0), node.name
    value = node[()].reshape(-1)
    assert value.size == 1, node.name
    return float(value[0])


def stream(file, index, width):
    assert index == int(index)
    group = file[f"#sigstream#/{int(index)}"]
    assert scalar(group["#version#"]) == 1
    n = int(scalar(group["#length#"]))
    assert scalar(group["#sampleSize#"]) == width * 8
    data = group["#data#"][()].tobytes()
    assert len(data) == n * width * 8
    values = np.frombuffer(data, dtype="<f8").reshape(n, width)
    assert np.isfinite(values).all()
    return values


def leaf(file, group, width):
    assert text(group["SignalAttributes/ClassName"]) == "double"
    dimension = group["SignalAttributes/Dimension"][()].reshape(-1)
    assert int(np.prod(dimension)) == width, group.name
    values = stream(file, scalar(group["DataR2"]), width)
    if not group["CompressedTime"].attrs.get("MATLAB_empty", 0):
        compressed = group["CompressedTime"][()].reshape(-1)
        assert compressed.size == 3 and compressed[2] == len(values)
        time = compressed[0] + compressed[1] * np.arange(len(values))
    elif not group["Time"].attrs.get("MATLAB_empty", 0):
        time = group["Time"][()].reshape(-1)
    else:
        time = stream(file, scalar(group["TimeR2"]), 1).reshape(-1)
    assert len(time) == len(values) and np.isfinite(time).all()
    assert np.all(np.diff(time) > 0)
    return time, values


def extract(source, destination):
    expected_input = np.loadtxt(ROOT / "matlab/g2_reference_input.csv", delimiter=",", skiprows=1)
    expected_time = expected_input[:, 0]
    columns = ["time"]
    data_columns = [expected_time[:, None]]
    metadata = []
    with h5py.File(source) as file:
        assert scalar(file["#sigstream#/#version#"]) == 1
        all_groups = []
        file["#refs#"].visititems(lambda name, obj: all_groups.append(obj)
                                if isinstance(obj, h5py.Group) else None)
        model_groups = [g for g in all_groups if all(k in g for k in
                        ("ModelName", "ModelVersion", "SimulationMode", "StartTime", "StopTime"))]
        assert len(model_groups) == 1
        model_info = {k: text(model_groups[0][k]) for k in
                      ("ModelName", "ModelVersion", "SimulationMode")}
        model_info.update({k: scalar(model_groups[0][k]) for k in ("StartTime", "StopTime")})
        assert model_info["ModelName"] == "G2_CJ_Plant_Export"
        assert model_info["SimulationMode"] == "normal"
        assert model_info["StartTime"] == 0 and model_info["StopTime"] == 2
        tout = [g["g2_tout"][()].reshape(-1) for g in all_groups if "g2_tout" in g]
        assert len(tout) == 1
        np.testing.assert_allclose(tout[0], expected_time, rtol=0, atol=1e-10)
        # 对照保存的实际输入，不能仅因文件名相同便假定输入一致。
        for i, name in enumerate(("motor1", "motor2", "motor3", "motor4", "terrain")):
            candidates = [g for g in all_groups if "LeafMarker" in g and "DataR2" in g
                          and "Name" in g and text(g["Name"]) == name]
            assert len(candidates) == 1, name
            width = 15 if name == "terrain" else 1
            time, values = leaf(file, candidates[0], width)
            np.testing.assert_allclose(time, expected_time, rtol=0, atol=1e-10)
            target = expected_input[:, 5:20] if name == "terrain" else expected_input[:, i+1:i+2]
            np.testing.assert_array_equal(values, target)
        for root_name, bus_type in Output._fields_:
            field_names = {name for name, _ in bus_type._fields_}
            candidates = [g["Values"] for g in all_groups if "Values" in g
                          and isinstance(g["Values"], h5py.Group)
                          and set(g["Values"]) == field_names]
            assert len(candidates) == 1, root_name
            group = candidates[0]
            for field, kind in bus_type._fields_:
                width = kind._length_ if issubclass(kind, ct.Array) else 1
                time, values = leaf(file, group[field], width)
                mapping = "identity"
                if root_name == "rpm" and len(time) == 201:
                    np.testing.assert_allclose(time, np.arange(201)/100, rtol=0, atol=1e-10)
                    assert text(group[field]["InterpMethod"]) == "zoh"
                    values = values[np.arange(2001)//10]
                    mapping = "native_100Hz_zero_order_hold"
                else:
                    np.testing.assert_allclose(time, expected_time, rtol=0, atol=1e-10)
                assert values.shape == (2001, width)
                columns.extend([f"{root_name}.{field}"] if width == 1 else
                               [f"{root_name}.{field}[{i}]" for i in range(1, width+1)])
                data_columns.append(values)
                metadata.append({"signal": f"{root_name}.{field}", "width": width,
                                 "native_samples": len(time), "mapping": mapping,
                                 "hdf5_path": group[field].name})
    output = np.column_stack(data_columns)
    assert output.shape == (2001, 76) and np.isfinite(output).all()
    names = {name: i for i, name in enumerate(columns)}
    for i, field in enumerate(("u_b_mps", "v_b_mps", "w_b_mps"), 1):
        np.testing.assert_array_equal(output[:, names[f"state.WindB_vec[{i}]"]],
                                      output[:, names[f"state.{field}"]])
    destination.mkdir(exist_ok=True, parents=True)
    csv_path = destination / "g2_reference_baseline.csv"
    with csv_path.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(columns)
        writer.writerows(output)
    info = {"source_mat": str(source), "source_sha256": hashlib.sha256(source.read_bytes()).hexdigest(),
            "model_info": model_info,
            "samples": 2001, "output_scalars": 75, "all_values_finite": True,
            "saved_inputs_match_reference_csv_exactly": True,
            "matrix_order": "column_major_per_sample",
            "scope": "仅恢复 Simulink 基准；尚未与分离 output/update 的新生成代码比较",
            "signals": metadata}
    (destination / "mat_extraction.json").write_text(json.dumps(info, ensure_ascii=False, indent=2)+"\n")
    print(f"已恢复 {output.shape[0]} 个时间点、{output.shape[1]-1} 个输出标量：{csv_path}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("source", type=Path)
    parser.add_argument("--output", type=Path, default=ROOT / "_local/results/matlab_reference")
    args = parser.parse_args()
    extract(args.source, args.output)
