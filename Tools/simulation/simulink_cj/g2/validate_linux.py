#!/usr/bin/env python3
"""独立动态库接口验证；不修改生成代码，不把结果当作 Simulink 一致性结论。"""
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

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent))
from check_workspace import assert_workspace
assert_workspace()
RESULTS = ROOT / "_local/results"
TYPES = (ROOT / "wind_code/G2_CJ_Plant_Export_types.h").read_text()
BUS_TYPES = {}
for body, name in re.findall(r"typedef struct\s*\{(.*?)\}\s*(slBus\d+);", TYPES, re.S):
    fields = []
    for member, size in re.findall(r"real_T\s+(\w+)(?:\[(\d+)\])?\s*;", body):
        fields.append((member, ct.c_double * int(size) if size else ct.c_double))
    BUS_TYPES[name] = type(name, (ct.Structure,), {"_fields_": fields})


class Output(ct.Structure):
    _fields_ = [(name, BUS_TYPES[kind]) for name, kind in zip(
        ("state", "atmosphere", "force_moment", "rpm"),
        ("slBus1", "slBus2", "slBus3", "slBus4"))]


class Continuous(ct.Structure):
    _fields_ = [("q", ct.c_double * 4), ("pos", ct.c_double * 3),
                ("rate", ct.c_double * 3), ("vel", ct.c_double * 3),
                ("motor", ct.c_double * 8)]


def flatten(output):
    result = {}
    for root, _ in Output._fields_:
        bus = getattr(output, root)
        for field, kind in bus._fields_:
            value = getattr(bus, field)
            if issubclass(kind, ct.Array):
                for i, item in enumerate(value, 1):
                    result[f"{root}.{field}[{i}]"] = float(item)
            else:
                result[f"{root}.{field}"] = float(value)
    return result


class Plant:
    def __init__(self):
        self.lib = ct.CDLL(str(ROOT / "build_wind/libcj_g2_plant.so"))
        ptr = ct.POINTER(ct.c_double)
        self.lib.cj_g2_step.argtypes = [ptr, ptr, ct.POINTER(Output)]
        self.lib.cj_g2_seed_rigid_body.argtypes = [ptr, ptr, ptr, ptr]
        self.lib.cj_g2_continuous_state.argtypes = [ct.POINTER(Continuous)]
        self.lib.cj_g2_ground_force.argtypes = [ptr]
        self.lib.cj_g2_time.restype = ct.c_double
        self.lib.cj_g2_step_size.restype = ct.c_double
        self.lib.cj_g2_output_size.restype = ct.c_size_t
        assert self.lib.cj_g2_initialize() == 0
        assert self.lib.cj_g2_initialize() == -1, "禁止把 initialize 当成 reset"
        assert self.lib.cj_g2_time() == 0
        assert self.lib.cj_g2_step_size() == .001
        assert self.lib.cj_g2_output_size() == ct.sizeof(Output)

    def step(self, motors, terrain):
        result = Output()
        assert self.lib.cj_g2_step((ct.c_double * 4)(*motors),
                                 (ct.c_double * 15)(*terrain), ct.byref(result)) == 0
        x = Continuous()
        self.lib.cj_g2_continuous_state(ct.byref(x))
        ground = (ct.c_double * 6)()
        self.lib.cj_g2_ground_force(ground)
        return result, x, np.array(ground)

    def seed(self, q, pos, vel, rate):
        values = [(ct.c_double * len(x))(*x) for x in (q, pos, vel, rate)]
        assert self.lib.cj_g2_seed_rigid_body(*values) == 0


def rotation(q):
    w, x, y, z = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def euler_q(roll, pitch, yaw):
    cr, cp, cy = np.cos(np.array([roll, pitch, yaw])/2)
    sr, sp, sy = np.sin(np.array([roll, pitch, yaw])/2)
    return [cr*cp*cy+sr*sp*sy, sr*cp*cy-cr*sp*sy,
            cr*sp*cy+sr*cp*sy, cr*cp*sy-sr*sp*cy]


def invariant_errors(y):
    s = y.state
    c = np.array(s.DCM_n2b).reshape(3, 3, order="F")
    q = np.array(s.q)
    vb = np.array([s.u_b_mps, s.v_b_mps, s.w_b_mps])
    vn = np.array([s.x_n_dot, s.y_n_dot, s.z_n_dot])
    specific_force = np.array(s.Accb_mps2) - c @ np.array(s.gravity_vec)
    return {"q_norm": abs(np.linalg.norm(q)-1),
            "q_dcm": float(np.max(np.abs(rotation(q)-c.T))),
            "dcm_orthogonal": float(np.max(np.abs(c @ c.T-np.eye(3)))),
            "body_navigation_velocity": float(np.max(np.abs(c.T @ vb-vn))),
            "specific_force_identity": float(np.max(np.abs(
                specific_force-np.array(y.force_moment.F_b_N)/5)))}


def reference_inputs():
    time = np.arange(2001, dtype=float)/1000
    values = np.zeros((2001, 19))
    values[:, 4] = 100
    for i, t in enumerate(time):
        if .2 <= t < .8:
            values[i, :4] = .291610
        elif .8 <= t < 1:
            values[i, :4] = np.array([.291610]*4)+[.02, -.02, .01, -.01]
        elif 1 <= t < 1.2:
            values[i, :4] = np.array([.291610]*4)+[-.02, .02, -.01, .01]
        elif 1.2 <= t < 1.6:
            values[i, :4] = .2409
        elif 1.6 <= t < 1.8:
            values[i, :4] = .291610
    return time, values


def worker(case):
    plant = Plant()
    invariant = {k: 0.0 for k in invariant_errors(Output())}
    max_stage_gap = {"position_m": 0., "velocity_mps": 0., "rate_rps": 0., "quaternion": 0.}
    ground_max = 0.
    trace = []
    terrain = np.zeros(15)
    terrain[0] = 100
    if case in ("reference", "different"):
        time, values = reference_inputs()
        # 本版本只能观察 step 返回的混合速率输出；记录实际模型时间。
        steps = [(values[i, :4] * (0.8 if case == "different" else 1),
                  values[i, 4:]) for i in range(2000)]
    elif case == "buffer_wrap":
        terrain[0] = 10000
        steps = [(np.zeros(4), terrain)] * 10000
    elif case == "motor_zero":
        steps = [(np.zeros(4), terrain)] * 550
    elif case.startswith("motor"):
        index = int(case[-1])-1
        steps = []
        for i in range(550):
            motors = np.zeros(4)
            if i >= 20:
                motors[index] = .291610
            steps.append((motors, terrain))
    elif case in ("yaw90", "tilted"):
        plant.step(np.zeros(4), terrain)
        q = euler_q(0, 0, np.pi/2) if case == "yaw90" else euler_q(.2, -.3, .4)
        plant.seed(q, [1, 2, -3], [4, -2, .5], [0, 0, 0] if case == "yaw90" else [.1, -.2, .3])
        steps = [(np.zeros(4), terrain)] * 1
    elif case == "ground":
        terrain[0] = 0
        steps = [(np.zeros(4), terrain)] * 1
    elif case == "freefall":
        steps = [(np.zeros(4), terrain)] * 1
    else:
        raise ValueError(case)
    for motors, terrain_value in steps:
        y, x, ground = plant.step(motors, terrain_value)
        flat = flatten(y)
        assert np.all(np.isfinite(list(flat.values()))), f"{case}: 非有限输出"
        for key, value in invariant_errors(y).items():
            invariant[key] = max(invariant[key], value)
        q_final = np.array(x.q)/np.linalg.norm(x.q)
        # q 与 -q 表示同一姿态，差值必须先对齐符号。
        if np.dot(q_final, np.array(y.state.q)) < 0:
            q_final = -q_final
        for key, a, b in [
            ("position_m", [y.state.x_n_m, y.state.y_n_m, y.state.z_n_m], x.pos),
            ("velocity_mps", [y.state.u_b_mps, y.state.v_b_mps, y.state.w_b_mps], x.vel),
            ("rate_rps", [y.state.p_b_rps, y.state.q_b_rps, y.state.r_b_rps], x.rate),
            ("quaternion", y.state.q, q_final)]:
            max_stage_gap[key] = max(max_stage_gap[key], float(np.max(np.abs(np.array(a)-b))))
        ground_max = max(ground_max, float(np.max(np.abs(ground))))
        trace.append([plant.lib.cj_g2_time(), *flat.values()])
    assert max(invariant.values()) < 2e-9, invariant
    if case != "ground":
        assert ground_max == 0, "空中接口测试被地面反力干扰"
    out = {"case": case, "steps": len(steps), "time_s": plant.lib.cj_g2_time(),
           "max_invariant_errors": invariant, "max_major_minor_state_gap": max_stage_gap,
           "ground_force_max": ground_max,
           "last": flatten(y),
           "trace_sha256": hashlib.sha256(np.asarray(trace, dtype="<f8").tobytes()).hexdigest()}
    if case in ("reference", "different", "motor_zero") or case.startswith("motor"):
        path = RESULTS / f"linux_{case}_raw.csv"
        with path.open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["time", *flat.keys()])
            writer.writerows(trace)
    return out


def run_child(case):
    p = subprocess.run([sys.executable, __file__, "--case", case],
                       capture_output=True, text=True, timeout=60)
    if p.returncode:
        raise RuntimeError(p.stderr or p.stdout)
    return json.loads(p.stdout)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--case")
    args = parser.parse_args()
    RESULTS.mkdir(exist_ok=True, parents=True)
    if args.case:
        print(json.dumps(worker(args.case)))
        return
    cases = ["reference", "different", "buffer_wrap", "motor_zero",
             "motor1", "motor2", "motor3", "motor4", "yaw90", "tilted", "ground", "freefall"]
    report = {case: run_child(case) for case in cases}
    processes = {case: subprocess.Popen([sys.executable, __file__, "--case", case],
                  stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
                 for case in ("reference", "different")}
    parallel = {}
    for case, process in processes.items():
        stdout, stderr = process.communicate(timeout=60)
        assert process.returncode == 0, stderr
        parallel[case] = json.loads(stdout)
        assert parallel[case]["trace_sha256"] == report[case]["trace_sha256"]
    assert report["reference"]["trace_sha256"] != report["different"]["trace_sha256"]
    signs = [(-1, 1, 1), (-1, -1, -1), (1, -1, 1), (1, 1, -1)]
    motor_mapping = []
    for index in range(1, 5):
        path = RESULTS / f"linux_motor{index}_raw.csv"
        with path.open() as f:
            reader = csv.DictReader(f)
            rows = list(reader)
        # 在对应转速首次超过 2000 RPM 时检查力矩方向，避免长时间单电机运动。
        tick = next(i for i, row in enumerate(rows) if float(row[f"rpm.RPM{index}"]) > 2000)
        with (RESULTS / "linux_motor_zero_raw.csv").open() as f:
            zero = list(csv.DictReader(f))[tick]
        delta_f = [float(rows[tick][f"force_moment.F_b_N[{j}]"])-
                   float(zero[f"force_moment.F_b_N[{j}]"]) for j in range(1, 4)]
        delta_m = [float(rows[tick][f"force_moment.M_b_Nm[{j}]"])-
                   float(zero[f"force_moment.M_b_Nm[{j}]"]) for j in range(1, 4)]
        assert delta_f[2] < 0
        assert tuple(int(np.sign(v)) for v in delta_m) == signs[index-1], delta_m
        assert all(float(rows[tick][f"rpm.RPM{j}"]) == 0 for j in range(1, 5) if j != index)
        motor_mapping.append({"cj_motor": index, "sample_time": float(rows[tick]["time"]),
                              "delta_force_N": delta_f, "delta_moment_Nm": delta_m})
    s = report["ground"]["last"]
    assert np.max(np.abs([s[f"state.Accb_mps2[{i}]"] for i in range(1, 4)])) < 1e-8
    assert s["force_moment.F_b_N[3]"]/5 < -9.7
    f = report["freefall"]["last"]
    assert np.max(np.abs([f[f"force_moment.F_b_N[{i}]"]/5 for i in range(1, 4)])) < 1e-5
    # 验证 NED 北/东到 ENU 的轴向，以及 FRD→FLU 后的机头方向。
    swap = np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1]])
    body = np.diag([1, -1, -1])
    heading_checks = []
    for case, expected in (("ground", np.pi/2), ("yaw90", 0)):
        data = report[case]["last"]
        c = np.array([data[f"state.DCM_n2b[{i}]"] for i in range(1, 10)]).reshape(3, 3, order="F")
        rot = swap @ c.T @ body
        yaw = float(np.arctan2(rot[1, 0], rot[0, 0]))
        assert abs(yaw-expected) < 1e-5
        heading_checks.append({"case": case, "gazebo_yaw_rad": yaw})
    report["motor_mapping_checks"] = motor_mapping
    report["coordinate_heading_checks"] = heading_checks
    report["process_isolation"] = "两种输入各自的串行与并发输出逐字节一致，且不同输入产生不同结果"
    report["status"] = "Linux 独立接口诊断通过；不能替代 Gazebo 与 PX4 UDP 场景联调"
    target = RESULTS / "linux_validation.json"
    target.write_text(json.dumps(report, ensure_ascii=False, indent=2)+"\n")
    time, values = reference_inputs()
    folder = RESULTS / "inputs"
    folder.mkdir(exist_ok=True, parents=True)
    with (folder / "g2_reference_input.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["time", *[f"motor{i}" for i in range(1, 5)],
                         *[f"terrain{i}" for i in range(1, 16)]])
        writer.writerows(np.column_stack((time, values)))
    print(report["status"])
    print(target)


if __name__ == "__main__":
    main()
