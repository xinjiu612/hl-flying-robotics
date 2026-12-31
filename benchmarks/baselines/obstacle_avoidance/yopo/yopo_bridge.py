"""Binary policy adapter. Run from sim_runner --policy external.

One request is 24 LE float64 values (step, t, limits v/a/r, position, velocity,
acceleration, xyzw, body rates, goal), then 90*160 LE float32 optical metres.
Respond with 12 LE float64 values (position, velocity, acceleration, yaw,
yaw rate, GPU forward ms). Step zero resets the rollout.
"""
import os
import sys
from pathlib import Path
import struct
import argparse

# Upstream modules print lattice diagnostics. Keep them off the protocol fd.
output = os.fdopen(os.dup(1), "wb", buffering=0)
os.dup2(2, 1)
sys.dont_write_bytecode = True
ROOT = Path(__file__).resolve().parents[3] / "third_party/YOPO/YOPO"
sys.path.insert(0, str(ROOT))
import numpy as np
import torch
from scipy.spatial.transform import Rotation
from config.config import cfg
from policy.yopo_network import YopoNetwork
from policy.state_transform import StateTransform
from policy.primitive import LatticePrimitive
from policy.poly_solver import Poly5Solver, calculate_yaw

ROWS = np.arange(96) * 90 // 96


def preprocess(frame):
    # cv2.INTER_NEAREST, then the uint8 round trip of cv2.inpaint.
    # Free sphere at every invocation guarantees an empty inpaint mask.
    d = frame[ROWS]
    if not np.isfinite(d).all() or d.min() < .04:
        raise ValueError("Invalid simulator depth before policy invocation")
    d = np.minimum(d, 20.) / 20.
    return ((d*255).astype(np.uint8).astype(np.float32)/255.)[None, None]


class Planner:
    def __init__(self, reference):
        if not torch.cuda.is_available():
            raise RuntimeError("This official run requires CUDA")
        cfg["train"] = False
        self.reference = reference
        self.transforms = {}
        self.select_speed(6.)
        weights = Path(__file__).resolve().parents[3] / "assets/yopo/epoch50.pth"
        self.model = YopoNetwork()
        self.model.load_state_dict(torch.load(weights, weights_only=True, map_location="cpu"))
        self.model.cuda().eval()
        self.begin, self.end = [torch.cuda.Event(enable_timing=True) for _ in range(2)]
        depth = torch.zeros(1, 1, 96, 160, device="cuda")
        obs = torch.zeros(1, 9, 3, 5, device="cuda")
        for _ in range(12):
            self.model(depth, obs)
        torch.cuda.synchronize()
        print(torch.cuda.get_device_name(), torch.__version__, "plan_from_reference", reference,
              file=sys.stderr)

    def select_speed(self, v):
        # Use upstream velocity ratio (also sets acceleration and segment time).
        cfg["velocity"] = float(v)
        if v not in self.transforms:
            LatticePrimitive._instance = None
            self.transforms[v] = StateTransform()
        self.tf = self.transforms[v]
        self.lattice = self.tf.lattice_primitive
        LatticePrimitive._instance = self.lattice

    def step(self, h, frame):
        pos, vel, goal = h[5:8], h[8:11], h[21:24]
        R = Rotation.from_quat(h[14:18]).as_matrix()
        if h[0] == 0:
            self.select_speed(h[2])
            self.p, self.v, self.a = pos, vel, np.zeros(3)
            self.yaw = np.arctan2(R[1,0], R[0,0])
            g = R.T @ (goal-pos)
            if abs(g[1]) > 1e-7 or g[0] <= 0:
                raise AssertionError("Initial forward axis not aligned with target")
        p, v = (self.p, self.v) if self.reference else (pos, vel)
        depth = torch.from_numpy(preprocess(frame)).cuda(non_blocking=True)
        state = np.concatenate((R.T@v, R.T@self.a, R.T@(goal-self.p))).astype(np.float32)
        inputs = self.tf.prepare_input_cpu(self.tf.normalize_obs_cpu(state[None]))
        obs = torch.from_numpy(inputs).cuda(non_blocking=True)
        self.begin.record()
        pred, scores = self.model(depth, obs)
        self.end.record()
        pred, scores = pred.cpu().numpy(), scores.cpu().numpy()
        ms = self.begin.elapsed_time(self.end)
        n = self.lattice.traj_num
        idx = int(scores.argmin())
        endpoint = self.tf.pred_to_endstate_cpu(pred.reshape(9,n).T[idx:idx+1], n-1-idx)
        end = R @ endpoint.reshape(3,3).T
        dt = .02
        polys = [Poly5Solver(p[i], v[i], self.a[i], p[i]+end[i,0], end[i,1],
                             end[i,2], self.lattice.segment_time) for i in range(3)]
        self.p = np.array([poly.get_position(dt) for poly in polys])
        self.v = np.array([poly.get_velocity(dt) for poly in polys])
        self.a = np.array([poly.get_acceleration(dt) for poly in polys])
        self.yaw, rate = calculate_yaw(self.v, goal-self.p, self.yaw, dt)
        return struct.pack("<12d", *self.p, *self.v, *self.a, self.yaw, rate, ms)


@torch.inference_mode()
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--plan-from-reference", action=argparse.BooleanOptionalAction, default=True)
    args = parser.parse_args()
    torch.set_num_threads(1)
    torch.backends.cudnn.benchmark = False
    torch.backends.cudnn.deterministic = True
    torch.manual_seed(0)
    model = Planner(args.plan_from_reference)
    while True:
        data = sys.stdin.buffer.read(192 + 57600)
        if not data:
            break
        header = np.frombuffer(data, "<f8", 24)
        frame = np.frombuffer(data, "<f4", offset=192).reshape(90,160)
        output.write(model.step(header, frame))


if __name__ == "__main__":
    main()
