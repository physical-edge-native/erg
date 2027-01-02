"""Evaluate a trained policy of erg.walk.train on fixed commands with the mean action (no exploration noise).

    uv run python -m erg.walk.evaluate runs/central-0/last.pt --out eval.json

Copied from gauss (gauss/evaluate.py at bf0c83b) for erg's robot. For each command the robot starts from standing and
runs for --seconds; after a fall the episode restarts with the same command and the fall is counted, with its cause
(a body other than a shank on the floor, or the tilt limit). Reported per command and overall: velocity-tracking
error after the first second of each episode, falls, and for the gait diagram the feet's contacts (one character per
control step and leg, in the order of erg.walk.env.LEGS).
"""
from __future__ import annotations

import argparse
import json

import numpy as np
import torch

from .env import LEGS, WalkEnv
from .train import make_model

# (forward m/s, sideways m/s, turning rad/s): gauss's eight commands scaled to erg's command ranges.
COMMANDS = [(0.0, 0.0, 0.0), (0.069, 0.0, 0.0), (0.115, 0.0, 0.0), (0.184, 0.0, 0.0), (0.23, 0.0, 0.0),
            (-0.092, 0.0, 0.0), (0.0, 0.12, 0.0), (0.0, 0.0, 0.8)]
SETTLE_S = 1.0  # the tracking error is measured after this much time in each episode
GAIT_COMMAND = 2  # the command whose foot contacts are kept for the gait diagram
GAIT_STEPS = (100, 200)  # control steps 2 s to 4 s


def evaluate(path: str, seconds: float = 10.0, seed: int = 123) -> dict:
    s = torch.load(path, weights_only=False)
    torch.set_num_threads(1)
    hp, ec = s["hp"], s["env_config"]
    env = WalkEnv(seed, 0, config={**ec, "episode_s": seconds + 1.0, "command_resample_s": 1e9})
    ac = make_model(hp, ec, env.obs_dim, env.act_dim, env.critic_dim)
    ac.load_state_dict(s["model"])
    settle = int(round(SETTLE_S / env.dt))
    rows = []
    for k, cmd in enumerate(COMMANDS):
        command = np.array(cmd, float)
        env.reset()
        env.command = command.copy()
        obs = env.observe()
        lin, yaw, vel, contacts = [], [], [], []
        falls = {"tilt": 0, "body_on_floor": 0}
        for _ in range(int(round(seconds / env.dt))):
            with torch.no_grad():
                o = torch.from_numpy(obs).float().unsqueeze(0)
                a = ac.to_env(ac.mean(o))[0].numpy().astype(np.float64)
            obs, _, done, info = env.step(a)
            if done:
                if info["fell"]:  # the env has been reset; the cause is read from the step's own check
                    falls["tilt" if info["fell_tilt"] else "body_on_floor"] += 1
                env.command = command.copy()  # the reset drew a new command; keep ours
                obs = env.observe()
                continue
            contacts.append("".join("#" if c else "." for c in env.contact[env.leg_foot]))
            if env.t > settle:
                lin.append(info["lin_err"])
                yaw.append(info["yaw_err"])
                vb = env._rot().T @ env.d.qvel[0:3]
                vel.append((vb[0], vb[1], env.d.qvel[5]))
        v = np.mean(vel, axis=0) if vel else np.full(3, np.nan)
        row = {"command": list(cmd), "measured": [round(float(x), 3) for x in v],
               "lin_vel_err": round(float(np.mean(lin)), 4) if lin else None,
               "yaw_rate_err": round(float(np.mean(yaw)), 4) if yaw else None, "falls": falls}
        if k == GAIT_COMMAND:
            row["contacts"] = {leg: "".join(c[i] for c in contacts[GAIT_STEPS[0]:GAIT_STEPS[1]])
                               for i, leg in enumerate(LEGS)}
        rows.append(row)
    lin_all = [r["lin_vel_err"] for r in rows if r["lin_vel_err"] is not None]
    yaw_all = [r["yaw_rate_err"] for r in rows if r["yaw_rate_err"] is not None]
    return {"seed": seed, "update": s["update"], "env_steps": s["env_steps"], "seconds_per_command": seconds,
            "lin_vel_err": round(float(np.mean(lin_all)), 4) if lin_all else None,
            "yaw_rate_err": round(float(np.mean(yaw_all)), 4) if yaw_all else None,
            "falls": sum(sum(r["falls"].values()) for r in rows), "commands": rows}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("checkpoint")
    ap.add_argument("--seconds", type=float, default=10.0)
    ap.add_argument("--seed", type=int, default=123)
    ap.add_argument("--out")
    args = ap.parse_args(argv)
    res = evaluate(args.checkpoint, args.seconds, args.seed)
    print(f"update {res['update']}, {res['env_steps']} env steps: linear error {res['lin_vel_err']} m/s, "
          f"yaw-rate error {res['yaw_rate_err']} rad/s, falls {res['falls']}")
    if args.out:
        with open(args.out, "w") as f:
            json.dump(res, f, indent=1)


if __name__ == "__main__":
    main()
