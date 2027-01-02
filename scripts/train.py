"""Train one policy with PPO (Issue #42) and save its weights and learning log.

    uv run python scripts/train.py --form split --steps 1000000 --seed 0 --out runs/split-0

By default the policy adjusts the base controller with the servo model randomised (Issue #82,
docs/design/2026-11-27-learning-setup.md); --action gait trains the joint corrections of the base gait (#51).

One run uses one CPU thread; run several seeds or settings at once as separate processes to use a many-core PC.
"""

import argparse
import csv
import json
import sys
import time
from pathlib import Path

import torch

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from erg import ppo  # noqa: E402
from erg.servo import ServoParams  # noqa: E402


def main() -> None:
    p = argparse.ArgumentParser()
    p.add_argument("--form", choices=["split", "central", "snm"], default="split",
                   help="per-leg, whole-body, or per-leg models with a global model (#228)")
    p.add_argument("--action", choices=["base", "gait"], default="base")
    p.add_argument("--servo", choices=["none", "nominal", "random"], default=None,
                   help="servo model (default: random for --action base, none for gait)")
    p.add_argument("--servo-params", type=Path, default=None,
                   help="servo model file (JSON with params and optional spreads, Issue #219); default: ServoParams()")
    p.add_argument("--film", action="store_true",
                   help="the film's conditions (#260): its command range, stops inside episodes, the standing mode")
    p.add_argument("--yaw-integral", type=float, default=0.0,
                   help="the base controller's integral on the gyroscope's yaw rate, 1/s (#264, #266)")
    p.add_argument("--target-smooth", type=float, default=0.0,
                   help="weight of the penalty on the joint targets' second difference (#266)")
    p.add_argument("--links", choices=["none", "neighbours", "all"], default="neighbours")
    p.add_argument("--loss", type=float, default=0.0)
    p.add_argument("--lat-us", type=int, default=0)
    p.add_argument("--jitter-us", type=int, default=0)
    p.add_argument("--steps", type=int, default=1_000_000)
    p.add_argument("--n-envs", type=int, default=8)
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--out", type=Path, required=True)
    a = p.parse_args()
    servo_params = ServoParams.from_file(a.servo_params).to_dict() if a.servo_params else None
    cfg = ppo.Config(form=a.form, action=a.action, servo=a.servo, servo_params=servo_params, links=a.links, film=a.film,
                     loss=a.loss, lat_us=a.lat_us, jitter_us=a.jitter_us, n_envs=a.n_envs, seed=a.seed,
                     yaw_integral=a.yaw_integral, target_smooth=a.target_smooth)
    a.out.mkdir(parents=True, exist_ok=True)
    t = time.perf_counter()
    agent, timing = ppo.train(cfg, a.steps, progress=lambda e: print(json.dumps(e), flush=True))
    torch.save(agent.state_dict(), a.out / "agent.pt")
    with open(a.out / "log.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(cfg.log[0]))
        w.writeheader()
        w.writerows(cfg.log)
    info = {"config": {k: v for k, v in vars(cfg).items() if k != "log"}, "steps_asked": a.steps, "timing": timing,
            "wall_seconds": time.perf_counter() - t, "actor_parameters": ppo.n_params(agent.actor)}
    if a.form == "snm":  # parameters per device: a leg (control and summary models), and the global model
        info["summary_parameters"] = ppo.n_params(agent.summary)
        info["global_parameters"] = ppo.n_params(agent.glob)
    (a.out / "run.json").write_text(json.dumps(info, indent=2))
    print(json.dumps(info["timing"]))


if __name__ == "__main__":
    main()
