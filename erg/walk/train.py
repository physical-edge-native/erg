"""PPO on CPUs for the walking task of erg.walk.env, for the whole-body form, the per-leg form as gauss ran it, and
the per-leg forms of the ablations (Issue #226, docs/design/2027-01-01-per-leg-ablations.md).

    uv run python -m erg.walk.train --out runs/central-0 --seed 0 --steps 20000000
    uv run python -m erg.walk.train --out runs/split-0 --form split --hidden 32,32 --seed 0 --steps 20000000
    uv run python -m erg.walk.train --out runs/split-0 --resume ...      # continue from runs/split-0/last.pt

Copied from gauss (gauss/train.py at bf0c83b, MIT OR Apache-2.0; it follows rsl_rl's PPO: clipped objective, clipped
value loss, GAE, adaptive learning rate from the KL, bootstrapping on time-outs) and reduced to erg's robot. With the
default settings the algorithm, the networks and the random draws are gauss's. Both forms use the same algorithm and,
by default, the same critic on the whole-body observation, used only in training.

Added for the ablations, each off by default:

--leg-sees whole     every leg's actor also gets the whole-body observation (check-list item 28)
--critic-sees own    the critic is one network on a leg's observation, averaged over the legs (item 29, reversed)
--links all          a message slot for the diagonal leg (item 30)
--comm net           the messages are computed inside the actor instead of being sampled actions, so that the
                     gradient of a leg's output reaches the sender's weights (items 14 and 30); see PerLegNet
--rounds K           with --comm net: K exchanges per control step (item 30)
--global-model       with --comm net: a global model that gets a summary from each leg and returns a correction to
                     each leg (item 30; required for a Structure-Native Model)

Writes <out>/config.json and one JSON line per update to <out>/log.jsonl (environment steps, time, losses, the
reward terms, episode length, falls). Identical results need the same seed, --threads, torch version and kind of CPU.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import subprocess
import time

import numpy as np
import torch
import torch.nn as nn

from .env import (CONFIG, LEG_ACT, LEG_JOINTS, MSG_LEARNED, MSG_SIZE, N_LEGS, OWN_OBS, REWARD_WEIGHTS, ROBOT_CONFIG,
                  leg_obs_size, sources)
from .vecenv import VecEnv

PPO = {
    "num_envs": 512,
    "num_workers": 4,
    "steps_per_env": 24,
    "hidden": [256, 128, 64],  # the whole-body actor's hidden layers (default of --hidden for --form central)
    "split_hidden": [64, 64],  # one leg's actor (default of --hidden for --form split)
    "critic_hidden": [256, 128, 64],  # the same critic for both forms
    "activation": "elu",
    "init_noise_std": 1.0,
    "msg_init_noise_std": 0.1,  # sampled message values: small noise, and left out of the entropy bonus
    "msg_in_entropy": False,
    "gamma": 0.99,
    "lam": 0.95,
    "epochs": 5,
    "minibatches": 4,
    "clip": 0.2,
    "value_coef": 1.0,
    "entropy_coef": 0.01,
    "lr": 1e-3,
    "schedule": "adaptive",
    "desired_kl": 0.01,
    "max_grad_norm": 1.0,
    "checkpoint_every": 50,
}
GLOBAL = {"summary": 4, "correction": 4, "hidden": 32}  # the global model of --global-model


def mlp(sizes, out):
    layers, n = [], sizes[0]
    for h in sizes[1:]:
        layers += [nn.Linear(n, h), nn.ELU()]
        n = h
    layers.append(nn.Linear(n, out))
    return nn.Sequential(*layers)


def n_params(module) -> int:
    return sum(p.numel() for p in module.parameters())


class ActorCritic(nn.Module):
    """Whole-body form: the actor and the critic both see the whole-body observation."""

    def __init__(self, obs_dim, act_dim, hidden, init_std, critic_hidden):
        super().__init__()
        self.actor = mlp([obs_dim] + hidden, act_dim)
        self.critic = mlp([obs_dim] + critic_hidden, 1)
        self.log_std = nn.Parameter(torch.full((act_dim,), float(np.log(init_std))))
        self.env_act = act_dim

    def mean(self, obs):
        return self.actor(obs)

    def dist(self, obs):
        return torch.distributions.Normal(self.mean(obs), self.log_std.exp().expand(obs.shape[0], -1))

    def value(self, obs):
        return self.critic(obs).squeeze(-1)

    def to_env(self, a):
        return a

    def entropy_dims(self):
        return slice(None)

    def sizes(self) -> dict:
        return {"devices": 1, "per_leg_params": None, "global_params": None, "robot_distinct_params": n_params(self.actor)}


class _Split(nn.Module):
    """What the per-leg forms share: where the legs' observations are, and the critic."""

    def _init_critic(self, critic_dim, leg_obs, critic_hidden, critic_sees):
        self.critic_dim, self.leg_obs, self.critic_sees = critic_dim, leg_obs, critic_sees
        self.critic = mlp([critic_dim if critic_sees == "whole" else leg_obs] + critic_hidden, 1)

    def legs(self, obs):
        """(batch, 4, leg_obs): every leg's observation."""
        return obs[:, self.critic_dim:].reshape(obs.shape[0], N_LEGS, self.leg_obs)

    def value(self, obs):
        if self.critic_sees == "whole":
            return self.critic(obs[:, :self.critic_dim]).squeeze(-1)
        return self.critic(self.legs(obs)).squeeze(-1).mean(-1)  # a leg's view only, averaged over the legs

    def dist(self, obs):
        return torch.distributions.Normal(self.mean(obs), self.log_std.exp().repeat(N_LEGS).expand(obs.shape[0], -1))


class SplitActorCritic(_Split):
    """Per-leg form as gauss ran it: one actor shared by the four legs, applied to each leg's observation; a leg's
    action is 3 joint targets and MSG_LEARNED message values, all sampled."""

    def __init__(self, critic_dim, leg_obs, hidden, init_std, critic_hidden, msg_init_std, critic_sees="whole",
                 learned_messages=True):
        super().__init__()
        self._init_critic(critic_dim, leg_obs, critic_hidden, critic_sees)
        # learned_messages False (--comm contact, a diagnostic of #226): a leg sends its foot contact only; the
        # learned message values are not computed, not sampled and read as zeros by the receivers.
        self.out = LEG_ACT if learned_messages else LEG_JOINTS
        self.actor = mlp([leg_obs] + hidden, self.out)
        log_std = torch.full((self.out,), float(np.log(init_std)))
        log_std[LEG_JOINTS:] = float(np.log(msg_init_std))
        self.log_std = nn.Parameter(log_std)
        self.env_act = N_LEGS * LEG_ACT

    def mean(self, obs):
        return self.actor(self.legs(obs)).reshape(obs.shape[0], N_LEGS * self.out)

    def to_env(self, a):
        if self.out == LEG_ACT:
            return a
        out = torch.zeros(a.shape[0], N_LEGS, LEG_ACT)
        out[..., :LEG_JOINTS] = a.reshape(a.shape[0], N_LEGS, LEG_JOINTS)
        return out.reshape(a.shape[0], -1)

    def entropy_dims(self):  # joint targets only
        return torch.arange(N_LEGS * self.out).reshape(N_LEGS, self.out)[:, :LEG_JOINTS].reshape(-1)

    def sizes(self) -> dict:
        return {"devices": N_LEGS, "per_leg_params": n_params(self.actor), "global_params": None,
                "robot_distinct_params": n_params(self.actor)}


class PerLegNet(_Split):
    """Per-leg form with the messages inside the network (--comm net). One set of weights for the four legs:

        h_i = ELU(enc(own_i))                           own_i: the leg's own 26 values of this control step
        round 1:  the leg receives from every linked leg j the message msg(ELU(enc(prev_j))), computed by j from its
                  own values of the control step before (one step of delay, as for the sampled messages), and, with
                  the global model, its correction c_i;  h_i = ELU(upd([h_i, messages, c_i]))
        rounds 2..K:  the legs exchange msg(h_j) of the round before within the control step;
                  h_i = ELU(upd([h_i, messages, c_i]))
        joint targets of leg i = head(h_i)

    A message has MSG_SIZE values (as many as a sampled message). Every module runs on the leg's own device; what
    crosses between devices are the messages, and with the global model the summaries and the corrections.

    Global model (--global-model): each leg sends a summary s_i = summary(ELU(enc(prev_i))) (GLOBAL["summary"]
    values, from the step before); the global model, on its own device, returns (c_1..c_4) = G([s_1..s_4])
    (GLOBAL["correction"] values per leg), also one step late. Without it c_i is absent.

    The action is the 12 joint targets; nothing is sampled but those. With hidden width H and K = 1 the depth is that
    of a two-layer actor of width H."""

    def __init__(self, critic_dim, leg_obs, hidden, init_std, critic_hidden, links="ring", rounds=1,
                 global_model=False, critic_sees="whole"):
        super().__init__()
        assert len(set(hidden)) == 1, "--comm net takes one width"
        self._init_critic(critic_dim, leg_obs, critic_hidden, critic_sees)
        h = hidden[0]
        self.src = torch.from_numpy(sources(links)).long()  # (4, slots)
        self.rounds, self.global_model = int(rounds), bool(global_model)
        c = GLOBAL["correction"] if global_model else 0
        self.enc = nn.Linear(OWN_OBS, h)
        self.msg = nn.Linear(h, MSG_SIZE)
        self.upd = nn.Linear(h + self.src.shape[1] * MSG_SIZE + c, h)
        self.head = nn.Linear(h, LEG_JOINTS)
        if global_model:
            self.summary = nn.Linear(h, GLOBAL["summary"])
            self.glob = mlp([N_LEGS * GLOBAL["summary"], GLOBAL["hidden"]], N_LEGS * c)
        self.log_std = nn.Parameter(torch.full((LEG_JOINTS,), float(np.log(init_std))))
        self.env_act = N_LEGS * LEG_ACT
        self.act = nn.ELU()

    def mean(self, obs):
        legs = self.legs(obs)
        own, prev = legs[..., :OWN_OBS], legs[..., -OWN_OBS:]
        b = obs.shape[0]
        h = self.act(self.enc(own))  # (b, 4, H)
        hp = self.act(self.enc(prev))
        extra = []
        if self.global_model:
            s = self.summary(hp).reshape(b, -1)
            extra = [self.glob(s).reshape(b, N_LEGS, -1)]
        m = self.msg(hp)  # (b, 4, MSG_SIZE): what each leg sent at the end of the step before
        for _ in range(self.rounds):
            inbox = m[:, self.src].reshape(b, N_LEGS, -1)  # (b, 4, slots * MSG_SIZE)
            h = self.act(self.upd(torch.cat([h, inbox] + extra, -1)))
            m = self.msg(h)
        return self.head(h).reshape(b, N_LEGS * LEG_JOINTS)

    def to_env(self, a):  # the env takes 3 joint targets and MSG_LEARNED (unused) values per leg
        out = torch.zeros(a.shape[0], N_LEGS, LEG_ACT)
        out[..., :LEG_JOINTS] = a.reshape(a.shape[0], N_LEGS, LEG_JOINTS)
        return out.reshape(a.shape[0], -1)

    def entropy_dims(self):
        return slice(None)

    def sizes(self) -> dict:
        leg = [self.enc, self.msg, self.upd, self.head] + ([self.summary] if self.global_model else [])
        per_leg = sum(n_params(x) for x in leg)
        g = n_params(self.glob) if self.global_model else None
        return {"devices": N_LEGS + (1 if g else 0), "per_leg_params": per_leg, "global_params": g,
                "robot_distinct_params": per_leg + (g or 0)}


def make_model(hp: dict, env_cfg: dict, obs_dim: int, act_dim: int, critic_dim: int):
    if hp["form"] == "central":
        return ActorCritic(obs_dim, act_dim, hp["hidden"], hp["init_noise_std"], hp["critic_hidden"])
    leg_obs = leg_obs_size(env_cfg, critic_dim)
    if hp["comm"] == "net":
        return PerLegNet(critic_dim, leg_obs, hp["hidden"], hp["init_noise_std"], hp["critic_hidden"],
                         env_cfg["links"], hp["rounds"], hp["global_model"], hp["critic_sees"])
    return SplitActorCritic(critic_dim, leg_obs, hp["hidden"], hp["init_noise_std"], hp["critic_hidden"],
                            hp["msg_init_noise_std"], hp["critic_sees"], hp["comm"] != "contact")


def param_digest(model) -> str:
    h = hashlib.sha256()
    for p in model.state_dict().values():
        h.update(p.detach().numpy().tobytes())
    return h.hexdigest()[:16]


def git_commit() -> str | None:
    try:
        here = os.path.dirname(os.path.abspath(__file__))
        out = subprocess.run(["git", "-C", here, "rev-parse", "HEAD"], capture_output=True, text=True, check=True)
        dirty = subprocess.run(["git", "-C", here, "status", "--porcelain", "--untracked-files=no"],
                               capture_output=True, text=True, check=True).stdout.strip()
        return out.stdout.strip() + ("-dirty" if dirty else "")
    except (OSError, subprocess.CalledProcessError):
        return None


def settings(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--steps", type=int, default=None, help="stop after this many environment steps (total)")
    ap.add_argument("--updates", type=int, default=None, help="stop after this many updates (total)")
    ap.add_argument("--minutes", type=float, default=None, help="stop after this much wall time")
    ap.add_argument("--resume", action="store_true", help="continue from <out>/last.pt if it exists")
    ap.add_argument("--num-envs", type=int, default=PPO["num_envs"])
    ap.add_argument("--workers", type=int, default=PPO["num_workers"])
    ap.add_argument("--steps-per-env", type=int, default=PPO["steps_per_env"])
    ap.add_argument("--threads", type=int, default=os.cpu_count(), help="torch threads for the update")
    ap.add_argument("--quiet", action="store_true")
    ap.add_argument("--form", choices=("central", "split"), default="central")
    ap.add_argument("--hidden", default=None, help="the actor's hidden widths, e.g. 32,32")
    ap.add_argument("--leg-sees", choices=("own", "whole"), default="own")
    ap.add_argument("--critic-sees", choices=("whole", "own"), default="whole")
    ap.add_argument("--links", choices=("ring", "all"), default="ring")
    ap.add_argument("--comm", choices=("sampled", "net", "contact"), default="sampled")
    ap.add_argument("--rounds", type=int, default=1)
    ap.add_argument("--global-model", action="store_true")
    ap.add_argument("--central-links", action="store_true",
                    help="whole-body form behind the links to the leg boards (arm C0L; erg.walk.env)")
    args = ap.parse_args(argv)
    if args.hidden is None:
        hidden = list(PPO["hidden"] if args.form == "central" else PPO["split_hidden"])
    else:
        hidden = [int(x) for x in args.hidden.split(",") if x]
    split = args.form == "split"
    if not split and (args.leg_sees != "own" or args.critic_sees != "whole" or args.links != "ring"
                      or args.comm != "sampled" or args.rounds != 1 or args.global_model):
        raise SystemExit("--leg-sees, --critic-sees, --links, --comm, --rounds, --global-model: per-leg form only")
    if args.comm != "net" and (args.rounds != 1 or args.global_model):
        raise SystemExit("--rounds and --global-model need --comm net")
    hp = dict(PPO, num_envs=args.num_envs, num_workers=args.workers, steps_per_env=args.steps_per_env,
              form=args.form, hidden=hidden, critic_sees=args.critic_sees, comm=args.comm, rounds=args.rounds,
              global_model=args.global_model)
    del hp["split_hidden"]
    env_cfg = {**CONFIG, **ROBOT_CONFIG["erg"], "form": args.form, "obs_foot_contact": True,
               "links": args.links, "leg_sees": args.leg_sees, "prev_obs": args.comm == "net"}
    if args.central_links:
        if split:
            raise SystemExit("--central-links: whole-body form only")
        env_cfg["central_links"] = True
    return args, hp, env_cfg


def main(argv=None):
    args, hp, env_cfg = settings(argv)
    os.makedirs(args.out, exist_ok=True)
    torch.manual_seed(args.seed)
    torch.use_deterministic_algorithms(True)
    gen = torch.Generator().manual_seed(args.seed)
    venv = VecEnv(hp["num_envs"], hp["num_workers"], args.seed, env_cfg)
    N, T = hp["num_envs"], hp["steps_per_env"]
    obs_dim, env_act, critic_dim = venv.dims()
    ac = make_model(hp, env_cfg, obs_dim, env_act, critic_dim)
    assert ac.env_act == env_act
    act_dim = ac.mean(torch.zeros(1, obs_dim)).shape[1]
    ent_dims = ac.entropy_dims()
    opt = torch.optim.Adam(ac.parameters(), lr=hp["lr"])
    lr = hp["lr"]
    update, env_steps, wall_prev, cpu_prev = 0, 0, 0.0, 0.0
    ckpt = os.path.join(args.out, "last.pt")
    log_path = os.path.join(args.out, "log.jsonl")
    resumed = args.resume and os.path.exists(ckpt)
    if resumed:
        s = torch.load(ckpt, weights_only=False)
        if s["seed"] != args.seed or s["hp"] != hp or s["env_config"] != env_cfg:
            raise SystemExit(f"{ckpt} was made with other settings; give the same options as the first run")
        ac.load_state_dict(s["model"])
        opt.load_state_dict(s["opt"])
        gen.set_state(s["gen"])
        lr, update, env_steps = s["lr"], s["update"], s["env_steps"]
        wall_prev, cpu_prev = s["wall_s"], s["cpu_s"]
        venv.set_state(s["envs"])
        if os.path.exists(log_path):  # drop log lines past the checkpoint; they are done again
            kept = []
            with open(log_path) as f:
                for x in f:
                    try:
                        if json.loads(x)["update"] > update:
                            break
                    except ValueError:
                        break
                    kept.append(x)
            with open(log_path + ".tmp", "w") as f:
                f.writelines(kept)
            os.replace(log_path + ".tmp", log_path)
        if not args.quiet:
            print(f"resumed at update {update}, {env_steps} env steps", flush=True)
    else:
        with open(os.path.join(args.out, "config.json"), "w") as f:
            json.dump({"seed": args.seed, "form": args.form, "env": env_cfg, "reward_weights": REWARD_WEIGHTS,
                       "ppo": hp, "obs_dim": obs_dim, "act_dim": act_dim, "critic_obs_dim": critic_dim,
                       "sizes": ac.sizes(), "critic_params": n_params(ac.critic), "torch": torch.__version__,
                       "threads": args.threads, "commit": git_commit()}, f, indent=1)
    obs = torch.from_numpy(venv.obs())

    t0, c0 = time.perf_counter(), time.process_time()
    _, cpu_workers0 = venv.stats()
    log = open(log_path, "a" if resumed else "w")
    buf_obs = torch.zeros(T, N, obs_dim)
    buf_act = torch.zeros(T, N, act_dim)
    buf_logp = torch.zeros(T, N)
    buf_val = torch.zeros(T, N)
    buf_rew = torch.zeros(T, N)
    buf_done = torch.zeros(T, N)
    buf_mu = torch.zeros(T, N, act_dim)
    buf_sigma = torch.zeros(T, N, act_dim)

    def save(path):
        torch.save({"seed": args.seed, "model": ac.state_dict(), "opt": opt.state_dict(), "gen": gen.get_state(),
                    "lr": lr, "update": update, "env_steps": env_steps, "envs": venv.get_state(),
                    "wall_s": wall_prev + time.perf_counter() - t0,
                    "cpu_s": cpu_prev + (time.process_time() - c0) + (venv.stats()[1] - cpu_workers0),
                    "hp": hp, "env_config": env_cfg}, path + ".tmp")
        os.replace(path + ".tmp", path)

    while True:
        if args.updates is not None and update >= args.updates:
            break
        if args.steps is not None and env_steps >= args.steps:
            break
        if args.minutes is not None and time.perf_counter() - t0 > args.minutes * 60:
            break
        t_roll = time.perf_counter()
        torch.set_num_threads(1)  # workers own the cores while stepping
        ep = {"ret": [], "len": [], "fell": 0, "ended": 0}
        lin_err = yaw_err = 0.0
        with torch.no_grad():
            for t in range(T):
                d = ac.dist(obs)
                a = d.mean + d.stddev * torch.randn(d.mean.shape, generator=gen)
                buf_obs[t], buf_act[t] = obs, a
                buf_logp[t] = d.log_prob(a).sum(-1)
                buf_val[t] = ac.value(obs)
                buf_mu[t], buf_sigma[t] = d.mean, d.stddev
                o, r, done, info = venv.step(ac.to_env(a).numpy().astype(np.float64))
                r = torch.from_numpy(r)
                timeout = torch.from_numpy(info["time_out"].astype(np.float32))
                buf_rew[t] = r + hp["gamma"] * buf_val[t] * timeout  # bootstrap on time-out (rsl_rl)
                buf_done[t] = torch.from_numpy(done.astype(np.float32))
                obs = torch.from_numpy(o)
                lin_err += info["lin_err"].mean() / T
                yaw_err += info["yaw_err"].mean() / T
                if done.any():
                    ep["ret"] += info["ep_return"][done].tolist()
                    ep["len"] += info["ep_len"][done].tolist()
                    ep["fell"] += int(info["fell"][done].sum())
                    ep["ended"] += int(done.sum())
            last_val = ac.value(obs)
        t_upd = time.perf_counter()
        torch.set_num_threads(args.threads)

        adv = torch.zeros(T, N)
        gae = torch.zeros(N)
        for t in reversed(range(T)):
            nv = last_val if t == T - 1 else buf_val[t + 1]
            nonterm = 1.0 - buf_done[t]
            delta = buf_rew[t] + hp["gamma"] * nv * nonterm - buf_val[t]
            gae = delta + hp["gamma"] * hp["lam"] * nonterm * gae
            adv[t] = gae
        ret = adv + buf_val
        B = T * N
        f_obs, f_act, f_logp, f_val = buf_obs.view(B, -1), buf_act.view(B, -1), buf_logp.view(B), buf_val.view(B)
        f_ret, f_adv = ret.view(B), adv.view(B)
        f_adv = (f_adv - f_adv.mean()) / (f_adv.std() + 1e-8)
        f_mu, f_sigma = buf_mu.view(B, -1), buf_sigma.view(B, -1)
        mb = B // hp["minibatches"]
        stats = {"loss_pi": 0.0, "loss_v": 0.0, "entropy": 0.0, "kl": 0.0}
        n_mb = 0
        for _ in range(hp["epochs"]):
            perm = torch.randperm(B, generator=gen)
            for i in range(hp["minibatches"]):
                idx = perm[i * mb:(i + 1) * mb]
                d = ac.dist(f_obs[idx])
                logp = d.log_prob(f_act[idx]).sum(-1)
                ent = d.entropy()[:, ent_dims].sum(-1).mean()
                v = ac.value(f_obs[idx])
                with torch.no_grad():  # KL(old || new) for diagonal Gaussians, as rsl_rl
                    s_old, s_new = f_sigma[idx], d.stddev
                    kl = (torch.log(s_new / s_old) + (s_old ** 2 + (f_mu[idx] - d.mean) ** 2) / (2 * s_new ** 2)
                          - 0.5).sum(-1).mean()
                    if hp["schedule"] == "adaptive":
                        if kl > 2 * hp["desired_kl"]:
                            lr = max(1e-5, lr / 1.5)
                        elif 0 < kl < hp["desired_kl"] / 2:
                            lr = min(1e-2, lr * 1.5)
                        for g in opt.param_groups:
                            g["lr"] = lr
                ratio = torch.exp(logp - f_logp[idx])
                a_ = f_adv[idx]
                l_pi = -torch.min(ratio * a_, ratio.clamp(1 - hp["clip"], 1 + hp["clip"]) * a_).mean()
                v_clip = f_val[idx] + (v - f_val[idx]).clamp(-hp["clip"], hp["clip"])
                l_v = torch.max((v - f_ret[idx]) ** 2, (v_clip - f_ret[idx]) ** 2).mean()
                loss = l_pi + hp["value_coef"] * l_v - hp["entropy_coef"] * ent
                opt.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(ac.parameters(), hp["max_grad_norm"])
                opt.step()
                stats["loss_pi"] += l_pi.item()
                stats["loss_v"] += l_v.item()
                stats["entropy"] += ent.item()
                stats["kl"] += kl.item()
                n_mb += 1
        update += 1
        env_steps += B
        t_end = time.perf_counter()
        leg_std = ac.log_std.detach().exp()
        rec = {
            "update": update, "env_steps": env_steps,
            "wall_s": round(wall_prev + t_end - t0, 2),
            "rollout_s": round(t_upd - t_roll, 3), "update_s": round(t_end - t_upd, 3),
            "mean_step_reward": round(float(buf_rew.mean()), 5),
            "ep_return": round(float(np.mean(ep["ret"])), 3) if ep["ret"] else None,
            "ep_len": round(float(np.mean(ep["len"])), 1) if ep["len"] else None,
            "episodes_ended": ep["ended"],
            "fall_rate": round(ep["fell"] / ep["ended"], 3) if ep["ended"] else None,
            "falls_per_1k_steps": round(1000 * ep["fell"] / B, 3),
            "lin_vel_err": round(float(lin_err), 4), "yaw_rate_err": round(float(yaw_err), 4),
            "lr": lr, "std": round(float(leg_std.mean()), 4),
            **{k: round(v / n_mb, 6) for k, v in stats.items()},
        }
        if isinstance(ac, SplitActorCritic) and ac.out == LEG_ACT:  # the joint targets' and the sampled message values' noise, and the
            rec["std_joints"] = round(float(leg_std[:LEG_JOINTS].mean()), 4)  # size of the message values' means
            rec["std_messages"] = round(float(leg_std[LEG_JOINTS:].mean()), 4)
            mu = buf_mu.view(B, N_LEGS, LEG_ACT)[..., LEG_JOINTS:]
            rec["msg_mean_abs"] = round(float(mu.abs().mean()), 4)
            rec["msg_mean_std_over_states"] = round(float(mu.reshape(-1, MSG_LEARNED).std(0).mean()), 4)
        sums, cpu_w = venv.stats()
        rec["cpu_s"] = round(cpu_prev + (time.process_time() - c0) + (cpu_w - cpu_workers0), 1)
        rec["reward_terms_per_step"] = {k: round(v / B, 6) for k, v in sums.items()}
        rec["param_digest"] = param_digest(ac)
        log.write(json.dumps(rec) + "\n")
        log.flush()
        if not args.quiet and (update % 10 == 0 or update == 1):
            print(f"u{update} steps={env_steps} wall={rec['wall_s']:.0f}s R={rec['ep_return']} L={rec['ep_len']} "
                  f"lin={rec['lin_vel_err']} yaw={rec['yaw_rate_err']} fall={rec['fall_rate']} lr={lr:.2e} "
                  f"std={rec['std']} roll={rec['rollout_s']} upd={rec['update_s']}", flush=True)
        if update % hp["checkpoint_every"] == 0:
            save(ckpt)
    save(ckpt)
    venv.close()
    log.close()
    if not args.quiet:
        print("done", update, env_steps, param_digest(ac), flush=True)
    return param_digest(ac)


if __name__ == "__main__":
    main()
