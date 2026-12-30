"""Train the get-up policy with PPO on the GPU.

python3 train.py                                  # all kinds of fall
python3 train.py --kinds stand belly left right   # only some
python3 train.py --resume runs/policy/last.pt

The first 256 robots act without noise; the printed success % is measured on them.
"""
import argparse
import time
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn

from common import KINDS, RL
from env import Env, MotionEnv, dev


class Norm(nn.Module):
    def __init__(self, n):
        super().__init__()
        self.register_buffer("mean", torch.zeros(n))
        self.register_buffer("var", torch.ones(n))
        self.register_buffer("count", torch.tensor(1e-4, dtype=torch.float64))

    def update(self, x):
        total = self.count + len(x)
        delta = x.mean(0) - self.mean
        w = float(len(x) / total)
        self.var.mul_(1 - w).add_(x.var(0) * w + delta ** 2 * w * (1 - w))
        self.mean.add_(delta * w)
        self.count.copy_(total)

    def forward(self, x):
        return (x - self.mean) / (self.var + 1e-4).sqrt()


def mlp(i, o):
    return nn.Sequential(nn.Linear(i, 256), nn.Tanh(), nn.Linear(256, 128), nn.Tanh(), nn.Linear(128, o))


def export(path, actor, norm, extra=None):
    """Plain numpy weights; the input normalisation is folded into the first layer."""
    layers = [l for l in actor if isinstance(l, nn.Linear)]
    out = {"layers": len(layers)}
    std = (norm.var + 1e-4).sqrt()
    for i, l in enumerate(layers):
        w, b = l.weight.detach(), l.bias.detach()
        if i == 0:
            w, b = w / std, b - (w / std) @ norm.mean
        out[f"w{i}"], out[f"b{i}"] = w.cpu().numpy(), b.cpu().numpy()
    np.savez(path, **out, **(extra or {}))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--steps", type=int, default=200_000_000)
    ap.add_argument("--envs", type=int, default=8192)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--out", type=Path, default=RL / "runs/policy")
    ap.add_argument("--resume", type=Path)
    ap.add_argument("--kinds", nargs="+", choices=KINDS, help="kinds of fall to train (default all)")
    ap.add_argument("--motions", type=Path, help="motions.npz from search.py: learn a correction on top")
    ap.add_argument("--noise", type=float, default=0.25, help="exploration std at the start")
    a = ap.parse_args()
    torch.manual_seed(a.seed)
    a.out.mkdir(parents=True, exist_ok=True)
    extra = None
    if a.motions:                                   # learn only a correction on top of these motions
        z = np.load(a.motions)
        extra = {"left": z["left_x1.0"], "right": z["right_x1.0"], "plen": z["plen"]}
        env = MotionEnv(a.envs, a.motions, seed=a.seed, kinds=a.kinds)
    else:
        env = Env(a.envs, seed=a.seed, kinds=a.kinds)
    obs = env.obs()
    priv = torch.zeros(a.envs, 17, device=dev)
    no, horizon, gamma, lam = obs.shape[1], 24, 0.99, 0.95
    actor, critic = mlp(no, 12).to(dev), mlp(no + 17, 1).to(dev)
    with torch.no_grad():
        actor[-1].weight *= 0.01
        actor[-1].bias.zero_()
    log_std = nn.Parameter(torch.full((12,), float(np.log(a.noise)), device=dev))
    norm, cnorm = Norm(no).to(dev), Norm(no + 17).to(dev)
    params = [*actor.parameters(), *critic.parameters(), log_std]
    lr = 3e-4
    opt = torch.optim.Adam(params, lr=lr)
    start_it, mods = 0, {"actor": actor, "critic": critic, "norm": norm, "cnorm": cnorm}
    if a.resume:
        c = torch.load(a.resume, map_location=dev)
        for k, v in mods.items():
            v.load_state_dict(c[k])
        log_std.data = c["log_std"]
        opt.load_state_dict(c["opt"])
        start_it, lr = c["it"], c["lr"]
    else:
        env.t = torch.randint(env.length, (a.envs,), device=dev)        # desynchronise episodes

    B = lambda *s: torch.zeros((horizon, a.envs, *s), device=dev)
    O, C, A, LP, V, R, DONE = B(no), B(no + 17), B(12), B(), B(), B(), B()
    stats = torch.zeros(len(KINDS), 2, device=dev)                      # [got up, episodes] per kind
    ep_ret, ret_sum, ret_n = torch.zeros(a.envs, device=dev), 0.0, 0
    iters = a.steps // (horizon * a.envs)
    t0 = time.time()
    for it in range(start_it, start_it + iters):
        with torch.no_grad():
            for s in range(horizon):
                c = torch.cat((obs, priv), 1)
                mu, std = actor(norm(obs)), log_std.exp()
                act = mu + std * torch.randn_like(mu)
                act[:256] = mu[:256]
                O[s], C[s], A[s] = obs, c, act
                LP[s] = torch.distributions.Normal(mu, std).log_prob(act).sum(1)
                V[s] = critic(cnorm(c)).squeeze(1)
                obs, priv, rew, bad, timeout, success = env.step(act)
                ep_ret += rew
                done = bad | timeout
                if timeout.any():                                       # time-out is not a failure
                    boot = critic(cnorm(torch.cat((obs, priv), 1))).squeeze(1)
                    rew = rew + gamma * boot * timeout
                R[s], DONE[s] = rew, done.float()
                if done.any():
                    clean = done[:256]
                    k = env.kind[:256][clean]
                    stats[:, 0] += torch.bincount(k[success[:256][clean]], minlength=len(KINDS))
                    stats[:, 1] += torch.bincount(k, minlength=len(KINDS))
                    ret_sum += float(ep_ret[done].sum())
                    ret_n += int(done.sum())
                    ep_ret[done] = 0
                    env.reset(done)
                    obs = env.obs()
                    priv = torch.where(done[:, None], torch.zeros_like(priv), priv)
            last = critic(cnorm(torch.cat((obs, priv), 1))).squeeze(1)
            adv, gae = B(), 0
            for s in reversed(range(horizon)):
                nxt = last if s == horizon - 1 else V[s + 1]
                nd = 1 - DONE[s]
                gae = R[s] + gamma * nxt * nd - V[s] + gamma * lam * nd * gae
                adv[s] = gae
            ret = adv + V
            o, c, ac, lp, ad, rt = (x.flatten(0, 1)[..., ] for x in (O, C, A, LP, adv, ret))
            norm.update(o)
            cnorm.update(c)
            ad = (ad - ad.mean()) / (ad.std() + 1e-5)

        for _ in range(5):
            for idx in torch.randperm(len(o), device=dev).chunk(8):
                mu, std = actor(norm(o[idx])), log_std.exp()
                new = torch.distributions.Normal(mu, std).log_prob(ac[idx]).sum(1)
                ratio = (new - lp[idx]).exp()
                pg = -torch.min(ratio * ad[idx], ratio.clamp(0.8, 1.2) * ad[idx]).mean()
                vf = (critic(cnorm(c[idx])).squeeze(1) - rt[idx]).pow(2).mean()
                bound = (mu.abs() - 1).clamp_min(0).pow(2).mean()
                loss = pg + vf - 0.002 * log_std.sum() + 0.5 * bound
                with torch.no_grad():
                    kl = ((ratio - 1) - (new - lp[idx])).mean()
                    lr = max(5e-5, lr / 1.5) if kl > 0.02 else min(1e-3, lr * 1.5) if kl < 0.008 else lr
                    for g in opt.param_groups:
                        g["lr"] = lr
                opt.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(params, 1.0)
                opt.step()
                log_std.data.clamp_(float(np.log(0.08)), float(np.log(0.35)))

        done_it = it + 1 - start_it
        final = done_it == iters
        if done_it % 10 == 0 or final or done_it == 1:
            steps = done_it * horizon * a.envs
            rate = " ".join(f"{k}={100 * s / n:.0f}%" for k, (s, n) in zip(KINDS, stats.tolist()) if n)
            print(f"steps={steps / 1e6:.1f}M/{iters * horizon * a.envs / 1e6:.0f}M fps={steps / (time.time() - t0):.0f} "
                  f"reward={ret_sum / max(ret_n, 1):.1f} {rate} noise={float(log_std.exp().mean()):.2f}", flush=True)
            stats.zero_()
            ret_sum, ret_n = 0.0, 0
        if done_it % 100 == 0 or final:
            export(a.out / f"policy_{(it + 1) * horizon * a.envs // 1_000_000:04d}M.npz", actor, norm, extra)
            torch.save({**{k: v.state_dict() for k, v in mods.items()}, "log_std": log_std.data,
                        "opt": opt.state_dict(), "it": it + 1, "lr": lr}, a.out / "last.pt")
    export(a.out / "policy_final.npz", actor, norm, extra)
    print("DONE")


if __name__ == "__main__":
    main()
