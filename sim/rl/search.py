"""Find get-up motions that work on many slightly different robots (cross-entropy method on the GPU).

python3 search.py        # writes runs/motions.npz

Each kind of fall is searched on its own, but left and right may take over each other's motion, mirrored:
one side alone can get stuck. A motion is PHASES
servo targets, played after WAIT steps of the stand command, exactly as core.Supervisor does on the robot.
Every round draws new falls and ROBOTS new robots (see vary); a motion is scored by its mean over them.
The motion that is kept, and the success that is reported, come from falls and robots the search has NOT seen.
"""
import time

import mujoco_warp as mjw
import numpy as np
import torch
import warp

import env as E
from common import DT, KINDS, RL

CASES = ["belly", "left", "right", "back"]
OTHER = [0, 2, 1, 3]                             # the case on the other side
MIRROR = [*range(6, 12), *range(6)]              # swaps the left and the right legs in an action
POP, ROBOTS, WAIT, HOLD, PHASES, PLEN, ITERS, ELITE, EVAL = 160, 16, 25, 75, 6, 25, 45, 20, 256


def vary(sim, r, k):
    """Give the worlds of `sim` k different robots (world i is robot i % k), around the measured one."""
    m = sim.m
    tile = lambda a: np.tile(a, (sim.n // k,) + (1,) * (a.ndim - 1)).astype(np.float32)
    put = lambda a, dtype: warp.array(tile(a), dtype=dtype, device=E.dev)
    u = lambda lo, hi, s=1: r.uniform(lo, hi, (k, s))
    base, vid = sim.base, sim.vid.cpu().numpy()
    mass = u(0.95, 1.05)
    ipos = np.repeat(m.body_ipos[None], k, 0)
    ipos[:, base] += u(-1, 1, 3) * (0.004, 0.004, 0.003) * m.body_mass.sum() / m.body_mass[base]  # COM of the whole robot
    fric = np.repeat(m.geom_friction[None], k, 0)
    fric[..., 0] *= u(0.6, 1.3)
    each = u(0.8, 1.2, 12)                              # the servos of one robot are not equally strong
    stall, kp, speed = u(0.28, 0.42) * each, u(1.0, 2.4) * each, u(7.5, 12)
    gain = np.repeat(m.actuator_gainprm[None], k, 0)
    bias = np.repeat(m.actuator_biasprm[None], k, 0)
    gain[..., 0], bias[..., 1] = kp, -kp
    damp = np.repeat(m.dof_damping[None], k, 0)
    damp[:, vid] = stall / speed
    vec10 = warp.types.vector(10, warp.float32)
    M = sim.M
    M.body_mass = put(m.body_mass * mass, warp.float32)
    M.body_inertia = put(m.body_inertia[None] * mass[..., None], warp.vec3)
    M.body_ipos = put(ipos, warp.vec3)
    M.geom_friction = put(fric, warp.vec3)
    M.actuator_gainprm, M.actuator_biasprm = put(gain, vec10), put(bias, vec10)
    M.actuator_forcerange = put(np.stack((-stall, stall), 2), warp.vec2)
    M.dof_damping = put(damp, warp.float32)
    mjw.set_const(M, sim.D)
    sim.delay[:] = E.T(tile(r.integers(7, 21, k)), torch.long)          # 28..80 ms
    sim.zero_err[:] = E.T(tile(np.radians(2) * r.standard_normal((k, 12))))


def rollout(sim, qpos, cmd, seqs):
    """seqs (n, PHASES, 12) from states (qpos, cmd) -> success, highest up, final up, mean hold reward."""
    sim.place(torch.arange(sim.n, device=E.dev), qpos, cmd)
    sim.t[:], sim.stable[:] = 0, 0
    top, hold = torch.full((sim.n,), -1.0, device=E.dev), torch.zeros(sim.n, device=E.dev)
    zero = torch.zeros(sim.n, 12, device=E.dev)
    for t in range(-WAIT, PHASES * PLEN + HOLD):
        a = seqs[:, t // PLEN] if 0 <= t < PHASES * PLEN else zero
        _, _, rew, _, _, _ = sim.step(a, push=False)
        top = torch.maximum(top, E.up_z(sim.qpos))
        if t >= PHASES * PLEN:
            hold += rew
    return (sim.stable * DT >= 1.0).float(), top, E.up_z(sim.qpos), hold / HOLD


def main():
    C = len(CASES)
    torch.manual_seed(0)
    r = np.random.default_rng(0)
    sim = E.Env(C * POP * ROBOTS, pool=EVAL, seed=3, randomize=False)
    kid = [KINDS.index(c) for c in CASES]
    block = sim.n // C                                                  # worlds per kind of fall

    def play(motions, falls):
        """motions (C, k, PHASES, 12), each on block / k robots and falls -> success and score (C, k)."""
        k = motions.shape[1]
        vary(sim, r, block // k)
        j = torch.randint(falls[0].shape[1], (C, block // k), device=E.dev)
        q, c = (torch.stack([x[i][j[n]] for n, i in enumerate(kid)]).repeat(1, k, 1).flatten(0, 1) for x in falls)
        ok, top, end, hold = rollout(sim, q, c, motions.repeat_interleave(block // k, dim=1).flatten(0, 1))
        score = hold + ok + 0.5 * (top + 1) / 2 + 0.5 * (end + 1) / 2
        return tuple(torch.nan_to_num(x).reshape(C, k, -1).mean(2) for x in (ok, score))

    def save(motions):                                                  # env.py, train.py and watch.py read these names
        np.savez(RL / "runs/motions.npz", plen=PLEN, **{f"{c}_x1.0": s.cpu().numpy() for c, s in zip(CASES, motions)})

    seen = sim.pool, sim.pool_cmd
    mean = torch.zeros(C, PHASES, 12, device=E.dev)
    std = torch.full_like(mean, 0.7)
    t0 = time.time()
    for it in range(ITERS):
        cand = (mean[:, None] + std[:, None] * torch.randn(C, POP, PHASES, 12, device=E.dev)).clamp(-1, 1)
        cand[:, 0] = mean
        cand[:, 1] = mean[OTHER][..., MIRROR]
        ok, score = play(cand, seen)
        top = score.topk(ELITE, 1).indices
        elite = cand[torch.arange(C, device=E.dev)[:, None], top]
        take = (score[:, 1] > score.gather(1, top).mean(1))[:, None, None]      # the mirrored motion beats the average elite
        mean = torch.where(take, cand[:, 1], elite.mean(1))
        std = torch.where(take, std[OTHER][..., MIRROR], elite.std(1) + 0.08)
        if it % 3 == 2 or it == 0:
            print(f"iter {it + 1:2d}/{ITERS} ({(time.time() - t0) / 60:.0f} min)  success of the best {ELITE}: " + " | ".join(
                f"{c} {100 * float(ok[n, top[n]].mean()):3.0f}%" for n, c in enumerate(CASES)), flush=True)
            save(mean)

    unseen = E.make_falls(EVAL, seed=1234)
    final = torch.cat((mean[:, None], mean[OTHER][..., MIRROR][:, None], elite[:, :ELITE - 2]), 1)
    _, score = play(final, unseen)
    best = final[torch.arange(C, device=E.dev), score.argmax(1)]
    save(best)
    test = E.make_falls(EVAL, seed=4321)
    ok, _ = play(torch.stack((best, torch.zeros_like(best)), 1), test)
    print(f"\nNew falls and robots ({block // 2} each):", flush=True)
    for n, c in enumerate(CASES):
        print(f"   {c:5s}: motion {100 * ok[n, 0]:3.0f}%   stand command only {100 * ok[n, 1]:3.0f}%", flush=True)
    print("DONE", flush=True)


if __name__ == "__main__":
    (RL / "runs").mkdir(exist_ok=True)
    main()
