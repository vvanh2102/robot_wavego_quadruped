"""Can the robot get up at all? Open-loop motion search (cross-entropy method) on the GPU.

python3 search.py        # writes runs/motions.npz

Each kind of fall is searched on its own (left and right side need mirrored motions), at the
datasheet torque and at 1.5x of it (an assumption: the servos report ~9 V). A motion is PHASES
servo targets, then 1.5 s of the stand command. The score also rewards how far the body got
turned, and the reported success is measured on fall states NOT used for the search.
"""
import time

import numpy as np
import torch
import warp

import env as E
from common import DT, KINDS, RL

TORQUE = [1.0, 1.5]                              # x SC09 datasheet stall torque
CASES = ["belly", "left", "right", "back"]
POP, STATES, HOLD, PHASES, PLEN, ITERS, EVAL = 160, 8, 75, 6, 25, 45, 64


def rollout(sim, qpos, cmd, seqs):
    """seqs (n, PHASES, 12) from states (qpos, cmd) -> success, highest up, final up, mean hold reward."""
    ids = torch.arange(sim.n, device=E.dev)
    sim.place(ids, qpos, cmd)
    sim.t[:], sim.stable[:] = 0, 0
    top, hold = torch.full((sim.n,), -1.0, device=E.dev), torch.zeros(sim.n, device=E.dev)
    zero = torch.zeros(sim.n, 12, device=E.dev)
    for t in range(PHASES * PLEN + HOLD):
        a = seqs[:, t // PLEN] if t < PHASES * PLEN else zero
        _, _, rew, _, _, _ = sim.step(a, push=False)
        top = torch.maximum(top, E.up_z(sim.qpos))
        if t >= PHASES * PLEN:
            hold += rew
    return (sim.stable * DT >= 1.0).float(), top, E.up_z(sim.qpos), hold / HOLD


def main():
    V, C = len(TORQUE), len(CASES)
    torch.manual_seed(0)
    sim = E.Env(V * C * POP * STATES, pool=STATES, seed=3, randomize=False)
    n, shape = sim.n, (V, C, POP, STATES)
    base_range = warp.to_torch(sim.M.actuator_forcerange).reshape(-1, sim.m.nu, 2)[0].clone()

    def set_torque(per_world):
        lim = (base_range * per_world[:, None, None]).cpu().numpy().astype(np.float32)
        sim.M.actuator_forcerange = warp.array(lim, dtype=warp.vec2, device=E.dev)

    kid = [KINDS.index(c) for c in CASES]
    start_q = torch.stack([sim.pool[k] for k in kid])[None, :, None].repeat(V, 1, POP, 1, 1).reshape(n, -1)
    start_c = torch.stack([sim.pool_cmd[k] for k in kid])[None, :, None].repeat(V, 1, POP, 1, 1).reshape(n, -1)
    set_torque(E.T(TORQUE).repeat_interleave(C * POP * STATES))

    mean = torch.zeros(V, C, PHASES, 12, device=E.dev)
    std = torch.full_like(mean, 0.7)
    best = {}
    t0 = time.time()
    for it in range(ITERS):
        cand = (mean[:, :, None] + std[:, :, None] * torch.randn(V, C, POP, PHASES, 12, device=E.dev)).clamp(-1, 1)
        cand[:, :, 0] = mean
        ok, top, end, hold = rollout(sim, start_q, start_c,
                                     cand.repeat_interleave(STATES, dim=2).reshape(n, PHASES, 12))
        score = (hold + ok + 0.5 * (top + 1) / 2 + 0.5 * (end + 1) / 2).reshape(shape).mean(3)
        for v in range(V):
            for c in range(C):
                elite = score[v, c].topk(20).indices
                mean[v, c] = cand[v, c, elite].mean(0)
                std[v, c] = cand[v, c, elite].std(0) + 0.08
                j = int(score[v, c].argmax())
                s = float(score[v, c, j])
                if s > best.get((v, c), (-1e9,))[0]:
                    pick = lambda x: x.reshape(shape)[v, c, j]
                    best[v, c] = (s, float(pick(ok).mean()), float(pick(top).median()),
                                  float(pick(end).median()), cand[v, c, j].clone())
        if it % 3 == 2 or it == 0:
            print(f"iter {it + 1:2d}/{ITERS} ({(time.time() - t0) / 60:.0f} min)", flush=True)
            for v in range(V):
                print(f"   torque x{TORQUE[v]}: " + " | ".join(
                    f"{CASES[c]} {100 * best[v, c][1]:3.0f}% turn {best[v, c][2]:+.2f} end {best[v, c][3]:+.2f}"
                    for c in range(C)), flush=True)
            np.savez(RL / "runs/motions.npz", plen=PLEN,
                     **{f"{CASES[c]}_x{TORQUE[v]}": b[4].cpu().numpy() for (v, c), b in best.items()})

    print("\nHeld-out fall states (not used by the search):", flush=True)
    eq, ec = E.make_falls(EVAL, seed=1234)
    block = sim.n // (V * C * 2)                 # one block per torque, case, {motion, stand only}
    reps = block // EVAL
    qs, cs, seqs, tq = [], [], [], []
    for v in range(V):
        for c, k in enumerate(kid):
            for motion in (best[v, c][4], torch.zeros(PHASES, 12, device=E.dev)):
                idx = torch.arange(block, device=E.dev) % EVAL
                qs.append(eq[k][idx])
                cs.append(ec[k][idx])
                seqs.append(motion.repeat(block, 1, 1))
                tq.append(torch.full((block,), TORQUE[v], device=E.dev))
    q, c_, seqs, tq = (torch.cat(x) for x in (qs, cs, seqs, tq))
    assert len(q) == sim.n and reps >= 1
    set_torque(tq)
    ok = rollout(sim, q, c_, seqs)[0].reshape(V, C, 2, block)[..., :EVAL].mean(3)
    for v in range(V):
        for c in range(C):
            print(f"   torque x{TORQUE[v]}  {CASES[c]:5s}: motion {100 * ok[v, c, 0]:3.0f}%   "
                  f"stand command only {100 * ok[v, c, 1]:3.0f}%", flush=True)
    print("DONE", flush=True)


if __name__ == "__main__":
    (RL / "runs").mkdir(exist_ok=True)
    main()
