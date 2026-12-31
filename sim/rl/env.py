"""Batched get-up environment on the GPU (MuJoCo Warp) for sim/wavego.xml."""
import mujoco
import mujoco_warp as mjw
import numpy as np
import torch
import warp

from common import DT, FRONT, HIP, HISTORY, KINDS, M, RATE, REAR, RESIDUAL, SIM, SPREAD, tables

dev = "cuda"
STALL = 2.3 * 0.0980665          # Nm, SC09 at 6 V (not yet measured on this robot)
PROBS = (0.1, 0.3, 0.2, 0.2, 0.2)


def T(x, dtype=torch.float32):
    return torch.as_tensor(np.asarray(x), dtype=dtype, device=dev)


def up_z(q):                     # world z of the body's up axis
    return 1 - 2 * (q[:, 4] ** 2 + q[:, 5] ** 2)


def left_z(q):                   # world z of the body's left axis
    return 2 * (q[:, 5] * q[:, 6] + q[:, 3] * q[:, 4])


class Sim:
    """n copies of the robot, nominal parameters, commands delayed like the real servos."""

    def __init__(self, n):
        warp.init()
        m = self.m = mujoco.MjModel.from_xml_path(str(SIM / "scene.xml"))
        self.n = n
        d = mujoco.MjData(m)
        mujoco.mj_resetDataKeyframe(m, d, m.key("stand").id)
        mujoco.mj_forward(m, d)
        self.M = mjw.put_model(m)
        self.D = mjw.put_data(m, d, nworld=n, nconmax=48, njmax=260)
        self.qpos, self.qvel, self.ctrl = (warp.to_torch(a) for a in (self.D.qpos, self.D.qvel, self.D.ctrl))
        self.mask = warp.zeros(n, dtype=bool, device=dev)
        self.sub = round(DT / m.opt.timestep)

        acts = [m.actuator(i).name for i in range(m.nu)]
        self.qid = T([m.joint(j).qposadr[0] for j in acts], torch.long)
        self.vid = T([m.joint(j).dofadr[0] for j in acts], torch.long)
        stand = np.array(m.key("stand").ctrl, float)
        self.tab = {k: T(v) for k, v in tables(stand).items()}
        self.stand = self.tab["stand"]
        self.stand_qpos = T(m.key("stand").qpos)
        self.height0 = float(m.key("stand").qpos[2])
        self.base, self.floor = m.body("base").id, m.geom("floor").id
        self.is_toe = torch.zeros(m.ngeom, dtype=torch.bool, device=dev)
        self.toe_col = torch.zeros(m.ngeom, dtype=torch.long, device=dev)
        for i, l in enumerate(("LF", "LH", "RF", "RH")):
            g = m.geom(f"{l}_foot").id
            self.is_toe[g], self.toe_col[g] = True, i
        self.acc_adr = int(m.sensor("imu_acc").adr[0])
        self.gyro_adr = int(m.sensor("imu_gyro").adr[0])

        self.command, self.zero_err = (torch.zeros(n, 12, device=dev) for _ in range(2))
        self.sent = torch.zeros(5, n, 12, device=dev)                       # last commands, newest first
        self.delay = torch.full((n,), 13, dtype=torch.long, device=dev)     # physics steps: 52 ms (at most 20)

    def place(self, ids, qpos, command):
        """Put worlds `ids` at rest in `qpos`, holding `command`."""
        self.mask_t = warp.to_torch(self.mask)
        self.mask_t[:] = False
        self.mask_t[ids] = True
        mjw.reset_data(self.M, self.D, reset=self.mask)
        self.qpos[ids] = qpos
        self.command[ids] = self.sent[:, ids] = command
        self.ctrl[ids] = command

    def next_command(self, action):
        """Torch version of common.next_command."""
        t = self.tab
        a = action.clamp(-1, 1).reshape(self.n, 4, 3)

        def scale(x, x0, lo, hi):
            return x0 + torch.where(x >= 0, x * (hi - x0), x * (x0 - lo))
        hip = scale(a[..., 0], t["hip0"], t["hip_lo"], t["hip_hi"])
        m = scale(a[..., 1], t["m0"], t["m_lo"], t["m_hi"])
        w = scale(a[..., 2], t["w0"], t["w_lo"], t["w_hi"])
        goal = torch.zeros(self.n, 12, device=dev)
        goal[:, HIP], goal[:, FRONT], goal[:, REAR] = hip, m + w, m - w
        d = torch.clamp(goal, t["servo_lo"], t["servo_hi"]) - self.command
        lim = RATE * DT
        k = (lim / torch.maximum(d[:, FRONT].abs(), d[:, REAR].abs()).clamp_min(1e-9)).clamp_max(1)
        out = self.command.clone()
        out[:, HIP] += d[:, HIP].clamp(-lim, lim)
        out[:, FRONT] += k * d[:, FRONT]
        out[:, REAR] += k * d[:, REAR]
        return out

    def physics(self, command):
        """One control step (20 ms) with the new command."""
        self.command = command
        self.sent = torch.cat((command[None], self.sent[:-1]))
        world = torch.arange(self.n, device=dev)
        for k in range(self.sub):
            age = ((self.delay - k + self.sub - 1) // self.sub).clamp_min(0)    # control steps, rounded up
            self.ctrl[:] = self.sent[age, world] - self.zero_err
            mjw.step(self.M, self.D)

    def contacts(self):
        na = int(warp.to_torch(self.D.nacon)[0])
        geom = warp.to_torch(self.D.contact.geom)[:na].long()
        world = warp.to_torch(self.D.contact.worldid)[:na].long()
        touch = (warp.to_torch(self.D.contact.dist)[:na] <= 0) & ((geom == self.floor).any(1))
        other = torch.where(geom[:, 0] == self.floor, geom[:, 1], geom[:, 0])[touch]
        world = world[touch]
        toe = self.is_toe[other]
        toes = torch.zeros(self.n, 4, device=dev)
        toes[world[toe], self.toe_col[other[toe]]] = 1
        body = torch.zeros(self.n, dtype=torch.bool, device=dev)
        body[world[~toe]] = True
        return toes, body


def vary(sim, r, k):
    """Give the worlds of `sim` k different robots (world i is robot i % k), around the measured one."""
    m = sim.m
    tile = lambda a: np.tile(a, (sim.n // k,) + (1,) * (a.ndim - 1)).astype(np.float32)
    put = lambda a, dtype: warp.array(tile(a), dtype=dtype, device=dev)
    u = lambda name, s=1: r.uniform(*SPREAD[name], (k, s))
    base, vid = sim.base, sim.vid.cpu().numpy()
    mass = u("mass")
    ipos = np.repeat(m.body_ipos[None], k, 0)
    ipos[:, base] += r.uniform(-1, 1, (k, 3)) * SPREAD["com"] * m.body_mass.sum() / m.body_mass[base]
    fric = np.repeat(m.geom_friction[None], k, 0)
    fric[..., 0] *= u("friction")
    each = u("servo", 12)
    stall, kp = u("stall") * each, u("kp") * each
    gain = np.repeat(m.actuator_gainprm[None], k, 0)
    bias = np.repeat(m.actuator_biasprm[None], k, 0)
    gain[..., 0], bias[..., 1] = kp, -kp
    damp = np.repeat(m.dof_damping[None], k, 0)
    damp[:, vid] = stall / u("speed")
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
    sim.delay[:] = T(tile(r.integers(*SPREAD["delay"], k, endpoint=True)), torch.long)
    sim.zero_err[:] = T(tile(np.radians(SPREAD["angle"]) * r.standard_normal((k, 12))))


def make_falls(per_kind, seed):
    """Drop the robot with powered servos holding a random pose -> (qpos, command) per kind."""
    g = torch.Generator(device=dev).manual_seed(seed)
    n = 4 * per_kind * 2
    sim = Sim(n)
    rand = lambda lo, hi, *s: lo + (hi - lo) * torch.rand(s, device=dev, generator=g)
    kind = torch.arange(4, device=dev).repeat_interleave(n // 4)        # belly, left, right, back
    roll = T([0, -np.pi / 2, np.pi / 2, np.pi])[kind] + rand(-0.3, 0.3, n)
    pitch, yaw = rand(-0.2, 0.2, n), rand(-3.14, 3.14, n)
    cr, sr, cp, sp, cy, sy = (f(x / 2) for x in (roll, pitch, yaw) for f in (torch.cos, torch.sin))
    quat = torch.stack((cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                        cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy), 1)
    qpos = sim.stand_qpos.repeat(n, 1)
    qpos[:, 2], qpos[:, 3:7] = 0.16, quat
    sim.place(torch.arange(n, device=dev), qpos, sim.stand.repeat(n, 1))
    pose = rand(-1, 1, n, 4, 3) * T([0.3, 0.6, 0.4])            # random hip, V opening, V swing
    for _ in range(100):                                        # 2 s: move there while falling
        sim.physics(sim.next_command(pose.reshape(n, 12)))
    q = sim.qpos.clone()
    up, left = up_z(q), left_z(q)
    ok = torch.stack((up > 0.7, left < -0.7, left > 0.7, up < -0.7))
    ok &= torch.isfinite(q).all(1) & (sim.qvel.abs().amax(1) < 5)
    stand_q = sim.stand_qpos.repeat(per_kind, 1)
    pools, cmds, found = [stand_q], [sim.stand.repeat(per_kind, 1)], [per_kind]
    for i in range(4):
        ids = (ok[i] & (kind == i)).nonzero().squeeze(1)
        if not len(ids):
            raise RuntimeError(f"no '{KINDS[i + 1]}' fall state generated")
        found.append(len(ids))
        ids = ids[torch.arange(per_kind, device=dev) % len(ids)]
        pools.append(q[ids])
        cmds.append(sim.command[ids].clone())
    print("fall states:", {k: min(f, per_kind) for k, f in zip(KINDS, found)}, flush=True)
    return torch.stack(pools), torch.stack(cmds)


class Env(Sim):
    def __init__(self, n, pool=256, seed=1, kinds=None, randomize=True):
        self.pool, self.pool_cmd = make_falls(pool, seed)
        super().__init__(n)
        self.randomize_on = randomize
        if randomize:
            vary(self, np.random.default_rng(seed), n)      # its own physics for every robot, kept for the whole training
        probs = PROBS if kinds is None else [float(k in kinds) for k in KINDS]
        self.probs = T(probs)
        z = lambda *s, **k: torch.zeros(s, device=dev, **k)
        self.gyro_bias, self.up_est, self.frames = z(n, 3), z(n, 3), z(n, HISTORY, 30)
        self.t, self.stable, self.kind = (z(n, dtype=torch.long) for _ in range(3))
        self.next_push = z(n)
        self.length = round(6.0 / DT)
        self.reset(torch.ones(n, dtype=torch.bool, device=dev))

    def sense(self):
        s = warp.to_torch(self.D.sensordata)
        acc = s[:, self.acc_adr:self.acc_adr + 3] / 9.81 + 0.03 * torch.randn(self.n, 3, device=dev)
        gyro = s[:, self.gyro_adr:self.gyro_adr + 3] + self.gyro_bias + 0.05 * torch.randn(self.n, 3, device=dev)
        q = self.qpos[:, self.qid] + self.zero_err + 0.008 * torch.randn(self.n, 12, device=dev)
        step = float(np.radians(M.UNIT))
        return acc, gyro, torch.round(q / step) * step

    def tilt(self, acc, gyro):
        """Torch version of common.Tilt.update."""
        u = self.up_est
        speed = gyro.norm(dim=1, keepdim=True)
        k = -gyro / speed.clamp_min(1e-9)
        a = speed * DT
        u = u * a.cos() + torch.linalg.cross(k, u) * a.sin() + k * (k * u).sum(1, keepdim=True) * (1 - a.cos())
        n = acc.norm(dim=1, keepdim=True)
        u = torch.where((n > 0.8) & (n < 1.2), 0.98 * u + 0.02 * acc / n.clamp_min(1e-6), u)
        self.up_est = u / u.norm(dim=1, keepdim=True)

    def reset(self, mask):
        ids = mask.nonzero().squeeze(1)
        if not len(ids):
            return
        k = len(ids)
        kind = torch.multinomial(self.probs, k, replacement=True)
        self.kind[ids] = kind
        j = torch.randint(self.pool.shape[1], (k,), device=dev)
        self.place(ids, self.pool[kind, j], self.pool_cmd[kind, j])
        noise = 1.0 if self.randomize_on else 0.0
        self.gyro_bias[ids] = noise * 0.03 * torch.randn(k, 3, device=dev)
        self.zero_err[ids] = noise * float(np.radians(SPREAD["angle"])) * torch.randn(k, 12, device=dev)
        if self.randomize_on:
            lo, hi = SPREAD["delay"]
            self.delay[ids] = torch.randint(lo, hi + 1, (k,), device=dev)
        self.t[ids] = 0
        self.stable[ids] = 0
        self.next_push[ids] = 1.5 + 2.0 * torch.rand(k, device=dev)
        mjw.forward(self.M, self.D)
        acc, gyro, q = self.sense()
        self.up_est[ids] = acc[ids] / acc[ids].norm(dim=1, keepdim=True).clamp_min(1e-6)
        first = torch.cat((self.up_est, gyro / 10, q - self.stand, self.command - self.stand), 1)
        self.frames[ids] = first[ids, None].repeat(1, HISTORY, 1)

    def obs(self):
        return self.frames.flatten(1)

    def step(self, action, push=True):
        previous = self.command
        hit = (self.t * DT >= self.next_push) if push else torch.zeros_like(self.t, dtype=torch.bool)
        n = int(hit.sum())
        if n:
            ang = 2 * np.pi * torch.rand(n, device=dev)
            mag = 0.2 + 0.4 * torch.rand(n, device=dev)
            self.qvel[hit, :2] += torch.stack((ang.cos(), ang.sin()), 1) * mag[:, None]
            self.qvel[hit, 3:6] += (10 * torch.rand(n, 3, device=dev) - 5) * T([1.0, 0.5, 0.5])
            self.next_push[hit] += 2 + 2 * torch.rand(n, device=dev)
        self.physics(self.next_command(action))
        self.t += 1

        q = self.qpos
        up = up_z(q)
        height = (q[:, 2] / self.height0).clamp(0, 1)
        toes, body = self.contacts()
        ntoe = toes.sum(1)
        standing = (up > np.cos(np.radians(15))) & (height > 0.85) & ~body & (ntoe >= 3)
        self.stable = torch.where(standing, self.stable + 1, torch.zeros_like(self.stable))
        pose = torch.exp(-2.0 * ((q[:, self.qid] - self.stand) ** 2).mean(1))
        good = up.clamp_min(0) ** 2
        force = warp.to_torch(self.D.actuator_force)
        load = force / warp.to_torch(self.M.actuator_forcerange)[..., 1]        # 1 = all a servo can give
        reward = 0.2 * ((up + 1) / 2 + good * height + 0.6 * good * pose + 0.1 * good * ntoe
                        + 1.0 * standing + 0.6 * good * (ntoe == 4) - 0.3 * body.float()
                        - 0.15 * ((self.command - previous) ** 2).mean(1) / (RATE * DT) ** 2
                        - 0.05 * (force * self.qvel[:, self.vid]).abs().mean(1)
                        - 0.3 * (load ** 2).mean(1)                     # also when a jammed servo does not turn
                        - 0.02 * (self.qvel[:, :2] ** 2).sum(1))
        bad = ~(torch.isfinite(q).all(1) & torch.isfinite(self.qvel).all(1)) | (self.qvel.abs().amax(1) > 200)
        reward = torch.where(bad, torch.zeros_like(reward), reward)

        acc, gyro, qm = self.sense()
        self.tilt(acc, gyro)
        frame = torch.cat((self.up_est, gyro / 10, qm - self.stand, self.command - self.stand), 1)
        self.frames = torch.cat((self.frames[:, 1:], frame[:, None]), 1)
        priv = torch.cat((q[:, 2:7], self.qvel[:, :6] / 5, toes, body[:, None].float(),
                          (self.t / self.length)[:, None]), 1)          # critic only
        return (torch.nan_to_num(self.obs()), torch.nan_to_num(priv), reward, bad,
                self.t >= self.length, self.stable * DT >= 1.0)


class MotionEnv(Env):
    """The policy only corrects a reference motion chosen from the IMU (common.Supervisor, batched)."""

    def __init__(self, n, motions, **kw):
        z = np.load(motions)
        self.plen = int(z["plen"])
        self.seq = torch.zeros(3, *z["left_x1.0"].shape, device=dev)
        self.seq[1], self.seq[2] = T(z["left_x1.0"]), T(z["right_x1.0"])
        self.motion_len = self.seq.shape[1] * self.plen
        self.mode, self.clock = (torch.zeros(n, dtype=torch.long, device=dev) for _ in range(2))
        self.ever = torch.zeros(n, dtype=torch.bool, device=dev)
        super().__init__(n, **kw)
        self.length = round(8.0 / DT)

    def base_action(self):
        i = (self.clock // self.plen).clamp_max(self.seq.shape[1] - 1)
        return torch.where((self.mode > 0)[:, None], self.seq[self.mode, i], torch.zeros(self.n, 12, device=dev))

    def obs(self):
        flags = torch.stack((self.mode == 1, self.mode == 2,
                             (self.clock / self.motion_len).clamp_max(1)), 1).float()
        return torch.cat((self.frames.flatten(1), flags, self.base_action()), 1)

    def reset(self, mask):
        self.mode[mask] = 0
        self.clock[mask] = 0
        self.ever[mask] = False
        super().reset(mask)

    def step(self, action, push=True):
        res = action.clamp(-1, 1)
        _, priv, reward, bad, timeout, success = super().step(self.base_action() + RESIDUAL * res, push)
        reward = reward - 0.01 * (res ** 2).mean(1)
        self.ever |= success
        self.clock += 1
        done = (self.mode > 0) & (self.clock >= self.motion_len)
        self.mode[done], self.clock[done] = 0, 0
        y = self.up_est[:, 1]
        go = (self.mode == 0) & (self.clock >= 25) & (y.abs() > 0.6)
        self.mode = torch.where(go, torch.where(y < 0, 1, 2), self.mode)
        self.clock = torch.where(go, 0, self.clock)
        return torch.nan_to_num(self.obs()), priv, reward, bad, timeout, self.ever
