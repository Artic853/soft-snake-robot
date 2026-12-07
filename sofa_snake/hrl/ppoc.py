"""
Proximal Policy Option-Critic (PPOC; Klissarov, Bacon, Harb & Precup 2017), the layer-4
learning brain used by Liu, Onal & Fu (2023) for their CPG-regulated soft snake.

Options = gait frequencies.  Each option w has
    an intra-option policy   pi_w(steer | s)   Gaussian, steer in [-1, 1]  (fast: every decision)
    a termination function   beta_w(s)          probability of ending w     (slow: multi-step)
and a policy over options pi_O(w | s) picks the next option when one ends.  A critic
estimates Q_O(s, w); V(s) = sum_w pi_O(w|s) Q_O(s, w).

Updates on a batch of on-policy steps (PPO style, several epochs of minibatches):
    critic        (Q_O(s_t, w_t) - G_t)^2,   G_t from GAE(lambda) on the option-value
                  targets  U(s', w) = (1 - beta_w(s')) Q_O(s', w) + beta_w(s') V(s')
    intra-option  PPO clipped surrogate with advantage A_t = G_t - Q_O(s_t, w_t)
    termination   beta_w(s_{t+1}) (Q_O(s_{t+1}, w) - V(s_{t+1}) + xi), minimised:
                  end an option when it is worse than average (xi = deliberation cost,
                  which makes options last)
    over options  PPO clipped surrogate on steps where a new option was chosen, with
                  advantage Q_O(s, w) - V(s)
plus entropy bonuses on pi_w and pi_O.

The network is small (two 64-unit layers, shared trunk) because the observation is 20
numbers.  `bc_init` pre-trains the steering means on a line-of-sight prior so learning
starts from a policy that already points at the goal.
"""
import math
import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F


class OptionCritic(nn.Module):
    def __init__(self, obs_dim=20, n_opt=3, hidden=64):
        super().__init__()
        self.n_opt = n_opt
        self.trunk = nn.Sequential(nn.Linear(obs_dim, hidden), nn.Tanh(), nn.Linear(hidden, hidden), nn.Tanh())
        self.q = nn.Linear(hidden, n_opt)              # Q_O(s, w)
        self.pi_o = nn.Linear(hidden, n_opt)           # logits of pi_O(w | s)
        self.beta = nn.Linear(hidden, n_opt)           # termination logits
        self.mu = nn.Linear(hidden, n_opt)             # intra-option steering means (pre-tanh)
        self.log_std = nn.Parameter(torch.full((n_opt,), -0.7))
        nn.init.zeros_(self.mu.weight); nn.init.zeros_(self.mu.bias)
        nn.init.constant_(self.beta.bias, -1.5)        # start with options lasting ~5 decisions

    def forward(self, obs):
        h = self.trunk(obs)
        return dict(q=self.q(h), logits=self.pi_o(h), beta=torch.sigmoid(self.beta(h)), mu=torch.tanh(self.mu(h)))

    def dist(self, out, w):
        mu = out["mu"].gather(1, w[:, None]).squeeze(1)
        std = self.log_std.exp()[w]
        return torch.distributions.Normal(mu, std)


class PPOC:
    def __init__(self, obs_dim=20, n_opt=3, lr=3e-4, gamma=0.99, lam=0.95, clip=0.2, xi=0.01,
                 ent_pi=0.005, ent_o=0.01, epochs=6, minibatch=64, seed=0):
        torch.manual_seed(seed)
        self.net = OptionCritic(obs_dim, n_opt)
        self.opt = torch.optim.Adam(self.net.parameters(), lr=lr)
        self.gamma, self.lam, self.clip, self.xi = gamma, lam, clip, xi
        self.ent_pi, self.ent_o, self.epochs, self.minibatch = ent_pi, ent_o, epochs, minibatch
        self.n_opt = n_opt
        self.rng = np.random.default_rng(seed)

    # ------------------------------------------------------------------ acting
    @torch.no_grad()
    def act(self, obs, option, deterministic=False):
        """obs (20,), current option (or None at episode start).
        Returns option, steer, and the bookkeeping needed for the update."""
        o = torch.as_tensor(obs, dtype=torch.float32)[None]
        out = self.net(o)
        new = option is None
        if not new:
            b = float(out["beta"][0, option])
            new = (self.rng.random() < b) if not deterministic else b > 0.5
        logp_o = 0.0
        if new:
            pd = torch.distributions.Categorical(logits=out["logits"][0])
            option = int(out["logits"][0].argmax()) if deterministic else int(pd.sample())
            logp_o = float(pd.log_prob(torch.tensor(option)))
        d = self.net.dist(out, torch.tensor([option]))
        a = d.mean if deterministic else d.sample()
        steer = float(a.clamp(-1, 1))
        return option, steer, dict(new=new, logp_o=logp_o, logp_a=float(d.log_prob(a)), a=float(a))

    # ------------------------------------------------------------------ learning
    def update(self, batch):
        """batch: dict of numpy arrays over T steps: obs, next_obs, option, a, logp_a, new, logp_o,
        reward, done (terminated), trunc (episode cut by time: bootstrap from next_obs)"""
        to = lambda k, dt=torch.float32: torch.as_tensor(np.asarray(batch[k]), dtype=dt)
        obs, nobs = to("obs"), to("next_obs"); w = to("option", torch.long)
        a, logp_a, logp_o, new = to("a"), to("logp_a"), to("logp_o"), to("new")
        r, done, end = to("reward"), to("done"), torch.maximum(to("done"), to("trunc"))
        T = len(r)
        with torch.no_grad():
            out, nout = self.net(obs), self.net(nobs)
            q = out["q"].gather(1, w[:, None]).squeeze(1)
            pi_n = F.softmax(nout["logits"], 1)
            v_n = (pi_n * nout["q"]).sum(1)
            b_n = nout["beta"].gather(1, w[:, None]).squeeze(1)
            q_n = nout["q"].gather(1, w[:, None]).squeeze(1)
            U = (1 - b_n) * q_n + b_n * v_n                     # option-value at s'
            adv = torch.zeros(T); g = 0.0
            for t in reversed(range(T)):
                delta = r[t] + self.gamma * U[t] * (1 - done[t]) - q[t]
                g = delta + self.gamma * self.lam * (1 - end[t]) * g
                adv[t] = g
            ret = adv + q
            pi_o = F.softmax(out["logits"], 1); v = (pi_o * out["q"]).sum(1)
            adv_o = q - v
            adv_n = (adv - adv.mean()) / (adv.std() + 1e-8)
        stats = []
        idx = np.arange(T)
        for _ in range(self.epochs):
            self.rng.shuffle(idx)
            for s in range(0, T, self.minibatch):
                j = torch.as_tensor(idx[s:s + self.minibatch])
                o_, no_ = self.net(obs[j]), self.net(nobs[j])
                # critic
                qj = o_["q"].gather(1, w[j][:, None]).squeeze(1)
                l_q = F.mse_loss(qj, ret[j])
                # intra-option PPO
                d = self.net.dist(o_, w[j]); lp = d.log_prob(a[j])
                ratio = (lp - logp_a[j]).exp()
                l_pi = -torch.min(ratio * adv_n[j], ratio.clamp(1 - self.clip, 1 + self.clip) * adv_n[j]).mean()
                l_ent = -d.entropy().mean()
                # termination
                bj = no_["beta"].gather(1, w[j][:, None]).squeeze(1)
                with torch.no_grad():
                    vn = (F.softmax(no_["logits"], 1) * no_["q"]).sum(1)
                    qn = no_["q"].gather(1, w[j][:, None]).squeeze(1)
                l_beta = (bj * (qn - vn + self.xi) * (1 - done[j])).mean()
                # policy over options (only where a new option was chosen)
                m = new[j]
                pdo = torch.distributions.Categorical(logits=o_["logits"])
                lpo = pdo.log_prob(w[j])
                ro = (lpo - logp_o[j]).exp()
                ao = adv_o[j]
                l_o = -(torch.min(ro * ao, ro.clamp(1 - self.clip, 1 + self.clip) * ao) * m).sum() / m.sum().clamp(min=1)
                l_ento = -pdo.entropy().mean()
                loss = 0.5 * l_q + l_pi + self.ent_pi * l_ent + l_beta + l_o + self.ent_o * l_ento
                self.opt.zero_grad(); loss.backward()
                nn.utils.clip_grad_norm_(self.net.parameters(), 0.5); self.opt.step()
                stats.append([float(l_q), float(l_pi), float(l_beta), float(l_o)])
        st = np.mean(stats, 0)
        return dict(l_q=st[0], l_pi=st[1], l_beta=st[2], l_o=st[3], adv_mean=float(adv.mean()))

    # ------------------------------------------------------------------ prior
    def bc_init(self, steer_gain=2.0, n=20000, iters=1500, seed=0):
        """Behaviour-clone a line-of-sight steering law into every option's mean:
        steer = clip(sign * K * heading_error), i.e. ILOS without the integral term.
        The heading error comes from obs[0:2]; the other inputs are sampled broadly so
        the network learns to ignore them.  No simulation is needed."""
        from ilos import STEER_SIGN
        rng = np.random.default_rng(seed)
        err = rng.uniform(-math.pi, math.pi, n)
        X = rng.normal(0, 1, (n, 20)).astype(np.float32)
        X[:, 0], X[:, 1] = np.cos(err), np.sin(err)
        X[:, 2] = rng.uniform(0, 1.2, n)
        X[:, 17:19] = np.stack([np.cos(e) for e in [rng.uniform(-math.pi, math.pi, n)]] * 1 +
                               [np.sin(rng.uniform(-math.pi, math.pi, n))], 1)
        X[:, 19] = rng.choice([0.667, 0.0, -0.375], n)
        # ILOS: u = 0.5 + sign * 0.5 * err  ->  steer = (u - 0.5) / 0.25 = 2 * sign * err
        y = np.clip(STEER_SIGN * steer_gain * err, -0.95, 0.95).astype(np.float32)
        Xt, yt = torch.as_tensor(X), torch.as_tensor(y)
        opt = torch.optim.Adam(list(self.net.trunk.parameters()) + list(self.net.mu.parameters()), lr=3e-3)
        for _ in range(iters):
            j = torch.as_tensor(rng.integers(0, n, 512))
            mu = self.net(Xt[j])["mu"]
            loss = F.mse_loss(mu, yt[j][:, None].expand_as(mu))
            opt.zero_grad(); loss.backward(); opt.step()
        return float(loss)

    def save(self, path):
        torch.save(self.net.state_dict(), path)

    def load(self, path):
        self.net.load_state_dict(torch.load(path))
