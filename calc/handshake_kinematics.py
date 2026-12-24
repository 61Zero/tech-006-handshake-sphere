# SPDX-License-Identifier: CC-BY-4.0
# Tech-006 Handshake-Sphere | Open math core (61Zero Laboratory)
import numpy as np

EPS = 1e-9

def q_norm(q):
    q = np.asarray(q, dtype=float)
    n = np.linalg.norm(q)
    if n < EPS:
        raise ValueError("zero quaternion")
    return q / n

def q_conj(q):
    w, x, y, z = q
    return np.array([w, -x, -y, -z], dtype=float)

def q_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw
    ], dtype=float)

def rotate_vec(q, v):
    q = q_norm(q)
    v = np.asarray(v, dtype=float)
    qv = np.array([0.0, v[0], v[1], v[2]], dtype=float)
    return q_mul(q_mul(q, qv), q_conj(q))[1:]

def relative_quaternion(q_base, q_wrist):
    return q_norm(q_mul(q_conj(q_norm(q_base)), q_norm(q_wrist)))

def hand_vector_in_base(q_base, q_wrist, u_hand_wrist=(0.0, 0.0, 1.0)):
    q_rel = relative_quaternion(q_base, q_wrist)
    u = rotate_vec(q_rel, u_hand_wrist)
    n = np.linalg.norm(u)
    if n < EPS:
        raise ValueError("hand vector collapsed")
    return u / n

def alpha_trust(G, jerk_rad_s3, G0=2.5, kG=0.25, kJ=1e-4):
    g_term = max(0.0, float(G) - G0)
    j_term = float(jerk_rad_s3)
    return float(np.clip(np.exp(-kG * g_term * g_term - kJ * j_term * j_term), 0.0, 1.0))

def blend_command(u_hand, v_ai, alpha):
    u_hand = np.asarray(u_hand, dtype=float)
    v_ai = np.asarray(v_ai, dtype=float)
    alpha = float(np.clip(alpha, 0.0, 1.0))
    v = alpha * u_hand + (1.0 - alpha) * v_ai
    n = np.linalg.norm(v)
    if n >= EPS:
        return v / n
    n_ai = np.linalg.norm(v_ai)
    return v_ai / n_ai if n_ai >= EPS else np.array([0.0, 0.0, 1.0], dtype=float)

def sector_masses(v_cmd, mdot_total, u_neutral=(0.0, 0.0, 1.0), delta_max_deg=15.0, theta0_deg=10.0, authority_frac=0.04, base_frac=0.5, n_sectors=6):
    if mdot_total <= 0:
        raise ValueError("mdot_total must be positive")
    v_cmd = v_cmd / max(np.linalg.norm(v_cmd), EPS)
    u_neutral = u_neutral / max(np.linalg.norm(u_neutral), EPS)
    theta = np.arccos(float(np.clip(np.dot(v_cmd, u_neutral), -1.0, 1.0)))
    delta_max = max(np.deg2rad(delta_max_deg), EPS)
    delta = delta_max * np.tanh(theta / max(np.deg2rad(theta0_deg), EPS))
    psi = np.arctan2(v_cmd[1], v_cmd[0])

    total_budget = authority_frac * mdot_total
    m_base = (base_frac * total_budget) / n_sectors
    delta_m = (total_budget - base_frac * total_budget) * (delta / delta_max)

    weights = np.array([max(0.0, np.cos(psi - 2.0 * np.pi * i / n_sectors)) for i in range(n_sectors)])
    sw = weights.sum()
    if sw < EPS:
        weights[int(np.round(psi / (2.0 * np.pi / n_sectors))) % n_sectors] = 1.0
        sw = 1.0

    masses = m_base + delta_m * weights / sw
    total = float(masses.sum())
    if total > total_budget:
        masses *= total_budget / total
        total = total_budget
    return {"delta_deg": float(np.rad2deg(delta)), "psi_deg": float(np.rad2deg(psi)), "masses": np.round(masses, 6), "authority_frac": round(total / mdot_total, 5)}

class AuthorityFSM:
    def __init__(self, u_neutral=(0.0, 0.0, 1.0), delta_max_deg=15.0, G0=2.5, hyst_G=0.5, ramp_rate=2.0, dwell_s=0.30, w_min=0.087, w_max=0.785):
        self.state = "PILOT"
        self.alpha_cur = 1.0
        u_n = np.asarray(u_neutral, dtype=float)
        self.u_neutral = u_n / max(np.linalg.norm(u_n), EPS)
        self.last_safe_vec = self.u_neutral.copy()
        self.delta_max_rad = np.deg2rad(delta_max_deg)
        self.G0, self.G_recover = G0, G0 - hyst_G
        self.ramp_rate, self.dwell_s = ramp_rate, dwell_s
        self.w_min, self.w_max, self.recover_timer = w_min, w_max, 0.0

    def step(self, dt, u_hand, G, jerk_rad_s3, omega_hand, imu_ok=True):
        if not imu_ok:
            self.state, self.alpha_cur, self.recover_timer = "HOLD", 0.0, 0.0
            return self.last_safe_vec, self.alpha_cur, self.state

        a_raw = alpha_trust(G, jerk_rad_s3, G0=self.G0)
        da = np.clip(a_raw - self.alpha_cur, -self.ramp_rate * dt, self.ramp_rate * dt)
        self.alpha_cur = float(np.clip(self.alpha_cur + da, 0.0, 1.0))

        if self.state == "HOLD":
            in_win = (G < self.G_recover) and (self.w_min < omega_hand < self.w_max)
            self.recover_timer = (self.recover_timer + dt) if in_win else 0.0
            if self.recover_timer >= self.dwell_s and a_raw > 0.25:
                self.state = "ASSIST"
            else:
                self.alpha_cur = 0.0
        else:
            if a_raw < 0.25:
                self.state, self.alpha_cur, self.recover_timer = "HOLD", 0.0, 0.0
            elif self.alpha_cur <= 0.75:
                self.state = "ASSIST"
            else:
                self.state = "PILOT"
                u_unit = u_hand / max(np.linalg.norm(u_hand), EPS)
                if np.arccos(float(np.clip(np.dot(u_unit, self.u_neutral), -1.0, 1.0))) <= self.delta_max_rad:
                    self.last_safe_vec = u_unit

        return blend_command(u_hand, self.last_safe_vec, self.alpha_cur), self.alpha_cur, self.state

if __name__ == "__main__":
    fsm = AuthorityFSM()
    u = hand_vector_in_base([1, 0, 0, 0], [np.cos(np.deg2rad(5)), 0, np.sin(np.deg2rad(5)), 0])
    print("Normal:", fsm.step(0.01, u, 1.0, 0.5, 0.2)[1:])
    print("G-spike:", fsm.step(0.01, u, 6.0, 50.0, 0.2)[1:])
    for _ in range(35):
        res = fsm.step(0.01, u, 1.2, 0.5, 0.2)
    print("Recovery:", round(res[1], 3), res[2])
