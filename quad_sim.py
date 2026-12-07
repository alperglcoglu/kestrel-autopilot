"""
Quadrotor 6-DOF simülasyonu + cascaded attitude kontrol (Adım 1)

Yapı (aşağıdan yukarı):
  Motor modeli (1. derece gecikme + doyum)
  -> Mixer (thrust + 3 tork  ->  4 motor kuvveti)
  -> Rate kontrol   (PID, 1000 Hz)  : açısal hız setpoint'ini tutar
  -> Attitude kontrol (P, 250 Hz)   : açı setpoint'ini tutar, rate setpoint üretir
  -> Altitude kontrol (PID, 250 Hz) : irtifayı tutar, toplam thrust üretir

Eksen takımı: Dünya ENU benzeri (z yukarı), gövde x ileri, y sol, z yukarı.
Yönelim quaternion ile tutuluyor (Euler'in gimbal-lock sorunu olmasın diye).

Çalıştır:  python quad_sim.py      (numpy + matplotlib gerekir)
"""

import numpy as np
import matplotlib.pyplot as plt

# ----------------------------------------------------------------------------
# Quaternion yardımcıları  (q = [w, x, y, z])
# ----------------------------------------------------------------------------
def q_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2,
    ])

def q_conj(q):
    return np.array([q[0], -q[1], -q[2], -q[3]])

def q_to_R(q):
    """Gövde -> dünya dönüşüm matrisi."""
    w, x, y, z = q
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - w*z),     2*(x*z + w*y)],
        [2*(x*y + w*z),     1 - 2*(x*x + z*z), 2*(y*z - w*x)],
        [2*(x*z - w*y),     2*(y*z + w*x),     1 - 2*(x*x + y*y)],
    ])

def euler_to_q(roll, pitch, yaw):
    cr, sr = np.cos(roll/2), np.sin(roll/2)
    cp, sp = np.cos(pitch/2), np.sin(pitch/2)
    cy, sy = np.cos(yaw/2), np.sin(yaw/2)
    return np.array([
        cr*cp*cy + sr*sp*sy,
        sr*cp*cy - cr*sp*sy,
        cr*sp*cy + sr*cp*sy,
        cr*cp*sy - sr*sp*cy,
    ])

def q_to_euler(q):
    w, x, y, z = q
    roll = np.arctan2(2*(w*x + y*z), 1 - 2*(x*x + y*y))
    pitch = np.arcsin(np.clip(2*(w*y - z*x), -1, 1))
    yaw = np.arctan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
    return np.array([roll, pitch, yaw])


# ----------------------------------------------------------------------------
# Fiziksel parametreler (~1 kg'lık 450 sınıfı quad)
# ----------------------------------------------------------------------------
class Params:
    g = 9.81
    m = 1.0                                   # kg
    I = np.diag([0.0110, 0.0110, 0.0210])     # kg m^2
    L = 0.225                                 # motor - merkez mesafesi (m)
    k_yaw = 0.016                             # yaw tork / thrust oranı (m) = km/kf
    tau_motor = 0.02                          # motor zaman sabiti (s)
    f_max = 6.0                               # tek motor max thrust (N) -> T/W ≈ 2.4
    drag = 0.1                                # basit doğrusal sürtünme (1/s)


# ----------------------------------------------------------------------------
# Mixer: X konfigürasyonu (PX4 numaralandırması)
#   M3 (ön-sol, CW)   M1 (ön-sağ, CCW)
#             \  x↑  /
#              \    /
#              /    \
#   M2 (arka-sol, CCW) M4 (arka-sağ, CW)
# ----------------------------------------------------------------------------
def build_mixer(p):
    d = p.L / np.sqrt(2)
    # (x, y) konumları ve yaw tork işareti (CCW dönen pervane gövdeye CW tork verir -> -1)
    motors = [
        ( d, -d, -1),   # M1 ön-sağ
        (-d,  d, -1),   # M2 arka-sol
        ( d,  d, +1),   # M3 ön-sol
        (-d, -d, +1),   # M4 arka-sağ
    ]
    # B @ f = [T, tau_x, tau_y, tau_z]
    B = np.zeros((4, 4))
    for i, (x, y, s) in enumerate(motors):
        B[0, i] = 1.0          # toplam thrust
        B[1, i] = y            # roll torku  = y * f
        B[2, i] = -x           # pitch torku = -x * f
        B[3, i] = s * p.k_yaw  # yaw torku
    return B, np.linalg.inv(B)


# ----------------------------------------------------------------------------
# Quadrotor dinamiği
# ----------------------------------------------------------------------------
class Quadrotor:
    def __init__(self, p):
        self.p = p
        self.B, _ = build_mixer(p)
        self.pos = np.zeros(3)
        self.vel = np.zeros(3)
        self.q = np.array([1.0, 0, 0, 0])
        self.w = np.zeros(3)          # gövde açısal hız (rad/s)
        self.f = np.zeros(4)          # gerçek motor kuvvetleri

    def step(self, f_cmd, dt, ext_torque=np.zeros(3)):
        p = self.p
        # Motor: 1. derece gecikme + doyum
        f_cmd = np.clip(f_cmd, 0, p.f_max)
        self.f += (f_cmd - self.f) * dt / p.tau_motor

        wrench = self.B @ self.f
        T, tau = wrench[0], wrench[1:] + ext_torque

        # Öteleme (dünya ekseninde)
        R = q_to_R(self.q)
        acc = R @ np.array([0, 0, T]) / p.m - np.array([0, 0, p.g]) - p.drag * self.vel
        self.vel += acc * dt
        self.pos += self.vel * dt
        if self.pos[2] < 0:                       # yer
            self.pos[2] = 0
            self.vel[2] = max(self.vel[2], 0)

        # Dönme (gövde ekseninde) - Euler denklemi
        w_dot = np.linalg.solve(p.I, tau - np.cross(self.w, p.I @ self.w))
        self.w += w_dot * dt
        self.q += 0.5 * q_mul(self.q, np.r_[0, self.w]) * dt
        self.q /= np.linalg.norm(self.q)


# ----------------------------------------------------------------------------
# Kontrolcüler
# ----------------------------------------------------------------------------
class PID:
    """Türevi ölçüm üzerinden alan, anti-windup'lı PID (vektör de olabilir)."""
    def __init__(self, kp, ki, kd, i_lim):
        self.kp, self.ki, self.kd = map(np.asarray, (kp, ki, kd))
        self.i_lim = i_lim
        self.integ = None
        self.prev_meas = None

    def update(self, sp, meas, dt):
        err = sp - meas
        if self.integ is None:
            self.integ = np.zeros_like(err)
            self.prev_meas = meas.copy() if hasattr(meas, "copy") else meas
        self.integ = np.clip(self.integ + err * dt, -self.i_lim, self.i_lim)
        d_meas = (meas - self.prev_meas) / dt
        self.prev_meas = meas.copy() if hasattr(meas, "copy") else meas
        return self.kp * err + self.ki * self.integ - self.kd * d_meas


class RateController:
    """Açısal hız döngüsü. Çıkış açısal ivme cinsinden, inertia ile torka çevriliyor."""
    def __init__(self, p):
        self.I = p.I
        self.pid = PID(kp=[18, 18, 8], ki=[8, 8, 2], kd=[0.25, 0.25, 0.0], i_lim=0.5)

    def update(self, rate_sp, rate, dt):
        ang_acc = self.pid.update(rate_sp, rate, dt)
        return self.I @ ang_acc


class AttitudeController:
    """Quaternion hata tabanlı P kontrol -> rate setpoint."""
    def __init__(self):
        self.kp = np.array([6.5, 6.5, 2.8])
        self.rate_lim = np.radians([220, 220, 120])

    def update(self, q_sp, q):
        q_err = q_mul(q_conj(q), q_sp)            # gövde ekseninde hata
        if q_err[0] < 0:                          # kısa yoldan dön
            q_err = -q_err
        rate_sp = 2 * self.kp * q_err[1:]
        return np.clip(rate_sp, -self.rate_lim, self.rate_lim)


class AltitudeController:
    def __init__(self, p):
        self.p = p
        self.pid = PID(kp=4.0, ki=1.0, kd=3.0, i_lim=2.0)

    def update(self, z_sp, z, q, dt):
        acc_cmd = self.pid.update(z_sp, z, dt)
        R = q_to_R(q)
        tilt = max(R[2, 2], 0.5)                  # eğilince thrust'ın dikey bileşeni azalır
        return self.p.m * (self.p.g + acc_cmd) / tilt


# ----------------------------------------------------------------------------
# Senaryo: setpoint profili
# ----------------------------------------------------------------------------
def setpoints(t):
    z_sp = 1.0 if t > 0.5 else 0.0
    roll = np.radians(15) if 3.0 <= t < 4.0 else 0.0
    pitch = np.radians(-10) if 5.0 <= t < 6.0 else 0.0
    yaw = np.radians(45) if t >= 7.0 else 0.0
    return z_sp, np.array([roll, pitch, yaw])


def disturbance(t):
    """t=9 s'de 0.1 s'lik roll darbesi (rüzgar / çarpma benzeri)."""
    return np.array([0.15, 0, 0]) if 9.0 <= t < 9.1 else np.zeros(3)


# ----------------------------------------------------------------------------
# Ana döngü
# ----------------------------------------------------------------------------
def run(T_end=11.0, dt=0.001, att_div=4):
    p = Params()
    quad = Quadrotor(p)
    _, B_inv = build_mixer(p)
    rate_ctrl = RateController(p)
    att_ctrl = AttitudeController()
    alt_ctrl = AltitudeController(p)

    rate_sp = np.zeros(3)
    thrust = 0.0
    log = {k: [] for k in ["t", "pos", "q", "eul", "eul_sp", "w", "w_sp", "f"]}

    n = int(T_end / dt)
    for k in range(n):
        t = k * dt
        z_sp, eul_sp = setpoints(t)

        # Dış döngüler 250 Hz
        if k % att_div == 0:
            thrust = alt_ctrl.update(z_sp, quad.pos[2], quad.q, dt * att_div)
            rate_sp = att_ctrl.update(euler_to_q(*eul_sp), quad.q)

        # İç döngü 1000 Hz
        tau = rate_ctrl.update(rate_sp, quad.w, dt)
        f_cmd = B_inv @ np.r_[thrust, tau]
        quad.step(f_cmd, dt, disturbance(t))

        log["t"].append(t)
        log["pos"].append(quad.pos.copy())
        log["q"].append(quad.q.copy())
        log["eul"].append(q_to_euler(quad.q))
        log["eul_sp"].append(eul_sp)
        log["w"].append(quad.w.copy())
        log["w_sp"].append(rate_sp.copy())
        log["f"].append(quad.f.copy())

    return {k: np.array(v) for k, v in log.items()}


def step_metrics(t, y, y_sp, t0, t1):
    """Basamak yanıtı: %90'a çıkış süresi ve aşım."""
    m = (t >= t0) & (t < t1)
    tt, yy, target = t[m] - t0, y[m], float(y_sp[m][0])
    rise = tt[np.argmax(yy >= 0.9 * target)] if np.any(yy >= 0.9 * target) else np.nan
    overshoot = (yy.max() - target) / target * 100
    return rise, overshoot


def export_json(log, fname="quad_log.json", hz=50):
    """3D görüntüleyici için log'u 50 Hz'e seyreltip JSON'a yazar.
    Her satır: [t, x, y, z, qw, qx, qy, qz, f1..f4, roll, pitch, yaw, roll_sp, pitch_sp, yaw_sp] (açılar °)."""
    import json
    dt = log["t"][1] - log["t"][0]
    step = max(1, int(round(1 / (hz * dt))))
    rows = []
    for i in range(0, len(log["t"]), step):
        r = [log["t"][i], *log["pos"][i], *log["q"][i], *log["f"][i],
             *np.degrees(log["eul"][i]), *np.degrees(log["eul_sp"][i])]
        rows.append([round(float(v), 4) for v in r])
    with open(fname, "w") as fh:
        json.dump({"cols": "t x y z qw qx qy qz f1 f2 f3 f4 roll pitch yaw roll_sp pitch_sp yaw_sp",
                   "f_max": Params.f_max, "rows": rows}, fh, separators=(",", ":"))
    return fname


def plot(log, fname="quad_sim.png"):
    t = log["t"]
    deg = np.degrees
    fig, ax = plt.subplots(4, 1, figsize=(10, 11), sharex=True)

    ax[0].plot(t, log["pos"][:, 2], label="z")
    ax[0].plot(t, log["pos"][:, 0], label="x (drift)")
    ax[0].plot(t, log["pos"][:, 1], label="y (drift)")
    ax[0].set_ylabel("Konum (m)")
    ax[0].legend(loc="upper left")

    names = ["roll", "pitch", "yaw"]
    for i, c in enumerate(["C0", "C1", "C2"]):
        ax[1].plot(t, deg(log["eul"][:, i]), c, label=names[i])
        ax[1].plot(t, deg(log["eul_sp"][:, i]), c + "--", alpha=0.6)
    ax[1].set_ylabel("Açı (°)  [kesikli = setpoint]")
    ax[1].legend(loc="upper left")

    for i, c in enumerate(["C0", "C1", "C2"]):
        ax[2].plot(t, deg(log["w"][:, i]), c, label=names[i] + " rate")
        ax[2].plot(t, deg(log["w_sp"][:, i]), c + "--", alpha=0.6)
    ax[2].set_ylabel("Açısal hız (°/s)")
    ax[2].legend(loc="upper left")

    for i in range(4):
        ax[3].plot(t, log["f"][:, i], label=f"M{i+1}")
    ax[3].set_ylabel("Motor kuvveti (N)")
    ax[3].set_xlabel("Zaman (s)")
    ax[3].legend(loc="upper left", ncol=4)

    for a in ax:
        a.grid(alpha=0.3)
        a.axvline(9.0, color="r", alpha=0.25, lw=4)  # bozucu darbe
    fig.suptitle("Quadrotor: altitude + attitude + rate kontrol (kırmızı şerit = darbe)")
    fig.tight_layout()
    fig.savefig(fname, dpi=120)
    return fname


if __name__ == "__main__":
    log = run()
    t = log["t"]
    r_rise, r_os = step_metrics(t, log["eul"][:, 0], log["eul_sp"][:, 0], 3.0, 4.0)
    p_rise, p_os = step_metrics(t, -log["eul"][:, 1], -log["eul_sp"][:, 1], 5.0, 6.0)
    y_rise, y_os = step_metrics(t, log["eul"][:, 2], log["eul_sp"][:, 2], 7.0, 11.0)
    z_rise, z_os = step_metrics(t, log["pos"][:, 2], np.full_like(t, 1.0), 0.5, 3.0)
    print(f"Irtifa 1 m : rise {z_rise*1000:5.0f} ms, aşım {z_os:5.1f} %")
    print(f"Roll 15°   : rise {r_rise*1000:5.0f} ms, aşım {r_os:5.1f} %")
    print(f"Pitch -10° : rise {p_rise*1000:5.0f} ms, aşım {p_os:5.1f} %")
    print(f"Yaw 45°    : rise {y_rise*1000:5.0f} ms, aşım {y_os:5.1f} %")
    print("Grafik:", plot(log))
    print("3D görüntüleyici için:", export_json(log))
