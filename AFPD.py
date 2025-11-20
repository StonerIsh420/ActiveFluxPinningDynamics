import json
import numpy as np
import matplotlib.pyplot as plt
import argparse

# ============================================================
#  Global Simulation Parameters
# ============================================================

M = 1.0

# Classical suspension parameters
k_class = 500.0
c_class = 10.0

# Passive quantum suspension parameters
k_pin0 = 5000.0
mu_pin0 = 80.0

# Disturbance: step bump parameters
h = 0.01
tau_h = 0.01

# Default simulation resolution
DT_DEFAULT = 1e-4
T_SIM_DEFAULT = 5.0

# Active dual-input actuator limits and time constants
TAU_K = 0.002
TAU_MU = 0.03
K_MIN = 60.0
K_MAX = 3000.0
MU_MIN = 60.0
MU_MAX = 175.0

# NEW: Micro-burst damping parameters (only active t < 0.03s)
BURST_WINDOW = 0.035     # seconds
BURST_GAIN   = 80.0      # amplitude
BURST_TAU    = 0.005     # decay constant

# Default active controller parameters (center of search box)
DEFAULT_ACTIVE_PARAMS = {
    "k_base": 2900.0,
    "mu_base": 97.5,
    "gamma_x": 35.0,
    "gamma_v": 50.0,
    "eta_x": 200.0,
    "eta_v": 200.0,
    "beta_mu": 20.0,
    "kF": 0.0,
    "cF": 0.0
}

# ============================================================
#  Disturbance model
# ============================================================

def bump_accel(t: float) -> float:
    return (h / tau_h**2) * np.exp(-t / tau_h)

# ============================================================
#  Core Simulation
# ============================================================

def simulate_system(system_type: str,
                    active_params: dict | None = None,
                    dt: float = DT_DEFAULT,
                    T_sim: float = T_SIM_DEFAULT):

    N = int(T_sim / dt)
    t_axis = np.arange(N) * dt

    x = 0.0
    v = 0.0

    # State histories
    x_hist = np.zeros(N)
    a_hist = np.zeros(N)
    k_hist = np.zeros(N)
    mu_hist = np.zeros(N)

    if system_type == "active":
        if active_params is None:
            active_params = DEFAULT_ACTIVE_PARAMS

        k_base  = float(active_params["k_base"])
        mu_base = float(active_params["mu_base"])
        gamma_x = float(active_params["gamma_x"])
        gamma_v = float(active_params["gamma_v"])
        eta_x   = float(active_params["eta_x"])
        eta_v   = float(active_params["eta_v"])
        beta_mu = float(active_params["beta_mu"])
        kF      = float(active_params["kF"])
        cF      = float(active_params["cF"])

        k_pin = k_base
        mu_pin = mu_base
    else:
        k_pin = mu_pin = 0.0
        k_base = mu_base = gamma_x = gamma_v = eta_x = eta_v = beta_mu = 0.0
        kF = cF = 0.0

    for i in range(N):
        t = t_axis[i]
        y_ddot = -bump_accel(t)
        Fext = -M * y_ddot

        if system_type == "classical":
            a = (Fext - c_class * v - k_class * x) / M

        elif system_type == "passive":
            a = (Fext - mu_pin0 * v - k_pin0 * x) / M

        elif system_type == "active":

            # -----------------------------------------------
            # Nonlinear stiffness
            # -----------------------------------------------
            k_target = k_base + gamma_x * abs(x) - gamma_v * v
            k_target = np.clip(k_target, K_MIN, K_MAX)

            # -----------------------------------------------
            # Nonlinear damping μ_eff(v, x)
            # μ_eff = μ_base + (η_v|v|)/(1+β|v|) + η_x|x|
            # -----------------------------------------------
            nonlinear_v_term = eta_v * (abs(v) / (1.0 + beta_mu * abs(v)))
            mu_target = mu_base + nonlinear_v_term + eta_x * abs(x)

            # -----------------------------------------------
            # NEW: Micro-burst damping channel
            # Active only in first 0.03 seconds
            # -----------------------------------------------
            if t < BURST_WINDOW:
                burst_term = BURST_GAIN * np.exp(-t / BURST_TAU)
                mu_target += burst_term

            mu_target = np.clip(mu_target, MU_MIN, MU_MAX)

            # -----------------------------------------------
            # Injected virtual force F_inject = -kF*x - cF*v
            # -----------------------------------------------
            F_inject = -kF * x - cF * v

            # -----------------------------------------------
            # Actuator first-order dynamics
            # -----------------------------------------------
            dk  = (k_target - k_pin) / TAU_K
            dmu = (mu_target - mu_pin) / TAU_MU

            k_pin += dt * dk
            mu_pin += dt * dmu

            k_pin = np.clip(k_pin, K_MIN, K_MAX)
            mu_pin = np.clip(mu_pin, MU_MIN, MU_MAX)

            # -----------------------------------------------
            # Full acceleration with stiffness, damping, and control force
            # -----------------------------------------------
            a = (Fext + F_inject - mu_pin * v - k_pin * x) / M

            k_hist[i]  = k_pin
            mu_hist[i] = mu_pin

        else:
            raise ValueError(f"Unknown system_type: {system_type}")

        v += a * dt
        x += v * dt

        x_hist[i] = x
        a_hist[i] = a

    return t_axis, x_hist, a_hist, k_hist, mu_hist

# ============================================================
#  Metrics
# ============================================================

def metrics_strict(x, a, dt, band_frac=0.02, window=0.5):
    max_abs = float(np.max(np.abs(x)))
    band = band_frac * max_abs if max_abs != 0 else 0.0

    window_N = int(window / dt)
    Ts = None
    if window_N > 0:
        for i in range(window_N, len(x)):
            if np.all(np.abs(x[i-window_N:i]) < band):
                Ts = i * dt
                break

    Mp = float(np.max(np.abs(x)) / h)
    RMS = float(np.sqrt(np.mean(a*a)))
    Peak = float(np.max(np.abs(a)))

    return Ts, Mp, RMS, Peak

def fmt_ts(ts):
    return "None" if ts is None else f"{ts:.4f}"

# ============================================================
#  Default run
# ============================================================

def run_default():
    t_c, x_c, a_c, _, _ = simulate_system("classical")
    Ts_c, Mp_c, RMS_c, Pk_c = metrics_strict(x_c, a_c, t_c[1]-t_c[0])

    t_p, x_p, a_p, _, _ = simulate_system("passive")
    Ts_p, Mp_p, RMS_p, Pk_p = metrics_strict(x_p, a_p, t_p[1]-t_p[0])

    t_a, x_a, a_a, k_a, mu_a = simulate_system("active", DEFAULT_ACTIVE_PARAMS)
    Ts_a, Mp_a, RMS_a, Pk_a = metrics_strict(x_a, a_a, t_a[1]-t_a[0])

    print("=== Classical ===")
    print("Settling:", fmt_ts(Ts_c))
    print("Overshoot:", Mp_c)
    print("RMS:", RMS_c)
    print("Peak:", Pk_c)

    print("\n=== Passive Quantum ===")
    print("Settling:", fmt_ts(Ts_p))
    print("Overshoot:", Mp_p)
    print("RMS:", RMS_p)
    print("Peak:", Pk_p)

    print("\n=== Active Dual-Input Quantum + Burst (Default Params) ===")
    print("Settling:", fmt_ts(Ts_a))
    print("Overshoot:", Mp_a)
    print("RMS:", RMS_a)
    print("Peak:", Pk_a)

    plot_results(t_c, x_c, a_c,
                 t_p, x_p, a_p,
                 t_a, x_a, a_a,
                 k_a, mu_a,
                 "(Default + Burst)")

# ============================================================
#  Plotting
# ============================================================

def plot_results(t_c, x_c, a_c,
                 t_p, x_p, a_p,
                 t_a, x_a, a_a,
                 k_a, mu_a,
                 title_suffix=""):

    plt.figure()
    plt.plot(t_c, x_c, label="Classical")
    plt.plot(t_p, x_p, label="Passive")
    plt.plot(t_a, x_a, label="Active Dual")
    plt.title(f"Displacement Response {title_suffix}")
    plt.xlabel("Time")
    plt.ylabel("x(t)")
    plt.legend()
    plt.tight_layout()
    plt.show()

    t_zoom = 0.2
    idx_c = int(t_zoom/(t_c[1]-t_c[0]))
    idx_p = int(t_zoom/(t_p[1]-t_p[0]))
    idx_a = int(t_zoom/(t_a[1]-t_a[0]))

    plt.figure()
    plt.plot(t_c[:idx_c], a_c[:idx_c], label="Classical")
    plt.plot(t_p[:idx_p], a_p[:idx_p], label="Passive")
    plt.plot(t_a[:idx_a], a_a[:idx_a], label="Active Dual")
    plt.title(f"Acceleration (0.2s zoom) {title_suffix}")
    plt.xlabel("Time")
    plt.ylabel("a(t)")
    plt.legend()
    plt.tight_layout()
    plt.show()

    plt.figure()
    plt.plot(t_a, k_a)
    plt.title(f"Active Stiffness {title_suffix}")
    plt.xlabel("Time")
    plt.ylabel("k_pin(t)")
    plt.tight_layout()
    plt.show()

    plt.figure()
    plt.plot(t_a, mu_a)
    plt.title(f"Active Damping {title_suffix}")
    plt.xlabel("Time")
    plt.ylabel("mu_pin(t)")
    plt.tight_layout()
    plt.show()

# ============================================================
#  BO tuning placeholder (unchanged)
# ============================================================

# ============================================================
#  Bayesian Optimization Tuning (Ts-priority, expanded nonlinear search box)
#  Now includes F_inject gains kF, cF.
# ============================================================

def run_tuning():
    try:
        from skopt import gp_minimize
        from skopt.space import Real
    except ImportError as e:
        raise ImportError(
            "scikit-optimize is required for --tune mode.\n"
            "Install it with: pip install scikit-optimize"
        ) from e

    # Baseline passive metrics (for relative comparison)
    t_p, x_p, a_p, _, _ = simulate_system("passive",
                                          dt=5e-4,
                                          T_sim=T_SIM_DEFAULT)
    Ts_p, Mp_p, rms_p, _ = metrics_strict(x_p, a_p, t_p[1] - t_p[0])

    print("Passive baseline (for reference):")
    print("  Ts:", fmt_ts(Ts_p), "Mp:", Mp_p, "RMS:", rms_p)

    # Expanded nonlinear search box + force injection gains
    space = [
        Real(3000.0, 6000.0, name="k_base"),     # stiffer base allowed
        Real(  10.0,  215.0, name="mu_base"),    # tail damping authority
        Real(   0.0,   90, name="gamma_x"),    # stiffness vs |x|
        Real(  10.0,  160, name="gamma_v"),    # stiffness vs v
        Real(-200.0,  400.0, name="eta_x"),      # damping from |x|
        Real(-200.0,  400.0, name="eta_v"),      # damping from |v|
        Real(  40.0,  600.0, name="beta_mu"),    # curvature of μ(v)
        Real(-500.0, 500.0, name="kF"),          # force injection stiffness-like
        Real(-500.0, 500.0, name="cF"),          # force injection damping-like
    ]

    def objective(theta):
        (k_base, mu_base, gamma_x, gamma_v,
        eta_x, eta_v, beta_mu, kF, cF) = theta

        # ----------------------------
        # PARAMETER SAFETY CLAMPS
        # ----------------------------
        # Avoid BO driving dynamics into instability
        mu_base  = max(1.0, min(mu_base,  300.0))
        k_base   = max(100.0, min(k_base, 6000.0))
        beta_mu  = max(1.0, min(beta_mu, 200.0))

        # Very important: F_inject authority must be capped
        kF = float(np.clip(kF, -400.0, 400.0))
        cF = float(np.clip(cF, -200.0, 200.0))

        params = {
            "k_base": float(k_base),
            "mu_base": float(mu_base),
            "gamma_x": float(gamma_x),
            "gamma_v": float(gamma_v),
            "eta_x": float(eta_x),
            "eta_v": float(eta_v),
            "beta_mu": float(beta_mu),
            "kF": float(kF),
            "cF": float(cF),
        }

        dt_tune = 5e-4

        try:
            t_a, x_a, a_a, _, _ = simulate_system(
                "active",
                active_params=params,
                dt=dt_tune,
                T_sim=T_SIM_DEFAULT
            )
        except FloatingPointError:
            return 1e6

        # If any NaN in trajectory → reject
        if np.any(np.isnan(x_a)) or np.any(np.isnan(a_a)):
            return 1e6

        Ts_a, Mp_a, rms_a, _ = metrics_strict(x_a, a_a, dt_tune)

        # If never settles → reject
        if Ts_a is None or np.isnan(Ts_a):
            return 1e6

        # Relative metrics
        Ts_rel  = Ts_a  / Ts_p
        Mp_rel  = Mp_a  / Mp_p
        RMS_rel = rms_a / rms_p

        # Safety: clamp all ratios to avoid insane growth
        Ts_rel  = min(Ts_rel,  10.0)
        Mp_rel  = min(Mp_rel,  10.0)
        RMS_rel = min(RMS_rel, 10.0)

        # ---------- Ts-PRIORITY ----------
        w_Ts  = 6.0
        w_Mp  = 3.0
        w_RMS = 3.0

        J = w_Ts * Ts_rel + w_Mp * Mp_rel + w_RMS * RMS_rel

        # Soft penalties (quadratic, not cubic → avoids overflow)
        if Ts_rel > 1.0:
            J += 80.0 * (Ts_rel - 1.0)**2
        if Mp_rel > 1.0:
            J += 80.0 * (Mp_rel - 1.0)**2
        if RMS_rel > 1.0:
            J += 80.0 * (RMS_rel - 1.0)**2

        return float(J)

    res = gp_minimize(
        objective,
        space,
        n_calls=60,
        n_initial_points=15,
        random_state=42,
        acq_func="EI",
    )

    (best_k_base, best_mu_base,
     best_gamma_x, best_gamma_v,
     best_eta_x, best_eta_v,
     best_beta_mu,
     best_kF, best_cF) = res.x

    best_params = {
        "k_base": float(best_k_base),
        "mu_base": float(best_mu_base),
        "gamma_x": float(best_gamma_x),
        "gamma_v": float(best_gamma_v),
        "eta_x": float(best_eta_x),
        "eta_v": float(best_eta_v),
        "beta_mu": float(best_beta_mu),
        "kF": float(best_kF),
        "cF": float(best_cF),
    }

    print("\n=== Best Tuned Parameters (Ts-priority BO, expanded nonlinear + F_inject) ===")
    for k, v in best_params.items():
        print(f"{k}: {v}")

    # Final high-resolution simulation with best params
    t_c, x_c, a_c, _, _ = simulate_system("classical")
    Ts_c, Mp_c, rms_c, pk_c = metrics_strict(x_c, a_c, t_c[1] - t_c[0])

    t_p2, x_p2, a_p2, _, _ = simulate_system("passive")
    Ts_p2, Mp_p2, rms_p2, pk_p2 = metrics_strict(x_p2, a_p2, t_p2[1] - t_p2[0])

    t_a, x_a, a_a, k_a, mu_a = simulate_system("active", best_params)
    Ts_a, Mp_a, rms_a, pk_a = metrics_strict(x_a, a_a, t_a[1] - t_a[0])

    print("\n=== Classical (Final) ===")
    print("Settling:", fmt_ts(Ts_c))
    print("Overshoot:", Mp_c)
    print("RMS:", rms_c)
    print("Peak:", pk_c)

    print("\n=== Passive Quantum (Final) ===")
    print("Settling:", fmt_ts(Ts_p2))
    print("Overshoot:", Mp_p2)
    print("RMS:", rms_p2)
    print("Peak:", pk_p2)

    print("\n=== Active Dual-Input Quantum + F_inject (Tuned Ts-priority BO) ===")
    print("Settling:", fmt_ts(Ts_a))
    print("Overshoot:", Mp_a)
    print("RMS:", rms_a)
    print("Peak:", pk_a)

    # Save tuned metrics
    metrics = {
        "classical": {"Ts": Ts_c, "Mp": Mp_c, "RMS": rms_c, "Peak": pk_c},
        "passive": {"Ts": Ts_p2, "Mp": Mp_p2, "RMS": rms_p2, "Peak": pk_p2},
        "active_tuned": {
            "Ts": Ts_a,
            "Mp": Mp_a,
            "RMS": rms_a,
            "Peak": pk_a,
            "params": best_params,
        },
    }

    with open("afpd_dual_input_metrics_tuned_ts_priority_expanded_Finject.json",
              "w", encoding="utf-8") as f:
        json.dump(metrics, f, indent=2)

    # Plots
    plot_results(t_c, x_c, a_c,
                 t_p2, x_p2, a_p2,
                 t_a, x_a, a_a,
                 k_a, mu_a,
                 title_suffix="(Tuned Ts-priority BO, Expanded Nonlinear + F_inject)")

# ============================================================
#  Main
# ============================================================

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--tune", action="store_true")
    args = parser.parse_args()

    if args.tune:
        run_tuning()
    else:
        run_default()
