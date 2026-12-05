#!/usr/bin/env python3
"""Headless synthetic demo for MMintLab/scope (replication helper, not upstream).

The paper's rosbags are no longer downloadable, so this script feeds the
*upstream* filter code with wrench measurements generated from a known
ground-truth contact on the bundled object models (models/*.pkl):

  Part A  CPFGrasp (scripts/cpfgrasp.py): contact-location particle filter on the
          hex key with its pose known. Error = distance of the estimate to the
          ground-truth contact point (paper: 4.36 +- 0.8 mm over 5 real trials).
  Part B  SCOPE (scripts/scope.py: main()): joint contact-location + in-hand pose
          particle filter for the poker (arm_2) and the wrench (arm_1) in contact.
          Error = in-hand translation / rotation error of the final particle mean
          (paper Table III, all losses: poker 1.03 cm / 4.94 deg,
          wrench 1.16 cm / 6.44 deg over 10 real trials).

ROS publishing in upstream main() is bypassed (start_ros / tfw are stubbed),
everything else (motion models, QP measurement model, losses, resampling,
save_results) is the upstream code.
"""
import os
import sys
import time
import copy
import random
import types

import numpy as np

sys.path.insert(0, "/scope/scripts")
os.chdir("/scope/scripts")

import mmint_utils  # noqa: E402
import cvxpy.expressions.constants.constant as _cvx_const  # noqa: E402

# The CPF QP matrix Q = Beta^T S_m^-1 Beta is 8x8 with rank <= 6 (PSD but singular).
# cvxpy >= 1.1 checks PSD-ness with an absolute eigenvalue tolerance of 1e-10, which
# rejects it as non-DCP for realistic S_m^-1 scales; relax the tolerance (harness-only).
_cvx_const.EIGVAL_TOL = 1e-4
import cpfgrasp  # noqa: E402
import scope  # noqa: E402

CPF_TRIALS = int(os.environ.get("CPF_TRIALS", 5))
SCOPE_TRIALS = int(os.environ.get("SCOPE_TRIALS", 3))
SCOPE_STEPS = int(os.environ.get("SCOPE_STEPS", 5))           # oppf_steps (paper N_os = 10)
CPF_STEPS_SCOPE = int(os.environ.get("CPF_STEPS_SCOPE", 10))  # cpf_steps inside SCOPE (paper N_cs = 30)
SEED = int(os.environ.get("SEED", 0))

# Synthetic F/T noise (std): 0.2 N, 0.02 N m  -> Sigma_m (diagonal)
SIG = np.array([0.2, 0.2, 0.2, 0.02, 0.02, 0.02])
S_M_INV = np.diag(1.0 / SIG ** 2)


def unit(v):
    return v / np.linalg.norm(v)


def contact_frame(pt, n):
    """Contact frame as built in the upstream measurement model (z = surface normal)."""
    T = np.eye(4)
    T[:3, :3] = scope.get_vec_rot(np.array([0, 0, 1]), n.reshape(3, 1))[:, :, 0]
    T[:3, 3] = pt[:3]
    return T


# ---------------------------------------------------------------- Part A
def cpfgrasp_trial(cfg, surf_pts, surf_norms, rng, k):
    W_T_obj = np.eye(4)
    W_T_obj[:3, 3] = [0.4, 0.0, 0.3]
    pts = W_T_obj @ surf_pts
    nrm = W_T_obj[:3, :3] @ surf_norms
    valid = np.where(np.linalg.norm(nrm, axis=0) > 0.5)[0]
    gt = rng.choice(valid)
    # ground-truth wrench: contact force on the object at gt (positive combination of
    # the friction-cone edges, mu = 0.8) expressed in the object frame, F = Beta alpha.
    # (Checked numerically: the upstream cpfgrasp QP has zero loss for this F at gt.)
    T_c = contact_frame(pts[:, gt], unit(nrm[:, gt]))
    obj_T_c = np.linalg.inv(W_T_obj) @ T_c
    Adj = scope.get_adjoint(np.linalg.inv(obj_T_c))
    fc = cpfgrasp.friction_cone_approx(cfg["n_fc"])
    alpha = rng.uniform(0, 1, cfg["n_fc"])
    alpha *= 5.0 / np.linalg.norm(fc @ alpha)  # ~5 N contact force
    F = Adj @ np.concatenate([fc @ alpha, np.zeros(3)])
    F_meas = F + rng.normal(0, SIG)

    clp = np.zeros((cfg["n_clp"], cfg["cpf_steps"] + 1), dtype=int)
    clp[:, 0] = cpfgrasp.init_clp_pts(pts.shape[-1], n_clp=cfg["n_clp"])
    init_err = np.linalg.norm(pts[:3, clp[:, 0]] - pts[:3, [gt]], axis=0).mean()
    for s in range(cfg["cpf_steps"]):
        clp[:, s + 1], t_clp, losses, _ = cpfgrasp.step_cpf(cfg, "tool", F_meas, S_M_INV, W_T_obj,
                                                           clp[:, s], pts, nrm)
    cand = pts[:3, t_clp]
    d = np.linalg.norm(cand - pts[:3, [gt]], axis=0)
    ml = d[np.argmax(losses)]
    wmean = np.linalg.norm(cand @ losses - pts[:3, gt])
    mean_d = d.mean()
    print(f"[cpfgrasp] trial {k}: |F|={np.linalg.norm(F[:3]):.2f} N, init mean dist {1000*init_err:.1f} mm -> "
          f"final: ML particle {1000*ml:.2f} mm, weighted-mean {1000*wmean:.2f} mm, "
          f"mean particle dist {1000*mean_d:.2f} mm")
    return ml, wmean, mean_d


# ---------------------------------------------------------------- Part B
class FakeArm:
    """Stands in for franka_arm.FrankaArm (normally filled from the rosbag)."""

    def __init__(self, W_T_EE, W_F_ext, width):
        self.W_T_EE = W_T_EE[:, :, None]
        self.W_F_ext = W_F_ext[:, None]
        self.aligned_gripper_width = np.array([width])
        self.S_m_inv = S_M_INV

    get_adjoint = staticmethod(scope.get_adjoint)


def sample_in_hand(obj_cfg, surf_pts, cfg, width):
    o = dict(obj_cfg)
    o["n_opp"] = 1
    grip = scope.get_gripper_points(cfg, width, np.eye(4))
    return scope.get_opps(o, np.eye(4), surf_pts, grip)[0]


def in_hand_err(W_T_EE, W_T_obj_list, EE_T_gt):
    """translation (cm) and rotation (deg) error of the mean in-hand pose"""
    EE = [np.linalg.inv(W_T_EE) @ T for T in W_T_obj_list]
    t = np.mean([T[:3, 3] for T in EE], axis=0)
    th = np.mean([np.arctan2(T[0, 2], T[0, 0]) for T in EE])
    th_gt = np.arctan2(EE_T_gt[0, 2], EE_T_gt[0, 0])
    return 100 * np.linalg.norm(t - EE_T_gt[:3, 3]), np.degrees(abs(th - th_gt))


def scope_trial(base_cfg, objs, k, seed):
    cfg = copy.deepcopy(base_cfg)
    cfg["seed"] = seed
    random.seed(1000 + seed)
    np.random.seed(1000 + seed)
    rng = np.random.default_rng(1000 + seed)
    p_pts, p_nrm, t_pts, t_nrm = objs
    w = 0.005  # half finger opening (wrench is 1 cm wide)

    # ground truth in-hand poses (same sampler as the filter's prior)
    EE_T_t = sample_in_hand(cfg["arm_1"]["object"], t_pts, cfg, w)
    EE_T_p = sample_in_hand(cfg["arm_2"]["object"], p_pts, cfg, cfg["arm_2"]["gripper_width"])
    W_T_EE1 = np.eye(4)
    W_T_EE1[:3, 3] = [0.5, 0.0, 0.3]
    W_T_t = W_T_EE1 @ EE_T_t

    # contact point on the tool, away from the gripper
    tp = W_T_t @ t_pts
    tn = W_T_t[:3, :3] @ t_nrm
    far = np.where((np.linalg.norm(tp[:3] - W_T_EE1[:3, 3:4], axis=0) > 0.04) &
                   (np.linalg.norm(tn, axis=0) > 0.5))[0]
    ci = rng.choice(far)
    c, n_t = tp[:3, ci], unit(tn[:, ci])

    # poker tip (normal +z in poker frame) placed on c, pushing along -n_t
    pc, pn = scope.load_poking_contact_pts(p_pts.copy(), p_nrm.copy())
    tip = np.where(np.abs(pn[2] - 1) < 1e-6)[0]
    q = pc[:3, rng.choice(tip)] if tip.size else pc[:3, np.argmax(pc[2])]
    R_p = scope.get_vec_rot(np.array([0, 0, 1.0]), -n_t.reshape(3, 1))[:, :, 0]
    W_T_p = np.eye(4)
    W_T_p[:3, :3] = R_p
    W_T_p[:3, 3] = c - R_p @ q
    W_T_EE2 = W_T_p @ np.linalg.inv(EE_T_p)

    # contact force on the tool (into its surface, inside a mu=0.4 cone), poker gets -f
    tang = unit(np.cross(n_t, rng.normal(size=3)))
    f_t = 5.0 * (-n_t + 0.2 * rng.uniform() * tang)
    Fw_t = np.concatenate([f_t, np.cross(c, f_t)]) + rng.normal(0, SIG)
    Fw_p = np.concatenate([-f_t, np.cross(c, -f_t)]) + rng.normal(0, SIG)

    trial = types.SimpleNamespace(arm_1=FakeArm(W_T_EE1, Fw_t, w),
                                  arm_2=FakeArm(W_T_EE2, Fw_p, cfg["arm_2"]["gripper_width"]))
    t0 = time.time()
    scope.main(cfg, trial)
    dt = time.time() - t0
    out = cfg["out_path"]
    p_opps = np.load(f"{out}/p_opps.npy")
    t_opps = np.load(f"{out}/t_opps.npy")
    p_r = np.load(f"{out}/p_r_opps.npy")
    t_r = np.load(f"{out}/t_r_opps.npy")
    p0 = in_hand_err(W_T_EE2, p_opps[:, :, :, 0], EE_T_p)
    t0e = in_hand_err(W_T_EE1, t_opps[:, :, :, 0], EE_T_t)
    pf = in_hand_err(W_T_EE2, p_r[:, :, :, -1], EE_T_p)
    tf_ = in_hand_err(W_T_EE1, t_r[:, :, :, -1], EE_T_t)
    print(f"[scope] trial {k}: {dt:.0f} s, results in {out}")
    print(f"[scope]   poker  init {p0[0]:.2f} cm / {p0[1]:.1f} deg -> final {pf[0]:.2f} cm / {pf[1]:.1f} deg")
    print(f"[scope]   wrench init {t0e[0]:.2f} cm / {t0e[1]:.1f} deg -> final {tf_[0]:.2f} cm / {tf_[1]:.1f} deg")
    return p0, t0e, pf, tf_


def main():
    ok = True
    # ---- Part A
    cfg = mmint_utils.load_cfg("../config/cpfgrasp.yaml")
    random.seed(SEED)
    np.random.seed(SEED)
    rng = np.random.default_rng(SEED)
    # upstream measurement model always publishes the particle cloud to RViz: stub it
    cpfgrasp.create_point_cloud_intensity = lambda *a, **k: None
    cpfgrasp.pubs = {"tool_clps": types.SimpleNamespace(publish=lambda msg: None)}
    surf_pts, surf_norms = cpfgrasp.load_object(cfg, "arm_2")
    print(f"[cpfgrasp] hex key model: {surf_pts.shape[1]} surface points; N_clp={cfg['n_clp']}, "
          f"N_cs={cfg['cpf_steps']}, N_f={cfg['n_fc']}")
    if CPF_TRIALS > 0:
        res = np.array([cpfgrasp_trial(cfg, surf_pts, surf_norms, rng, k) for k in range(CPF_TRIALS)]) * 1000
        print(f"[cpfgrasp] {CPF_TRIALS} trials: ML-particle error {res[:,0].mean():.2f} +- {res[:,0].std():.2f} mm, "
              f"weighted-mean error {res[:,1].mean():.2f} +- {res[:,1].std():.2f} mm "
              f"(paper, real data: 4.36 +- 0.8 mm)")
        ok &= bool(np.median(res[:, 1]) < 10.0)  # PASS: median weighted-mean error < 1 cm

    # ---- Part B
    if SCOPE_TRIALS > 0:
        cfg = mmint_utils.load_cfg("../config/scope.yaml")
        cfg["oppf_steps"] = SCOPE_STEPS
        cfg["cpf_steps"] = CPF_STEPS_SCOPE
        cfg["contact"] = {"start": 0, "stop": 0}
        cfg["out_path"] = "/tmp/scope_out"
        os.makedirs(cfg["out_path"], exist_ok=True)
        scope.start_ros = lambda trial, idx: None          # no ROS master / RViz
        scope.tfw = types.SimpleNamespace(close=lambda: None)
        p_pts, p_nrm, _, _, _, _ = scope.load_object(cfg, "arm_2")
        t_pts, t_nrm, _, _, _, _ = scope.load_object(cfg, "arm_1")
        print(f"[scope] poker {p_pts.shape[1]} / wrench {t_pts.shape[1]} surface points; N_clp={cfg['n_clp']}, "
              f"N_opp={cfg['arm_1']['object']['n_opp']}, N_cs={cfg['cpf_steps']}, N_os={cfg['oppf_steps']}")
        R = []
        for k in range(SCOPE_TRIALS):
            base = copy.deepcopy(cfg)
            R.append(scope_trial(base, (p_pts, p_nrm, t_pts, t_nrm), k, SEED + k))
        R = np.array(R)  # trial x [p0, t0, pf, tf] x [cm, deg]
        names = ["poker  init", "wrench init", "poker  final", "wrench final"]
        for i, nm in enumerate(names):
            print(f"[scope] {nm}: {R[:,i,0].mean():.2f} +- {R[:,i,0].std():.2f} cm, "
                  f"{R[:,i,1].mean():.1f} +- {R[:,i,1].std():.1f} deg")
        print("[scope] paper (real data, Table III all losses): poker 1.03 cm / 4.94 deg, wrench 1.16 cm / 6.44 deg")
        agg0 = R[:, 0, 0] + R[:, 1, 0] + 5.25 * np.radians(R[:, 0, 1]) + 5.0 * np.radians(R[:, 1, 1])
        aggf = R[:, 2, 0] + R[:, 3, 0] + 5.25 * np.radians(R[:, 2, 1]) + 5.0 * np.radians(R[:, 3, 1])
        print(f"[scope] E_agg (eq. 12): init {agg0.mean():.2f} -> final {aggf.mean():.2f} (paper final 3.20)")
        ok &= bool(np.all(np.isfinite(R)) and aggf.mean() < agg0.mean())

    print(f"[demo] RESULT: {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
