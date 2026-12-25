"""
Módulo centralizado de cinemática — CR10 + COVVI Hand.

Convenção URDF (ROS 2 / Gazebo):
    T_joint = T_origin × Rz(q)
    onde T_origin = Translation(xyz) × R_rpy(roll, pitch, yaw)

Parâmetros extraídos do URDF cr10_robot.xacro:
    joint1: xyz=[0, 0, 0.1765]   rpy=[0, 0, 0]
    joint2: xyz=[0, 0, 0]        rpy=[π/2, π/2, 0]
    joint3: xyz=[-0.607, 0, 0]   rpy=[0, 0, 0]
    joint4: xyz=[-0.568, 0, 0.191] rpy=[0, 0, -π/2]
    joint5: xyz=[0, -0.125, 0]   rpy=[π/2, 0, 0]
    joint6: xyz=[0, 0.1084, 0]   rpy=[-π/2, 0, 0]

Os ângulos de junta usados aqui são exatamente os ângulos URDF que o
controlador ros2_control / Gazebo recebe.

API pública:
    forward_kinematics(q)           → T 4×4
    fk_partial(q, n)                → T 4×4 (links 0..n-1)
    jacobian(q)                     → J 6×6
    manipulability(q)               → float ∈ [0, ∞)
    inverse_kinematics(p, av)       → (q, ok)
    ik_flange(R, p, seed)           → [q, ...] todos os ramos da pose completa
    reach_margin(q)                 → float ∈ [0, 1]
    singularity_distances(q)        → (shoulder, elbow, wrist)
    finger_fk(driver_angle, ...)    → [x, 0, z] ponta do dedo
    hand_ik(grasp_type, diameter)   → dict de driver joints
    approach_to_Rtcp(av)            → R 3×3
"""

from __future__ import annotations

import math
import numpy as np

_PI2 = math.pi / 2

# Geometria do braço (constantes físicas em metros)
_D1 = 0.1765   # base → joint1 height
_A2 = 0.6070   # joint2 → joint3 link length
_A3 = 0.5680   # joint3 → joint4 link length

# Transformação fixa flange → ponto de preensão (TCP efetivo) na palma
# COVVI.
T_HAND_ATTACH = np.array([
    [1.0,  0.0,  0.0,  0.00000],
    [0.0,  1.0,  0.0,  0.00000],
    [0.0,  0.0,  1.0,  0.17046],  # 55.46 mm acoplador + 115 mm palma→TCP
    [0.0,  0.0,  0.0,  1.00000],
], dtype=float)

# Limites articulares — convenção URDF (rad).
# Joints 2 e 4 têm offset de -π/2 em relação à convenção DH;
# os limites físicos são mapeados de ±135° (DH) → [-5π/4, π/4] (URDF).
JOINT_MIN = np.deg2rad([-180., -260., -135., -260., -135., -360.])
JOINT_MAX = np.deg2rad([ 180.,   80.,  135.,   80.,  135.,  360.])

# Distância efetiva WC→TCP ao longo do vetor de abordagem (m).
_D_WC_TCP = 0.43046

# Origens URDF das juntas: (xyz, rpy)
_URDF_ORIGINS = (
    ((0.0000,  0.0000, 0.1765), ( 0.0,   0.0,  0.0 )),  # joint1
    ((0.0000,  0.0000, 0.0000), (_PI2, _PI2,   0.0 )),  # joint2
    ((-0.6070, 0.0000, 0.0000), ( 0.0,   0.0,  0.0 )),  # joint3
    ((-0.5680, 0.0000, 0.1910), ( 0.0,   0.0, -_PI2)),  # joint4
    (( 0.0000,-0.1250, 0.0000), (_PI2,   0.0,  0.0 )),  # joint5
    (( 0.0000, 0.1084, 0.0000), (-_PI2,  0.0,  0.0 )),  # joint6
)
# joint1 tem axis="0 0 -1" no cr10_robot.xacro (juntas 2-6: +Z). Sem este
# sinal a FK espelhava a base: o Gazebo girava q1 ao contrário e a mão
# chegava ~0,5 m longe do objeto. Mesmo tratamento de touch_pack.kinematics.
_JOINT_AXIS_SIGN = (-1., 1., 1., 1., 1., 1.)

# Parâmetros da mão COVVI
_L_PROX       = 0.0450
_L_DIST       = 0.0300
_K_P_FINGER   = 1.516
_K_D_FINGER   = 0.718
_K_P_THUMB    = 1.400


# Primitivas URDF

def _make_T(xyz: tuple, rpy: tuple) -> np.ndarray:
    """Constrói T 4×4 a partir de origem URDF (xyz, rpy)."""
    x, y, z = xyz
    r, p, yaw = rpy
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(yaw), math.sin(yaw)
    R = np.array([
        [cy*cp,  cy*sp*sr - sy*cr,  cy*sp*cr + sy*sr],
        [sy*cp,  sy*sp*sr + cy*cr,  sy*sp*cr - cy*sr],
        [  -sp,            cp*sr,             cp*cr  ],
    ])
    T = np.eye(4)
    T[:3, :3] = R
    T[:3,  3] = [x, y, z]
    return T


def _Rz4(q: float) -> np.ndarray:
    """Rotação em torno de z como matriz 4×4."""
    c, s = math.cos(q), math.sin(q)
    return np.array([[c, -s, 0., 0.],
                     [s,  c, 0., 0.],
                     [0., 0., 1., 0.],
                     [0., 0., 0., 1.]])


# Cinemática Direta (FK) — convenção URDF

def forward_kinematics(q: np.ndarray,
                       include_hand: bool = True) -> np.ndarray:
    """
    FK completa: base → flange Link6 (opcionalmente até hand_base_link COVVI).

    Args:
        q:            ângulos das juntas URDF (6,) em rad
        include_hand: aplica T_HAND_ATTACH ao resultado se True

    Returns:
        T: pose do efetuador, matriz homogênea 4×4
    """
    T = np.eye(4)
    for (xyz, rpy), sgn, qi in zip(_URDF_ORIGINS, _JOINT_AXIS_SIGN, q):
        T = T @ _make_T(xyz, rpy) @ _Rz4(sgn * float(qi))
    if include_hand:
        T = T @ T_HAND_ATTACH
    return T


def fk_partial(q: np.ndarray, n_links: int) -> np.ndarray:
    """FK dos primeiros n_links elos — ex.: n_links=3 retorna T₀₃."""
    T = np.eye(4)
    for i in range(n_links):
        xyz, rpy = _URDF_ORIGINS[i]
        T = T @ _make_T(xyz, rpy) @ _Rz4(_JOINT_AXIS_SIGN[i] * float(q[i]))
    return T


# Jacobiano analítico (geométrico)

def jacobian(q: np.ndarray) -> np.ndarray:
    """Jacobiano geométrico analítico 6×6."""
    T = np.eye(4)
    z_axes  = np.empty((6, 3))
    origins = np.empty((6, 3))
    for i, ((xyz, rpy), qi) in enumerate(zip(_URDF_ORIGINS, q)):
        T = T @ _make_T(xyz, rpy)   # frame da junta ANTES da rotação Rz
        z_axes[i]  = _JOINT_AXIS_SIGN[i] * T[:3, 2]   # eixo (com sinal) no frame base
        origins[i] = T[:3, 3]       # origem da junta no frame base
        T = T @ _Rz4(_JOINT_AXIS_SIGN[i] * float(qi))

    p_e = (T @ T_HAND_ATTACH)[:3, 3]

    J = np.zeros((6, 6))
    for i in range(6):
        J[:3, i] = np.cross(z_axes[i], p_e - origins[i])
        J[3:, i] = z_axes[i]
    return J


def manipulability(q: np.ndarray) -> float:
    """Índice de manipulabilidade translacional de Yoshikawa."""
    Jv = jacobian(q)[:3, :]
    return float(np.sqrt(max(0.0, np.linalg.det(Jv @ Jv.T))))


# Cinemática Inversa (IK) — CR10

def approach_to_Rtcp(approach_vec: np.ndarray) -> np.ndarray:
    """Constrói R_tcp a partir do vetor de abordagem (eixo z do TCP)."""
    z = np.asarray(approach_vec, dtype=float)
    z = z / (np.linalg.norm(z) + 1e-12)
    ref = np.array([0., 0., 1.]) if abs(z[2]) < 0.9 else np.array([1., 0., 0.])
    y = np.cross(z, ref); y /= np.linalg.norm(y) + 1e-12
    x = np.cross(y, z)
    return np.column_stack([x, y, z])


def _rot_error(R_curr: np.ndarray, R_des: np.ndarray) -> np.ndarray:
    """Erro de rotação robusto — fórmula de Rodrigues (vee do skew de R_err)."""
    R_err = R_des @ R_curr.T
    cos_t = float(np.clip(0.5 * (np.trace(R_err) - 1.0), -1.0, 1.0))
    s = 0.5 * np.array([
        R_err[2, 1] - R_err[1, 2],
        R_err[0, 2] - R_err[2, 0],
        R_err[1, 0] - R_err[0, 1],
    ])
    sin_t = float(np.linalg.norm(s))
    if sin_t < 1e-7:
        if cos_t >= 0.0:
            return s
        diag = np.array([R_err[0,0]+1., R_err[1,1]+1., R_err[2,2]+1.])
        idx = int(np.argmax(diag))
        ax = R_err[:, idx] + np.eye(3)[:, idx]
        return math.pi * ax / (float(np.linalg.norm(ax)) + 1e-12)
    return (math.atan2(sin_t, cos_t) / sin_t) * s


def _wrist_from_R36(R36: np.ndarray) -> tuple[float, float, float]:
    """
    Extrai (q4_u, q5_u, q6_u) de R36 em convenção URDF.

    A cadeia de pulso URDF decompõe-se como:
        R36_urdf = Rz(q4_u − π/2) · Ry(−q5_u) · Rz(q6_u)

    Extraindo: q4_u = atan2(−r12/s5, −r02/s5) + π/2
               q5_u = atan2(s5, r22)
               q6_u = atan2(−R36[2,1]/s5,  R36[2,0]/s5)
    """
    r02, r12, r22 = R36[0, 2], R36[1, 2], R36[2, 2]
    s5p = math.sqrt(r02*r02 + r12*r12)
    if s5p > 1e-6:
        q5 = math.atan2(s5p, r22)
        q4 = math.atan2(-r12/s5p, -r02/s5p) + _PI2   # +π/2 vs DH
        q6 = math.atan2(-R36[2,1]/s5p, R36[2,0]/s5p)
    else:
        q5, q4 = 0.0, 0.0
        q6 = math.atan2(-R36[0,1], R36[0,0])
    # Wrap q4 to (−π, π] so atan2 + π/2 does not exceed joint limits
    q4 = (q4 + math.pi) % (2*math.pi) - math.pi
    return q4, q5, q6


def _geometric_guess(p_tcp: np.ndarray, R_tcp: np.ndarray,
                     elbow_up: bool = True,
                     q1_force: float | None = None) -> np.ndarray:
    """
    Palpite inicial analítico geométrico em convenção URDF.

    Relação com DH:
        q2_urdf = θ2_DH − π/2   (q2=0 URDF ≡ braço vertical)
        q3_urdf = θ3_DH          (sem offset)
        q4_urdf = θ4_DH − π/2   (extraído do R36_urdf com +π/2)
        q5_urdf = θ5_DH,  q6_urdf = θ6_DH
    """
    # Posição do wrist center
    p_wc = p_tcp - _D_WC_TCP * R_tcp[:, 2]

    q1 = (float(q1_force) if q1_force is not None
          else _JOINT_AXIS_SIGN[0] * math.atan2(p_wc[1], p_wc[0]))

    # θ3_DH via lei dos cossenos
    r = math.sqrt(p_wc[0]**2 + p_wc[1]**2)
    s = p_wc[2] - _D1
    D = (r*r + s*s - _A2*_A2 - _A3*_A3) / (2.0 * _A2 * _A3)
    D = max(-1.0, min(1.0, D))
    sign = 1.0 if elbow_up else -1.0
    th3 = math.atan2(sign * math.sqrt(max(0.0, 1.0 - D*D)), D)   # θ3_DH

    # θ2_DH
    th2 = math.atan2(s, r) - math.atan2(_A3*math.sin(th3), _A2 + _A3*math.cos(th3))

    # Converter para URDF
    q2 = th2 - _PI2                                      # q2_urdf = θ2_DH − π/2
    q3 = th3                                              # q3_urdf = θ3_DH

    # R36_urdf via fk_partial URDF
    R_flange_target = R_tcp @ T_HAND_ATTACH[:3, :3].T
    q_tmp = np.array([q1, q2, q3, 0., 0., 0.])
    R03 = fk_partial(q_tmp, 3)[:3, :3]
    R36 = R03.T @ R_flange_target

    q4, q5, q6 = _wrist_from_R36(R36)

    return np.array([q1, q2, q3, q4, q5, q6])


def _set_wrist(q: np.ndarray, R_target: np.ndarray,
               p_target: np.ndarray | None = None) -> np.ndarray:
    """
    Recalcula q3-q5 analiticamente dado q0-q2 (posição do braço).
    Testa ambas as soluções do pulso (±q5_u) e retorna a de menor erro.

    IMPORTANTE: o punho do CR10 NÃO é esférico (joint5 xyz=(0,−0.125,0),
    joint6 xyz=(0,0.1084,0) — os eixos não se cruzam num ponto). As duas
    soluções ±q5 têm a MESMA orientação mas deslocam o TCP em até
    ~250 mm. Por isso o desempate usa também o erro de POSIÇÃO
    (`p_target`, quando fornecido) — só orientação escolhia o ramo
    errado e o refinamento subsequente divergia/clipava nos limites.
    """
    R_flange_target = R_target @ T_HAND_ATTACH[:3, :3].T
    R03 = fk_partial(q, 3)[:3, :3]
    R36 = R03.T @ R_flange_target

    r02, r12, r22 = R36[0, 2], R36[1, 2], R36[2, 2]
    s5p = math.sqrt(r02*r02 + r12*r12)

    def _score(q_cand: np.ndarray) -> float:
        T_check = forward_kinematics(q_cand)
        ang_err = float(np.linalg.norm(_rot_error(T_check[:3, :3], R_target)))
        pos_err = 0.0
        if p_target is not None:
            pos_err = float(np.linalg.norm(T_check[:3, 3] - p_target))
        # 1 rad de orientação ≈ 1 m de posição no score: os ramos ±q5
        # têm ang_err≈0 idênticos, então pos_err decide o desempate.
        return ang_err + pos_err

    solutions = []
    if s5p > 1e-6:
        for sign in (+1.0, -1.0):
            s5 = sign * s5p
            q5 = math.atan2(s5, r22)
            q4_raw = math.atan2(-sign * r12/s5p, -sign * r02/s5p) + _PI2  # +π/2 URDF
            q4 = (q4_raw + math.pi) % (2*math.pi) - math.pi   # wrap to (−π, π]
            q6 = math.atan2(-sign * R36[2,1]/s5p,  sign * R36[2,0]/s5p)
            q_cand = q.copy(); q_cand[3], q_cand[4], q_cand[5] = q4, q5, q6
            solutions.append((_score(q_cand), q_cand))
    else:
        q5, q4 = 0.0, 0.0
        q6 = math.atan2(-R36[0,1], R36[0,0])
        q_cand = q.copy(); q_cand[3], q_cand[4], q_cand[5] = q4, q5, q6
        solutions.append((_score(q_cand), q_cand))

    solutions.sort(key=lambda x: x[0])
    return solutions[0][1]


def _ik_refine(p_target: np.ndarray, R_target: np.ndarray,
               q0: np.ndarray,
               n_iter: int = 300,
               tol_pos: float = 3e-3,
               tol_ori: float = 0.05) -> tuple[np.ndarray, bool]:
    """
    Refinamento numérico IK — abordagem desacoplada iterativa.

    Estágio 1: 4 ciclos de (DLS 3-DOF braço + _set_wrist analítico).
    Estágio 2: ajuste fino 6-DOF DLS (100 iter).
    """
    q = q0.copy().astype(float)
    I3 = np.eye(3)
    I6 = np.eye(6)
    lr = 0.40

    n_arm = 60
    for _cycle in range(4):
        lam_arm = 0.06
        for i in range(n_arm):
            lam_i = lam_arm * (0.003/lam_arm) ** (float(i)/n_arm)
            T = forward_kinematics(q)
            dp = p_target - T[:3, 3]
            if float(np.linalg.norm(dp)) < tol_pos:
                break
            J_arm = jacobian(q)[:3, :3]
            dq3 = J_arm.T @ np.linalg.solve(J_arm @ J_arm.T + lam_i*lam_i*I3, dp)
            q[:3] = np.clip(q[:3] + lr*dq3, JOINT_MIN[:3], JOINT_MAX[:3])

        q = _set_wrist(q, R_target, p_target=p_target)

        T = forward_kinematics(q)
        dp_c = float(np.linalg.norm(p_target - T[:3, 3]))
        dw_c = float(np.linalg.norm(_rot_error(T[:3, :3], R_target)))
        if dp_c < tol_pos and dw_c < tol_ori:
            return q, True

    W_ori = 0.25
    lam_fine = 0.005
    for _ in range(100):
        T = forward_kinematics(q)
        dp = p_target - T[:3, 3]
        dw_raw = _rot_error(T[:3, :3], R_target)
        if float(np.linalg.norm(dp)) < tol_pos and float(np.linalg.norm(dw_raw)) < tol_ori:
            return q, True
        dw = W_ori * dw_raw
        J = jacobian(q).copy(); J[3:, :] *= W_ori
        dq = J.T @ np.linalg.solve(J @ J.T + lam_fine*lam_fine*I6, np.concatenate([dp, dw]))
        q = np.clip(q + lr*dq, JOINT_MIN, JOINT_MAX)

    T_f = forward_kinematics(q)
    dp_f = float(np.linalg.norm(p_target - T_f[:3, 3]))
    dw_f = float(np.linalg.norm(_rot_error(T_f[:3, :3], R_target)))
    return q, dp_f < 8e-3 and dw_f < 0.25


def _ik_candidates(p_tcp: np.ndarray, R_tcp: np.ndarray,
                    q_seed: np.ndarray | None,
                    elbow_up: bool = True) -> list[np.ndarray]:
    """Gera candidatos de palpite inicial varrendo q1 ±40° e ambos os cotovelos."""
    candidates: list[np.ndarray] = []
    q1_naive = _JOINT_AXIS_SIGN[0] * math.atan2(p_tcp[1], p_tcp[0])
    primary   = True  if elbow_up else False
    secondary = False if elbow_up else True

    for dq1 in (-0.7, -0.4, -0.2, 0.0, 0.2, 0.4, 0.7):
        candidates.append(_geometric_guess(p_tcp, R_tcp, primary,   q1_force=q1_naive+dq1))
    candidates.append(_geometric_guess(p_tcp, R_tcp, primary))

    for dq1 in (-0.7, -0.4, -0.2, 0.0, 0.2, 0.4, 0.7):
        candidates.append(_geometric_guess(p_tcp, R_tcp, secondary, q1_force=q1_naive+dq1))
    candidates.append(_geometric_guess(p_tcp, R_tcp, secondary))

    if q_seed is not None:
        candidates.insert(0, np.asarray(q_seed, dtype=float))

    return candidates


def inverse_kinematics(
        p_tcp: np.ndarray,
        approach_vec: np.ndarray,
        q_seed: np.ndarray | None = None,
        elbow_up: bool = True) -> tuple[np.ndarray, bool]:
    """
    IK completa do CR10 — retorna ângulos URDF (prontos para enviar ao Gazebo).

    Args:
        p_tcp:        posição desejada do TCP (3,) em metros [frame base]
        approach_vec: direção de abordagem unitária (TCP z-axis)
        q_seed:       palpite inicial opcional em convenção URDF
        elbow_up:     preferência de configuração de cotovelo

    Returns:
        (q, converged): ângulos URDF (6,) rad e flag de convergência
    """
    R_tcp = approach_to_Rtcp(np.asarray(approach_vec))
    p_tcp = np.asarray(p_tcp, dtype=float)

    candidates = _ik_candidates(p_tcp, R_tcp, q_seed, elbow_up)

    best_q, best_err, best_ok = candidates[0].copy(), 1e9, False

    for i, cand in enumerate(candidates):
        q_cand = np.clip(cand, JOINT_MIN, JOINT_MAX)
        q, ok = _ik_refine(p_tcp, R_tcp, q_cand)
        T = forward_kinematics(q)
        err = float(np.linalg.norm(p_tcp - T[:3, 3]))
        # Seed convergido = ramo escolhido pelo chamador; não trocar por um
        # candidato de outro ramo só porque erra 1 mm a menos.
        if i == 0 and q_seed is not None and ok and err < 10e-3:
            return q, True
        if err < best_err:
            best_err = err; best_q = q; best_ok = ok
        if best_ok and best_err < 2e-3:
            break

    return best_q, best_ok and best_err < 10e-3


# Métricas de qualidade cinemática

# IK de pose completa em lote: resolve todas as sementes de uma vez (~20 ms) e
# devolve TODOS os ramos, para o chamador escolher pela folga. inverse_kinematics
# acima só recebe o vetor de abordagem e devolve um ramo.
_T_ORIGINS = np.stack([_make_T(xyz, rpy) for xyz, rpy in _URDF_ORIGINS])
_IK_SEEDS = np.random.default_rng(0).uniform(
    [-math.pi, -2.2, -2.3, -math.pi, -math.pi, -math.pi],
    [math.pi, 1.2, 2.3, math.pi, math.pi, math.pi], (96, 6))


def fk_links(Q: np.ndarray) -> np.ndarray:
    """Pose dos elos 1..6 na base do robô para N configurações: (N,6,4,4)."""
    Q = np.atleast_2d(Q)
    T = np.broadcast_to(np.eye(4), (len(Q), 4, 4))
    out = []
    for i in range(6):
        c, s = np.cos(_JOINT_AXIS_SIGN[i] * Q[:, i]), np.sin(_JOINT_AXIS_SIGN[i] * Q[:, i])
        Rz = np.zeros((len(Q), 4, 4))
        Rz[:, 0, 0] = Rz[:, 1, 1] = c
        Rz[:, 0, 1], Rz[:, 1, 0] = -s, s
        Rz[:, 2, 2] = Rz[:, 3, 3] = 1.0
        T = T @ _T_ORIGINS[i] @ Rz
        out.append(T)
    return np.stack(out, 1)


def ik_flange(R: np.ndarray, p: np.ndarray, seed: np.ndarray | None = None
              ) -> list[np.ndarray]:
    """Juntas que levam o flange (Link6) à pose (R, p) na base do robô.

    Sem `seed`: todos os ramos (até 8), com cada junta em ±180°. Com `seed`: só
    a solução contínua a ela (lista de 0 ou 1). Newton amortecido em lote.
    """
    Q = _IK_SEEDS.copy() if seed is None else np.atleast_2d(np.array(seed, float))
    sign = np.array(_JOINT_AXIS_SIGN)
    for _ in range(40 if seed is None else 12):
        links = fk_links(Q)
        T = links[:, 5]
        E = R @ np.swapaxes(T[:, :3, :3], 1, 2)
        w = np.stack([E[:, 2, 1] - E[:, 1, 2], E[:, 0, 2] - E[:, 2, 0],
                      E[:, 1, 0] - E[:, 0, 1]], 1) / 2
        sn = np.linalg.norm(w, axis=1)
        th = np.arccos(np.clip((np.trace(E, axis1=1, axis2=2) - 1) / 2, -1, 1))
        w *= np.where(sn > 1e-9, th / np.maximum(sn, 1e-9), 1.0)[:, None]
        z = links[:, :, :3, 2] * sign[None, :, None]
        J = np.concatenate([np.cross(z, T[:, None, :3, 3] - links[:, :, :3, 3]), z], 2)
        JT, J = J, np.swapaxes(J, 1, 2)
        e = np.concatenate([p - T[:, :3, 3], w], 1)[:, :, None]
        dq = (JT @ np.linalg.solve(J @ JT + 1e-5 * np.eye(6), e))[:, :, 0]
        Q = Q + dq * np.minimum(1.0, 0.5 / np.maximum(np.abs(dq).max(1), 1e-9))[:, None]
    T = fk_links(Q)[:, 5]
    ok = ((np.linalg.norm(T[:, :3, 3] - p, axis=1) < 1e-4)
          & (np.abs(T[:, :3, :3] - R).max((1, 2)) < 1e-3))
    out: list[np.ndarray] = []
    for q in Q[ok]:
        if seed is None:
            q = (q + math.pi) % (2 * math.pi) - math.pi
        # J3 não dá a volta: fora do curso não é outro ramo, é impossível.
        if abs(q[2]) > JOINT_MAX[2] or np.abs(q).max() > 2 * math.pi:
            continue
        if not any(np.abs((q - o + math.pi) % (2 * math.pi) - math.pi).max() < 0.02
                   for o in out):
            out.append(q)
    return out


def reach_margin(q: np.ndarray) -> float:
    """Margem de alcance [0, 1]: quão longe está da fronteira exterior do workspace."""
    p_wc = fk_partial(q, 3)[:3, 3]
    r = math.sqrt(p_wc[0]**2 + p_wc[1]**2)
    s = p_wc[2] - _D1
    dist_sq = r*r + s*s
    return float(max(0.0, 1.0 - dist_sq / (_A2 + _A3)**2))


def singularity_distances(q: np.ndarray) -> tuple[float, float, float]:
    """
    Distâncias normalizadas [0, 1] de cada tipo de singularidade.
    Retorna (shoulder_dist, elbow_dist, wrist_dist).
    """
    p_wc = fk_partial(q, 3)[:3, 3]
    r = math.sqrt(p_wc[0]**2 + p_wc[1]**2)
    s = p_wc[2] - _D1
    D = (r*r + s*s - _A2*_A2 - _A3*_A3) / (2.0 * _A2 * _A3)
    D = max(-1.0, min(1.0, D))

    d_shoulder = min(1.0, r / 0.10)
    d_elbow    = min(1.0, (1.0 - abs(D)) / 0.20)
    d_wrist    = min(1.0, abs(math.sin(float(q[4]))) / math.sin(math.radians(10)))

    return (d_shoulder, d_elbow, d_wrist)


# Cinemática da Mão COVVI

def finger_fk(driver_angle: float,
              l_prox: float = _L_PROX,
              l_dist: float = _L_DIST,
              k_p: float = _K_P_FINGER,
              k_d: float = _K_D_FINGER) -> np.ndarray:
    """FK de um dedo (cadeia 2-link planar). Retorna [x, 0, z] no frame MCP."""
    t1 = k_p * driver_angle
    t2 = k_d * driver_angle
    x = l_prox * math.cos(t1) + l_dist * math.cos(t1 + t2)
    z = l_prox * math.sin(t1) + l_dist * math.sin(t1 + t2)
    return np.array([x, 0.0, z])


# Valores re-mapeados para o cap 1.0 rad (driver, todos). Pontos
# importantes:
#   • palm_grip/claw_grip pedem fechamento próximo do máximo para
#     envelopar cilindros — ficam ~0.95-1.0 nos quatro dedos longos.
#   • fingertip_grip mantém Ring/Little em zero (pinça polegar+indicador).
#   • Rotate é cap independente (oposição do polegar), preservado.
HAND_CONFIGS: dict[str, dict[str, float]] = {
    'open': {
        'Thumb': 0.00, 'Index': 0.00, 'Middle': 0.00,
        'Ring':  0.00, 'Little': 0.00, 'Rotate': 0.00,
    },
    'pinch': {
        'Thumb': 0.80, 'Index': 0.75, 'Middle': 0.05,
        'Ring':  0.05, 'Little': 0.05, 'Rotate': 0.85,
    },
    'cylindrical': {
        'Thumb': 0.90, 'Index': 0.95, 'Middle': 0.95,
        'Ring':  0.90, 'Little': 0.85, 'Rotate': 0.50,
    },
    'spherical': {
        'Thumb': 0.80, 'Index': 0.85, 'Middle': 0.85,
        'Ring':  0.85, 'Little': 0.80, 'Rotate': 0.60,
    },
    'palm_grip': {
        'Thumb': 0.95, 'Index': 1.00, 'Middle': 1.00,
        'Ring':  0.98, 'Little': 0.95, 'Rotate': 0.25,
    },
    # claw_grip: posições MÁXIMAS de fechamento (slider 0..200 →
    # 75/75/80/82/87/200).
    'claw_grip': {
        'Thumb': 0.425, 'Index': 0.450, 'Middle': 0.472,
        'Ring':  0.481, 'Little': 0.503, 'Rotate': 1.000,
    },
    # fingertip_grip: pinça polegar+indicador (Middle/Ring/Little ficam
    # em MIN_RAD = rest pose). Slider 0..200 → 104/62/0/0/0/146.
    'fingertip_grip': {
        'Thumb': 0.558, 'Index': 0.393, 'Middle': 0.120,
        'Ring':  0.120, 'Little': 0.120, 'Rotate': 0.730,
    },
}

# Limites factíveis derivados de hand_pack.urdf_helpers.HAND_DRIVER_LIMITS.
HAND_LIMITS: dict[str, float] = {
    'Thumb': 1.0, 'Index': 1.0, 'Middle': 1.0,
    'Ring':  1.0, 'Little': 1.0, 'Rotate': 1.0,
}

# ``lower`` calibrado — espelha hand_pack.urdf_helpers.HAND_DRIVER_LOWER.
HAND_LOWER: dict[str, float] = {
    'Thumb': 0.08, 'Index': 0.12, 'Middle': 0.12,
    'Ring':  0.12, 'Little': 0.12, 'Rotate': 0.0,
}


# FK 3D real da mão COVVI: cada dedo usa a SUA cadeia real (origens, eixos e
# razões de mimic) lida de `linear_covvi_hand_gazebo.urdf`, em vez do antigo
# modelo 2-link planar com falange única (45 mm) para todos os dedos, que
# colocava o grasp_center no lugar errado.
#
# Gerado offline a partir do URDF — NÃO editar à mão. Cada dedo:
#   steps = lista de (T_pre[R(9)|t(3)], axis(3), mult, offset, driver)
#   post  = T fixo final [R(9)|t(3)]
#   tip   = vértice da ponta no frame da falange distal (m)
_FINGER_CHAINS: dict[str, dict] = {
  'Thumb': dict(
    steps=[
      ((1,0,0,0,1,2.10734e-08,0,-2.10734e-08,1,0.0242385,0.0229191,0.0125509), (-1.00391e-08,-1,1.8778e-08), 1.5333962, 2.1073424e-08, 'Rotate'),
      ((1,0,0,0,1,2.10734e-08,0,-2.10734e-08,1,0.0217141,-0.0012565,-0.00214335), (0.148668,-0.130526,0.980235), 0.72022189, -1.6653e-16, 'Thumb'),
      ((1,0,0,0,1,-4.996e-16,0,4.996e-16,1,0.0401327,0.0456062,-0.000204094), (0.148668,-0.130526,0.980235), 1.0668602, -3.3307e-16, 'Thumb'),
    ],
    post=(1,0,0,0,1,-3.3307e-16,0,3.3307e-16,1,-0.0860853,-0.0672688,-0.0102035),
    tip=(0.105748,0.0897826,0.00704584),
  ),
  'Index': dict(
    steps=[
      ((1,0,0,0,1,1.49012e-08,0,-1.49012e-08,1,0.0231018,0.0913578,-0.014758), (0.993581,-0.0523073,-0.100299), 1.5160434, 1.4901161e-08, 'Index'),
      ((1,0,0,0,1,3.59746e-08,0,-3.59746e-08,1,0.00101104,0.0298981,-0.00227873), (0.993581,-0.0523073,-0.100299), 1.3357411, 2.1073424e-08, 'Index'),
    ],
    post=(1,0,0,0,1,2.10734e-08,0,-2.10734e-08,1,-0.0241129,-0.121256,0.0170367),
    tip=(0.0237377,0.156362,0.00204216),
  ),
  'Middle': dict(
    steps=[
      ((1,0,0,0,1,-5.5511e-16,0,5.5511e-16,1,0.00335578,0.0943765,-0.0155403), (0.991069,1.80633e-09,-0.133353), 1.5160437, -5.5511e-16, 'Middle'),
      ((1,0,0,0,1,2.10734e-08,0,-2.10734e-08,1,-0.000205559,0.0339783,-0.00119819), (0.991069,-1.68948e-09,-0.133353), 1.3498601, 2.1073424e-08, 'Middle'),
    ],
    post=(1,0,0,0,1,2.10734e-08,0,-2.10734e-08,1,-0.00315022,-0.128355,0.0167384),
    tip=(0.00566271,0.163452,0.00137744),
  ),
  'Ring': dict(
    steps=[
      ((1,0,0,0,1,-2.2204e-16,0,2.2204e-16,1,-0.0162024,0.0943769,-0.0108908), (0.990465,0.0348995,-0.133272), 1.5160433, -2.2204e-16, 'Ring'),
      ((1,0,0,0,1,-5.5511e-16,0,5.5511e-16,1,-0.00141989,0.0318991,-0.00210517), (0.990465,0.0348995,-0.133272), 1.3487832, -3.3307e-16, 'Ring'),
    ],
    post=(1,0,0,0,1,-3.3307e-16,0,3.3307e-16,1,0.0176223,-0.126276,0.012996),
    tip=(-0.0171145,0.161383,0.00411456),
  ),
  'Little': dict(
    steps=[
      ((1,0,0,0,1,-2.2204e-16,0,2.2204e-16,1,-0.0329171,0.0843286,-0.00394581), (0.978611,0.104422,-0.177246), 1.5160435, -2.2204e-16, 'Little'),
      ((1,0,0,0,1,1.49012e-08,0,-1.49012e-08,1,-0.0031159,0.0235562,-0.00337618), (0.978611,0.104422,-0.177246), 1.3166415, 1.4901161e-08, 'Little'),
    ],
    post=(1,0,0,0,1,1.49012e-08,0,-1.49012e-08,1,0.036033,-0.107885,0.00732199),
    tip=(-0.0313647,0.134236,0.00641898),
  ),
}

# MCP (pivô proximal) por dedo — origens dos *_proximal_j_input_joint do
# URDF, em hand_base_link.
_HAND_MCP: dict[str, tuple] = {
    'Thumb':  (+0.04595, +0.02166, +0.01041),
    'Index':  (+0.02310, +0.09136, -0.01476),
    'Middle': (+0.00336, +0.09438, -0.01554),
    'Ring':   (-0.01620, +0.09438, -0.01089),
    'Little': (-0.03292, +0.08433, -0.00395),
}


def _T_from12(m) -> np.ndarray:
    """Reconstrói T 4×4 de uma lista [R(9 row-major) | t(3)]."""
    T = np.eye(4)
    T[:3, :3] = np.array(m[:9], dtype=float).reshape(3, 3)
    T[:3,  3] = np.array(m[9:], dtype=float)
    return T


def _axis_rot(axis, theta: float) -> np.ndarray:
    """Rotação 4×4 em torno de `axis` por `theta` (Rodrigues)."""
    k = np.asarray(axis, dtype=float)
    k = k / (np.linalg.norm(k) + 1e-12)
    c, s = math.cos(theta), math.sin(theta)
    K = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    T = np.eye(4)
    T[:3, :3] = np.eye(3) + s * K + (1.0 - c) * (K @ K)
    return T


def _finger_tip_in_hand(finger: str, drivers: dict) -> np.ndarray:
    """Ponta REAL do dedo em hand_base_link via a cadeia URDF do dedo."""
    ch = _FINGER_CHAINS[finger]
    T = np.eye(4)
    for (M, axis, mult, off, drv) in ch['steps']:
        q = mult * float(drivers.get(drv, 0.0)) + off
        T = T @ _T_from12(M) @ _axis_rot(axis, q)
    T = T @ _T_from12(ch['post'])
    return T[:3, :3] @ np.asarray(ch['tip'], dtype=float) + T[:3, 3]


def hand_fk(hand_state: dict) -> dict[str, np.ndarray]:
    """FK real da mão COVVI para um estado de juntas.

    Args:
        hand_state: {'Thumb','Index','Middle','Ring','Little','Rotate'} em rad
                    (ângulo do driver, 0 = aberto). Chaves ausentes = 0.
    Returns:
        Dict com 'tip_<finger>' (ponta real via cadeia URDF), 'mcp_<finger>'
        (pivô proximal) e 'palm_center' (centróide dos MCPs). Todos (3,) em
        metros no frame hand_base_link.
    """
    out: dict[str, np.ndarray] = {}
    for finger in ('Thumb', 'Index', 'Middle', 'Ring', 'Little'):
        out['tip_' + finger] = _finger_tip_in_hand(finger, hand_state)
        out['mcp_' + finger] = np.array(_HAND_MCP[finger], dtype=float)
    out['palm_center'] = np.mean(
        [out['mcp_' + f] for f in ('Thumb', 'Index', 'Middle', 'Ring', 'Little')],
        axis=0)
    return out


def grasp_center_in_hand(hand_state: dict, grip_type: str) -> np.ndarray:
    """Centro do grasp (ponto de contato com o objeto) em hand_base_link."""
    fks = hand_fk(hand_state)
    grip_type = grip_type.lower()
    if 'fingertip' in grip_type or 'pinch' in grip_type:
        pts = [fks['tip_Thumb'], fks['tip_Index']]
    elif 'claw' in grip_type or 'tripod' in grip_type:
        pts = [fks['tip_Thumb'], fks['tip_Index'], fks['tip_Middle']]
    else:  # palm / cylindrical / default
        pts = [fks[f'tip_{f}'] for f in
               ('Thumb', 'Index', 'Middle', 'Ring', 'Little')]
        pts.append(fks['palm_center'])
    return np.mean(pts, axis=0)


def hand_ik(grasp_type: str, obj_diameter: float = 0.0,
            primitive: str | None = None) -> dict[str, float]:
    """IK da mão COVVI: retorna driver joints (rad) para o tipo de grasp.

    `primitive` ('cylinder' | 'box' | 'sphere' | None) vem do ajuste de
    primitiva do `object_detector`. Quando informado, o fechamento deixa de
    ser um escalar UNIFORME e passa a ser DIFERENCIAL por dedo, conforme a
    oposição que a forma pede:
      cylinder  dedos envolvem (escala cheia), polegar opõe (escala menor);
      box       polegar + índice/médio prensam, anelar/mínimo curvam menos;
      sphere    todos parecidos, curvatura levemente menor nos dedos externos.
    `primitive=None` mantém EXATAMENTE o comportamento anterior (sem regressão).
    """
    cfg = dict(HAND_CONFIGS[grasp_type])
    if obj_diameter <= 0.0 or grasp_type == 'open':
        return cfg

    _NOMINAL_DIAM = {
        'pinch': 0.010, 'cylindrical': 0.070, 'spherical': 0.060,
        'palm_grip': 0.064, 'claw_grip': 0.050, 'fingertip_grip': 0.010,
    }
    d_nom = _NOMINAL_DIAM.get(grasp_type, obj_diameter)
    if abs(d_nom) < 1e-9 or abs(obj_diameter - d_nom) < 5e-3:
        return cfg

    s = float(np.clip(obj_diameter / d_nom, 0.50, 1.30))

    if primitive is None:
        per_joint = {j: s for j in ('Thumb', 'Index', 'Middle', 'Ring', 'Little')}
    else:
        # atenuação da escala em torno de 1.0 (0.6 → dedo segue 60 % do desvio)
        def att(frac: float) -> float:
            return float(np.clip(1.0 + frac * (s - 1.0), 0.50, 1.30))
        p = primitive.lower()
        if 'cyl' in p:
            per_joint = {'Thumb': att(0.6), 'Index': s, 'Middle': s,
                         'Ring': s, 'Little': s}
            cfg['Rotate'] = float(np.clip(cfg.get('Rotate', 0.0) * att(0.5),
                                          HAND_LOWER['Rotate'], HAND_LIMITS['Rotate']))
        elif 'box' in p:
            per_joint = {'Thumb': s, 'Index': s, 'Middle': s,
                         'Ring': att(0.5), 'Little': att(0.5)}
        else:  # sphere / desconhecido
            per_joint = {'Thumb': s, 'Index': s, 'Middle': s,
                         'Ring': att(0.8), 'Little': att(0.8)}
            cfg['Rotate'] = float(np.clip(cfg.get('Rotate', 0.0) * att(0.5),
                                          HAND_LOWER['Rotate'], HAND_LIMITS['Rotate']))

    for j, sj in per_joint.items():
        cfg[j] = float(np.clip(cfg[j] * sj, HAND_LOWER[j], HAND_LIMITS[j]))

    return cfg
