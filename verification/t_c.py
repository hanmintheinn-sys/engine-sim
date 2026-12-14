#!/usr/bin/env python3
"""
Workstream C Reference Verification Script (K1-K6)
Kinematics, Multi-Cylinder Dynamics, Valvetrain & 3D Coupling

Clean-room first-principles implementation in pure Python stdlib (float64).
Verifies every equation in ENGINE_SOLVER_SPEC.md Section 6 and records
exact measured values for VALIDATION_TEST_SUITE.md Section 9.

Usage:
    python3 verification/t_c.py
    python3 verification/t_c.py K1 K2 K3 K4 K5 K6
    python3 verification/t_c.py --json verification/k_results.json
"""

import argparse
import json
import math
import sys
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

# ---------------------------------------------------------------------------
# Physical constants & provenance
# ---------------------------------------------------------------------------
P_ATM = 101325.0          # [VERIFIED: ISO standard atmosphere, Pa]
PI = math.pi
TWO_PI = 2.0 * math.pi
FOUR_PI = 4.0 * math.pi


def clamp(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else (hi if x > hi else x)


def smoothstep5(t: float) -> float:
    """C^2 quintic smoothstep on [0, 1]."""
    t = clamp(t, 0.0, 1.0)
    return t * t * t * (10.0 + t * (-15.0 + 6.0 * t))


# ===========================================================================
# 1. Exact Slider-Crank Kinematics & Forces (core_kin)
# ===========================================================================

@dataclass
class CylinderGeom:
    bore: float             # B [m]
    stroke: float           # S [m] (nominal 2*r)
    conrod: float           # l [m]
    cr: float               # compression ratio [-]
    e_pin: float = 0.0      # wrist-pin offset [m]
    m_piston: float = 0.32  # piston + pin + rings [kg]
    m_rod: float = 0.48     # total conrod mass [kg]
    rod_com_frac: float = 0.30  # l_c / l from crankpin; rec = rod_com_frac*m_rod
    # Derived fields populated in __post_init__
    r: float = field(init=False)
    A_p: float = field(init=False)
    m_recip: float = field(init=False)
    m_rot: float = field(init=False)
    theta_tdc: float = field(init=False)
    theta_bdc: float = field(init=False)
    s_tdc: float = field(init=False)
    s_bdc: float = field(init=False)
    S_eff: float = field(init=False)
    V_d: float = field(init=False)
    V_c: float = field(init=False)

    def __post_init__(self) -> None:
        self.r = 0.5 * self.stroke
        if self.conrod <= self.r + abs(self.e_pin):
            raise ValueError(
                f"Invalid slider-crank geometry: l={self.conrod} <= r+|e_pin|={self.r + abs(self.e_pin)}"
            )
        if self.cr <= 1.0:
            raise ValueError(f"Compression ratio must exceed 1.0, got {self.cr}")
        self.A_p = 0.25 * PI * self.bore * self.bore
        self.m_recip = self.m_piston + self.rod_com_frac * self.m_rod
        self.m_rot = (1.0 - self.rod_com_frac) * self.m_rod
        # Exact TDC and BDC angles & heights when e_pin != 0
        self.theta_tdc = math.asin(self.e_pin / (self.conrod + self.r))
        self.theta_bdc = PI + math.asin(self.e_pin / (self.conrod - self.r))
        self.s_tdc = math.sqrt((self.conrod + self.r) ** 2 - self.e_pin ** 2)
        self.s_bdc = math.sqrt((self.conrod - self.r) ** 2 - self.e_pin ** 2)
        self.S_eff = self.s_tdc - self.s_bdc
        self.V_d = self.A_p * self.S_eff
        self.V_c = self.V_d / (self.cr - 1.0)


@dataclass
class KinSample:
    theta_cyl: float
    s: float
    ds_dth: float
    d2s_dth2: float
    phi: float
    dphi_dth: float
    d2phi_dth2: float
    V: float
    dV_dth: float


def eval_slider_crank(geo: CylinderGeom, theta_cyl: float) -> KinSample:
    """
    Exact slider-crank position, velocity ratio, acceleration ratio,
    conrod angle and derivatives, and cylinder volume.

    Convention (right-handed, +Y bore axis up, +Z crank axis):
      crankpin = (r*sin(theta), r*cos(theta))
      wristpin = (e_pin, s(theta))
      rod vector (pin->wrist) = (-l*sin(phi), l*cos(phi))
    """
    r = geo.r
    l = geo.conrod
    e = geo.e_pin

    sin_t = math.sin(theta_cyl)
    cos_t = math.cos(theta_cyl)

    u = r * sin_t - e
    u_p = r * cos_t
    u_pp = -r * sin_t

    D_sq = l * l - u * u
    D = math.sqrt(D_sq)
    inv_D = 1.0 / D
    inv_D3 = inv_D / D_sq

    s = r * cos_t + D
    D_p = -u * u_p * inv_D
    ds_dth = -r * sin_t + D_p

    D_pp = -u * u_pp * inv_D - (l * l) * (u_p * u_p) * inv_D3
    d2s_dth2 = -r * cos_t + D_pp

    phi = math.atan2(u, D)
    dphi_dth = u_p * inv_D
    d2phi_dth2 = u_pp * inv_D + u * (u_p * u_p) * inv_D3

    V = geo.V_c + geo.A_p * (geo.s_tdc - s)
    dV_dth = -geo.A_p * ds_dth

    return KinSample(
        theta_cyl=theta_cyl,
        s=s,
        ds_dth=ds_dth,
        d2s_dth2=d2s_dth2,
        phi=phi,
        dphi_dth=dphi_dth,
        d2phi_dth2=d2phi_dth2,
        V=V,
        dV_dth=dV_dth,
    )


@dataclass
class CylForceSample:
    tau_gas: float
    tau_inertia: float
    F_rod: float         # axial compressive rod load [N]
    F_side: float        # piston-on-liner lateral thrust (local +x) [N]
    F_pin_lx: float      # force on crankpin in cylinder local x [N]
    F_pin_ly: float      # force on crankpin in cylinder local y [N]
    F_pin_gx: float      # force on crankpin in global X [N]
    F_pin_gy: float      # force on crankpin in global Y [N]
    F_pin_rad: float     # radial outward component on pin [N]
    F_pin_tan: float     # tangential (+theta) component on pin [N]


def eval_cylinder_forces(
    geo: CylinderGeom,
    kin: KinSample,
    p_cyl: float,
    omega: float,
    alpha: float,
    bank_angle: float,
    p_atm: float = P_ATM,
) -> CylForceSample:
    """
    Compute exact gas torque, reciprocating inertia torque, conrod axial load,
    piston side thrust, and 2D crankpin force vectors (local & global).
    alpha = d(omega)/dt.
    """
    s_ddot = kin.d2s_dth2 * (omega * omega) + kin.ds_dth * alpha
    dp = p_cyl - p_atm

    # Exact gas torque: tau_gas = -(p - p_atm)*A_p*(ds/dth) = (p - p_atm)*(dV/dth)
    tau_gas = -dp * geo.A_p * kin.ds_dth

    # Reciprocating inertia torque: tau_inertia = -m_recip * omega^2 * ds/dth * d2s/dth2
    tau_inertia = -geo.m_recip * (omega * omega) * kin.ds_dth * kin.d2s_dth2

    # Net vertical load transmitted from wrist pin to conrod
    cos_phi = math.cos(kin.phi)
    sin_phi = math.sin(kin.phi)
    tan_phi = sin_phi / cos_phi
    F_vertical = dp * geo.A_p + geo.m_recip * s_ddot

    F_rod = F_vertical / cos_phi
    F_side = -F_vertical * tan_phi  # piston pushes on wall in -x when F_rod > 0, phi > 0

    # Rod force on crankpin in local (x, y)
    F_rod_pin_lx = F_vertical * tan_phi
    F_rod_pin_ly = -F_vertical

    # Rotating big-end mass inertial load on crankpin in local (x, y)
    th = kin.theta_cyl
    sin_t = math.sin(th)
    cos_t = math.cos(th)
    r = geo.r
    F_rot_lx = geo.m_rot * r * (omega * omega * sin_t - alpha * cos_t)
    F_rot_ly = geo.m_rot * r * (omega * omega * cos_t + alpha * sin_t)

    F_pin_lx = F_rod_pin_lx + F_rot_lx
    F_pin_ly = F_rod_pin_ly + F_rot_ly

    # Local -> Global rotation by bank_angle (clockwise from +Y toward +X)
    # y_local = (sin(b), cos(b)), x_local = (cos(b), -sin(b))
    cb = math.cos(bank_angle)
    sb = math.sin(bank_angle)
    F_pin_gx = F_pin_lx * cb + F_pin_ly * sb
    F_pin_gy = -F_pin_lx * sb + F_pin_ly * cb

    # Radial & tangential components on crankpin in local frame
    # e_r = (sin(th), cos(th)), e_t = (cos(th), -sin(th))
    F_pin_rad = F_pin_lx * sin_t + F_pin_ly * cos_t
    F_pin_tan = F_pin_lx * cos_t - F_pin_ly * sin_t

    return CylForceSample(
        tau_gas=tau_gas,
        tau_inertia=tau_inertia,
        F_rod=F_rod,
        F_side=F_side,
        F_pin_lx=F_pin_lx,
        F_pin_ly=F_pin_ly,
        F_pin_gx=F_pin_gx,
        F_pin_gy=F_pin_gy,
        F_pin_rad=F_pin_rad,
        F_pin_tan=F_pin_tan,
    )


# ===========================================================================
# 2. Multi-Cylinder Layouts, Firing Orders & Shaking Balance
# ===========================================================================

@dataclass
class Counterweight:
    m_r: float       # equivalent mass*radius [kg*m]
    phase: float     # angular phase relative to master crank [rad]
    z_pos: float     # axial coordinate [m]


@dataclass
class CrankConfig:
    name: str
    geo: CylinderGeom
    n_cyl: int
    n_pins: int
    n_strokes: int
    bank_angles: List[float]     # [rad] per cylinder
    pin_phases: List[float]      # [rad] crankpin global phase offset per cylinder
    fire_offsets: List[float]    # [rad] firing TDC master crank angle in [0, 4*pi)
    z_pos: List[float]           # [m] axial cylinder center position
    pin_ids: List[int]           # shared crankpin index per cylinder
    J_crank: float               # rotational inertia of crank+flywheel (excl. rod rotating ends) [kg*m^2]
    counterweights: List[Counterweight] = field(default_factory=list)
    J_rot: float = field(init=False)

    def __post_init__(self) -> None:
        if not (
            len(self.bank_angles)
            == len(self.pin_phases)
            == len(self.fire_offsets)
            == len(self.z_pos)
            == len(self.pin_ids)
            == self.n_cyl
        ):
            raise ValueError("CrankConfig array length mismatch")
        # Validate crankpin/bank/firing consistency:
        # theta_cyl = theta + pin_phase - bank_angle == 0 (mod 2*pi) at theta = fire_offset
        for k in range(self.n_cyl):
            diff = (self.fire_offsets[k] + self.pin_phases[k] - self.bank_angles[k]) % TWO_PI
            err = min(diff, TWO_PI - diff)
            if err > 1e-9:
                raise ValueError(
                    f"{self.name} cyl {k}: inconsistent firing offset vs pin_phase-bank_angle (err={err})"
                )
        self.J_rot = self.J_crank + self.n_cyl * self.geo.m_rot * (self.geo.r ** 2)


def make_layout(
    layout: str,
    geo: CylinderGeom,
    J_crank: float = 0.14,
    bore_pitch: float = 0.100,
    with_counterweights: bool = True,
) -> CrankConfig:
    """
    Factory for standard multi-cylinder configurations:
    1CYL, I2, V2, I3, I4, V4, I5, I6, V6, V8.
    Convention: theta_cyl = theta + pin_phase - bank_angle.
    """
    d = math.radians
    if layout == "1CYL":
        cws = []
        if with_counterweights:
            # Balance rotating mass + 50% primary reciprocating (classical single-cyl factor)
            mr = (geo.m_rot + 0.5 * geo.m_recip) * geo.r
            cws = [Counterweight(mr, PI, 0.0)]
        return CrankConfig(
            "1CYL", geo, 1, 1, 4,
            [0.0], [0.0], [0.0], [0.0], [0], J_crank, cws
        )

    if layout == "I2":
        # 360-deg even-fire parallel twin (0, 360 deg)
        cws = []
        if with_counterweights:
            mr = geo.m_rot * geo.r
            cws = [Counterweight(mr, PI, -0.5 * bore_pitch), Counterweight(mr, PI, 0.5 * bore_pitch)]
        return CrankConfig(
            "I2", geo, 2, 2, 4,
            [0.0, 0.0], [0.0, 0.0], [0.0, TWO_PI],
            [-0.5 * bore_pitch, 0.5 * bore_pitch], [0, 1], J_crank, cws
        )

    if layout == "V2":
        # 90-deg V-twin, shared crankpin (odd fire: 0, 450 deg)
        b = [d(-45.0), d(45.0)]
        p = [d(315.0), d(315.0)]
        f = [d(0.0), d(450.0)]
        z = [-0.012, 0.012]
        cws = []
        if with_counterweights:
            mr = (2.0 * geo.m_rot + geo.m_recip) * geo.r
            cws = [Counterweight(mr, d(135.0), 0.0)]
        return CrankConfig("V2", geo, 2, 1, 4, b, p, f, z, [0, 0], J_crank, cws)

    if layout == "I3":
        # 120-deg crank, firing 1-2-3 (0, 240, 480 deg)
        b = [0.0, 0.0, 0.0]
        f = [d(0.0), d(240.0), d(480.0)]
        p_deg = [(-d_deg) % 360.0 for d_deg in [0.0, 240.0, 480.0]]
        p = [d(x) for x in p_deg]
        z = [-bore_pitch, 0.0, bore_pitch]
        cws = []
        if with_counterweights:
            for k in range(3):
                cws.append(Counterweight(geo.m_rot * geo.r, d((p_deg[k] + 180.0) % 360.0), z[k]))
        return CrankConfig("I3", geo, 3, 3, 4, b, p, f, z, [0, 1, 2], J_crank, cws)

    if layout == "I4":
        # Flat-plane I4, firing 1-3-4-2: cyls 0,1,2,3 fire at 0, 540, 180, 360
        b = [0.0, 0.0, 0.0, 0.0]
        f = [d(0.0), d(540.0), d(180.0), d(360.0)]
        p_deg = [(-d_deg) % 360.0 for d_deg in [0.0, 540.0, 180.0, 360.0]]
        p = [d(x) for x in p_deg]  # [0, 180, 180, 0]
        z = [-1.5 * bore_pitch, -0.5 * bore_pitch, 0.5 * bore_pitch, 1.5 * bore_pitch]
        cws = []
        if with_counterweights:
            for k in range(4):
                cws.append(Counterweight(geo.m_rot * geo.r, d((p_deg[k] + 180.0) % 360.0), z[k]))
        return CrankConfig("I4", geo, 4, 4, 4, b, p, f, z, [0, 1, 2, 3], J_crank, cws)

    if layout == "V4":
        # 90-deg V4, 2 shared pins 180-deg apart
        b = [d(-45.0), d(45.0), d(-45.0), d(45.0)]
        p_deg = [315.0, 315.0, 135.0, 135.0]
        p = [d(x) for x in p_deg]
        f = [d(0.0), d(90.0), d(540.0), d(630.0)]
        z = [-0.5 * bore_pitch, -0.5 * bore_pitch, 0.5 * bore_pitch, 0.5 * bore_pitch]
        cws = []
        if with_counterweights:
            mr = (2.0 * geo.m_rot + geo.m_recip) * geo.r
            cws = [
                Counterweight(mr, d((p_deg[0] + 180.0) % 360.0), -0.5 * bore_pitch),
                Counterweight(mr, d((p_deg[2] + 180.0) % 360.0), 0.5 * bore_pitch),
            ]
        return CrankConfig("V4", geo, 4, 2, 4, b, p, f, z, [0, 0, 1, 1], J_crank, cws)

    if layout == "I5":
        # 72-deg crank, firing 1-2-4-5-3 -> cyls 0,1,2,3,4 fire at 0, 144, 576, 288, 432
        b = [0.0] * 5
        f = [d(0.0), d(144.0), d(576.0), d(288.0), d(432.0)]
        p_deg = [(-d_deg) % 360.0 for d_deg in [0.0, 144.0, 576.0, 288.0, 432.0]]
        p = [d(x) for x in p_deg]
        z = [(k - 2.0) * bore_pitch for k in range(5)]
        cws = []
        if with_counterweights:
            for k in range(5):
                cws.append(Counterweight(geo.m_rot * geo.r, d((p_deg[k] + 180.0) % 360.0), z[k]))
        return CrankConfig("I5", geo, 5, 5, 4, b, p, f, z, [0, 1, 2, 3, 4], J_crank, cws)

    if layout == "I6":
        # Symmetric I6, firing 1-5-3-6-2-4 -> cyls 0..5 fire at 0, 480, 240, 600, 120, 360
        b = [0.0] * 6
        f = [d(0.0), d(480.0), d(240.0), d(600.0), d(120.0), d(360.0)]
        p_deg = [(-d_deg) % 360.0 for d_deg in [0.0, 480.0, 240.0, 600.0, 120.0, 360.0]]
        p = [d(x) for x in p_deg]  # [0, 240, 120, 120, 240, 0]
        z = [(k - 2.5) * bore_pitch for k in range(6)]
        cws = []
        if with_counterweights:
            for k in range(6):
                cws.append(Counterweight(geo.m_rot * geo.r, d((p_deg[k] + 180.0) % 360.0), z[k]))
        return CrankConfig("I6", geo, 6, 6, 4, b, p, f, z, [0, 1, 2, 3, 4, 5], J_crank, cws)

    if layout == "V6":
        # 60-deg even-fire split-pin V6 (1-2-3-4-5-6 every 120 deg)
        b_deg = [30.0, -30.0, 30.0, -30.0, 30.0, -30.0]
        f_deg = [0.0, 120.0, 240.0, 360.0, 480.0, 600.0]
        b = [d(x) for x in b_deg]
        f = [d(x) for x in f_deg]
        p_deg = [(b_deg[k] - f_deg[k]) % 360.0 for k in range(6)]
        p = [d(x) for x in p_deg]
        z = [-2.5 * bore_pitch * 0.5, -2.0 * bore_pitch * 0.5,
             -0.5 * bore_pitch * 0.5,  0.5 * bore_pitch * 0.5,
              2.0 * bore_pitch * 0.5,  2.5 * bore_pitch * 0.5]
        cws = []
        if with_counterweights:
            for k in range(6):
                cws.append(Counterweight(geo.m_rot * geo.r, d((p_deg[k] + 180.0) % 360.0), z[k]))
        return CrankConfig("V6", geo, 6, 6, 4, b, p, f, z, [0, 1, 2, 3, 4, 5], J_crank, cws)

    if layout == "V8":
        # Classic 90-deg cross-plane V8, firing 1-8-4-3-6-5-7-2
        b = [d(45.0), d(-45.0)] * 4
        pin_p_deg = [45.0, 135.0, 315.0, 225.0]
        pin_p = [d(x) for x in pin_p_deg]
        pin_ids = [0, 0, 1, 1, 2, 2, 3, 3]
        p = [pin_p[pid] for pid in pin_ids]
        f = [d(0.0), d(630.0), d(270.0), d(180.0), d(450.0), d(360.0), d(540.0), d(90.0)]
        z_pairs = [-1.5 * bore_pitch, -0.5 * bore_pitch, 0.5 * bore_pitch, 1.5 * bore_pitch]
        z = [z_pairs[pid] for pid in pin_ids]
        cws = []
        if with_counterweights:
            mr = (2.0 * geo.m_rot + geo.m_recip) * geo.r
            for pid in range(4):
                cws.append(Counterweight(mr, d((pin_p_deg[pid] + 180.0) % 360.0), z_pairs[pid]))
        return CrankConfig("V8", geo, 8, 4, 4, b, p, f, z, pin_ids, J_crank, cws)

    raise ValueError(f"Unknown layout: {layout}")


@dataclass
class ShakingBalanceSample:
    F1_x: float
    F1_y: float
    F2_x: float
    F2_y: float
    M1_x: float
    M1_y: float
    M2_x: float
    M2_y: float
    F_exact_x: float
    F_exact_y: float
    M_exact_x: float
    M_exact_y: float


def eval_shaking_balance(cfg: CrankConfig, theta: float, omega: float) -> ShakingBalanceSample:
    """
    Evaluate primary (1st harmonic), secondary (2nd harmonic), and exact shaking
    forces (global X, Y) and rocking couples (M_x, M_y) on the engine block at constant omega.
    """
    geo = cfg.geo
    r = geo.r
    lam = r / geo.conrod
    w2 = omega * omega

    F1_x = F1_y = 0.0
    F2_x = F2_y = 0.0
    M1_x = M1_y = 0.0
    M2_x = M2_y = 0.0
    Fx_ex = Fy_ex = 0.0
    Mx_ex = My_ex = 0.0

    for k in range(cfg.n_cyl):
        bk = cfg.bank_angles[k]
        pk = cfg.pin_phases[k]
        zk = cfg.z_pos[k]
        th_k = theta + pk - bk
        yx = math.sin(bk)
        yy = math.cos(bk)

        # Primary reciprocating force along bore axis + rotating crankpin mass along pin vector
        f1_rec = geo.m_recip * r * w2 * math.cos(th_k)
        f1_rec_x = f1_rec * yx
        f1_rec_y = f1_rec * yy

        th_pin = theta + pk
        f_rot_x = geo.m_rot * r * w2 * math.sin(th_pin)
        f_rot_y = geo.m_rot * r * w2 * math.cos(th_pin)

        f1_kx = f1_rec_x + f_rot_x
        f1_ky = f1_rec_y + f_rot_y

        F1_x += f1_kx
        F1_y += f1_ky
        M1_x += -zk * f1_ky
        M1_y += zk * f1_kx

        # Secondary harmonic reciprocating force (lambda * cos(2*theta_k))
        f2_rec = geo.m_recip * r * w2 * lam * math.cos(2.0 * th_k)
        f2_kx = f2_rec * yx
        f2_ky = f2_rec * yy
        F2_x += f2_kx
        F2_y += f2_ky
        M2_x += -zk * f2_ky
        M2_y += zk * f2_kx

        # Exact non-approximated shaking force (-m_recip * d2s/dth2 * omega^2 + F_rot)
        kin = eval_slider_crank(geo, th_k)
        f_ex_rec = -geo.m_recip * kin.d2s_dth2 * w2
        f_ex_kx = f_ex_rec * yx + f_rot_x
        f_ex_ky = f_ex_rec * yy + f_rot_y
        Fx_ex += f_ex_kx
        Fy_ex += f_ex_ky
        Mx_ex += -zk * f_ex_ky
        My_ex += zk * f_ex_kx

    # Add counterweight forces (pure 1st-order rotating vectors)
    for cw in cfg.counterweights:
        th_cw = theta + cw.phase
        fcw_x = cw.m_r * w2 * math.sin(th_cw)
        fcw_y = cw.m_r * w2 * math.cos(th_cw)
        F1_x += fcw_x
        F1_y += fcw_y
        M1_x += -cw.z_pos * fcw_y
        M1_y += cw.z_pos * fcw_x
        Fx_ex += fcw_x
        Fy_ex += fcw_y
        Mx_ex += -cw.z_pos * fcw_y
        My_ex += cw.z_pos * fcw_x

    return ShakingBalanceSample(
        F1_x, F1_y, F2_x, F2_y, M1_x, M1_y, M2_x, M2_y,
        Fx_ex, Fy_ex, Mx_ex, My_ex
    )


# ===========================================================================
# 3. Valvetrain C^2 Kinematics & Valve Float (core_valve_kin)
# ===========================================================================

@dataclass
class ValvetrainParams:
    theta_ivo: float        # [rad] in cycle [0, 4*pi) or signed aTDC
    dur_in: float           # [rad]
    L_max_in: float         # [m]
    theta_evo: float        # [rad]
    dur_ex: float           # [rad]
    L_max_ex: float         # [m]
    F_preload: float        # [N]
    k_s: float              # [N/m]
    m_vt: float             # effective mass at valve [kg]
    recess_clear: float     # piston-to-valve installed clearance at TDC [m]
    valve_cant_angle: float = 0.0  # angle to bore axis [rad]


def eval_valve_c2(theta_rel: float, dur: float, L_max: float) -> Tuple[float, float, float]:
    """
    Smooth C^2 dwell-rise-dwell symmetric polynomial lift curve on [0, dur]:
      xi = theta_rel / dur in [0, 1]
      L(xi) = L_max * [4 * xi * (1 - xi)]^3 = L_max * 64 * xi^3 * (1 - xi)^3
    Satisfies L = dL/dth = d2L/dth2 = 0 exactly at xi = 0 and xi = 1.
    Returns (L [m], dL/dtheta [m/rad], d2L/dtheta2 [m/rad^2]).
    """
    if theta_rel <= 0.0 or theta_rel >= dur or dur <= 0.0:
        return 0.0, 0.0, 0.0
    xi = theta_rel / dur
    w = xi - 0.5
    u = 1.0 - 4.0 * w * w   # = 4*xi*(1 - xi), in [0, 1]
    u2 = u * u
    inv_d = 1.0 / dur
    inv_d2 = inv_d * inv_d

    # f(w) = (1 - 4*w^2)^3 = u^3
    # df/dw = 3 * u^2 * (-8*w) = -24 * w * u^2
    # d2f/dw2 = -24 * u^2 - 24 * w * (2 * u * (-8*w)) = -24*u^2 + 384*w^2*u
    L = L_max * (u2 * u)
    dL_dth = L_max * (-24.0 * w * u2) * inv_d
    d2L_dth2 = L_max * (-24.0 * u2 + 384.0 * w * w * u) * inv_d2
    return L, dL_dth, d2L_dth2


def eval_valve_dynamics(
    L: float, d2L_dth2: float, omega: float, F_preload: float, k_s: float, m_vt: float
) -> Tuple[float, float, float, bool]:
    """
    F_spring = F_preload + k_s * L
    a_sep = -d2L/dt2 = -omega^2 * d2L/dtheta2   (positive nose deceleration)
    F_contact = F_spring - m_vt * a_sep = F_spring + m_vt * omega^2 * d2L/dtheta2
    """
    F_spring = F_preload + k_s * L
    a_sep = -(omega * omega) * d2L_dth2
    F_contact = F_spring - m_vt * a_sep
    return F_spring, a_sep, F_contact, (F_contact <= 0.0)


def analytical_float_omega(dur: float, L_max: float, F_preload: float, k_s: float, m_vt: float) -> float:
    """Exact closed-form critical float angular velocity [rad/s] for [4*xi*(1-xi)]^3."""
    return dur * math.sqrt((F_preload + k_s * L_max) / (24.0 * m_vt * L_max))


# ===========================================================================
# 4. Crankshaft Rotational Dynamics, Friction & Fixed-Step RK4
# ===========================================================================

def eval_J_eff_and_grad(cfg: CrankConfig, theta: float) -> Tuple[float, float]:
    """Return (J_eff(theta), dJ_eff/dtheta(theta))."""
    J_eff = cfg.J_rot
    dJ_dth = 0.0
    m_rec = cfg.geo.m_recip
    for k in range(cfg.n_cyl):
        th_k = theta + cfg.pin_phases[k] - cfg.bank_angles[k]
        kin = eval_slider_crank(cfg.geo, th_k)
        J_eff += m_rec * (kin.ds_dth * kin.ds_dth)
        dJ_dth += 2.0 * m_rec * kin.ds_dth * kin.d2s_dth2
    return J_eff, dJ_dth


def petroff_bearing_loss(mu: float, omega: float, D: float, L: float, c: float) -> Tuple[float, float]:
    """
    First-principles Petroff journal bearing torque & power:
      tau_shear = mu * omega * r / c
      T_petroff = tau_shear * (2*pi*r*L) * r = pi * mu * omega * D^3 * L / (4*c)
      P_petroff = T_petroff * omega = pi^3 * mu * N_rps^2 * D^3 * L / c
    """
    T_p = PI * mu * omega * (D ** 3) * L / (4.0 * c)
    P_p = T_p * omega
    return T_p, P_p


def chen_flynn_torque(
    cfg: CrankConfig,
    omega: float,
    p_max_pa: float,
    a_bar: float = 0.50,
    b_bar: float = 5.0e-3,
    c_bar: float = 0.060,
    d_bar: float = 1.5e-3,
    omega_eps: float = 10.0,
) -> float:
    """
    Smooth Chen-Flynn friction torque opposing rotation [N*m].
    S_p = S * omega / pi (signed, no RPM inside core).
    Uses tanh(omega / omega_eps) on Coulomb/peak terms and odd omega*|omega| on quadratic term.
    """
    S = cfg.geo.stroke
    Sp = S * omega / PI
    Sp_abs = abs(Sp)
    p_bar = p_max_pa * 1.0e-5
    fmep_bar = (a_bar + b_bar * p_bar) * math.tanh(omega / omega_eps) + c_bar * Sp + d_bar * Sp * Sp_abs
    fmep_pa = 1.0e5 * fmep_bar
    V_d_tot = cfg.n_cyl * cfg.geo.V_d
    return fmep_pa * V_d_tot / (PI * cfg.n_strokes)


def rk4_step_crank(
    theta: float,
    omega: float,
    dt: float,
    cfg: CrankConfig,
    rhs_torques_fn,
    include_var_inertia: bool = True,
) -> Tuple[float, float]:
    """
    Classical 4-stage RK4 on (theta, omega) with ZERO omega clamping inside intermediate stages.
    rhs_torques_fn(theta_stage, omega_stage) -> net external torque (tau_gas - tau_fric - tau_acc - tau_load + tau_starter)
    """
    def eval_deriv(th: float, om: float) -> Tuple[float, float]:
        J_eff, dJ_dth = eval_J_eff_and_grad(cfg, th)
        tau_ext = rhs_torques_fn(th, om)
        tau_inert = (-0.5 * dJ_dth * (om * om)) if include_var_inertia else 0.0
        d_om = (tau_ext + tau_inert) / J_eff
        return om, d_om

    k1_th, k1_om = eval_deriv(theta, omega)
    k2_th, k2_om = eval_deriv(theta + 0.5 * dt * k1_th, omega + 0.5 * dt * k1_om)
    k3_th, k3_om = eval_deriv(theta + 0.5 * dt * k2_th, omega + 0.5 * dt * k2_om)
    k4_th, k4_om = eval_deriv(theta + dt * k3_th, omega + dt * k3_om)

    theta_next = theta + (dt / 6.0) * (k1_th + 2.0 * k2_th + 2.0 * k3_th + k4_th)
    omega_next = omega + (dt / 6.0) * (k1_om + 2.0 * k2_om + 2.0 * k3_om + k4_om)
    return theta_next, omega_next


# ===========================================================================
# 5. Pose Buffer Generator (3D CAD / Three.js Contract)
# ===========================================================================

POSE_STRIDE = 8  # theta_crank, y_piston, phi_conrod, lift_in, lift_ex, p_cyl, F_pin_x, F_pin_y


def build_pose_frame(
    cfg: CrankConfig,
    vt: ValvetrainParams,
    theta: float,
    omega: float,
    alpha: float,
    p_cyls: List[float],
) -> List[float]:
    """
    Populate flat POSE_STRIDE * n_cyl float64 buffer in right-handed SI metres
    (+Y bore reference, +Z crank axis).
    """
    buf = [0.0] * (cfg.n_cyl * POSE_STRIDE)
    for k in range(cfg.n_cyl):
        th_k = theta + cfg.pin_phases[k] - cfg.bank_angles[k]
        kin = eval_slider_crank(cfg.geo, th_k)
        frc = eval_cylinder_forces(cfg.geo, kin, p_cyls[k], omega, alpha, cfg.bank_angles[k])
        th_cyc = (theta - cfg.fire_offsets[k]) % FOUR_PI
        # Convert signed cycle angle relative to IVO/EVO into [0, dur]
        rel_in = (th_cyc - (vt.theta_ivo % FOUR_PI)) % FOUR_PI
        rel_ex = (th_cyc - (vt.theta_evo % FOUR_PI)) % FOUR_PI
        L_in, _, _ = eval_valve_c2(rel_in, vt.dur_in, vt.L_max_in)
        L_ex, _, _ = eval_valve_c2(rel_ex, vt.dur_ex, vt.L_max_ex)
        base = k * POSE_STRIDE
        buf[base + 0] = theta
        buf[base + 1] = kin.s
        buf[base + 2] = kin.phi
        buf[base + 3] = L_in
        buf[base + 4] = L_ex
        buf[base + 5] = p_cyls[k]
        buf[base + 6] = frc.F_pin_gx
        buf[base + 7] = frc.F_pin_gy
    return buf


# ===========================================================================
# 6. Validation Tests K1 - K6
# ===========================================================================

def test_k1() -> Dict:
    """K1: Geometry & Exact Derivatives (e_pin = 0 and e_pin = 1.5 mm)."""
    cases = {}
    h = 1.0e-3  # optimal step for 4th-order central FD (~1e-13 combined truncation/roundoff)
    N = 720

    for label, e_pin in [("e_0", 0.0), ("e_1p5mm", 0.0015)]:
        geo = CylinderGeom(bore=0.086, stroke=0.086, conrod=0.143, cr=10.5, e_pin=e_pin)

        kin_tdc = eval_slider_crank(geo, geo.theta_tdc)
        kin_bdc = eval_slider_crank(geo, geo.theta_bdc)
        cr_meas = kin_bdc.V / kin_tdc.V
        cr_err = abs(cr_meas - geo.cr) / geo.cr

        max_ds_err = 0.0
        max_d2s_err = 0.0
        max_dphi_err = 0.0
        max_d2phi_err = 0.0
        max_geom_res = 0.0

        for i in range(N):
            th = TWO_PI * i / N
            c = eval_slider_crank(geo, th)
            # Geometry closure check: (r*sin(th) - e_pin)^2 + (s - r*cos(th))^2 == l^2
            g_res = abs(
                (geo.r * math.sin(th) - geo.e_pin) ** 2
                + (c.s - geo.r * math.cos(th)) ** 2
                - geo.conrod ** 2
            ) / (geo.conrod ** 2)
            max_geom_res = max(max_geom_res, g_res)

            # 4th-order central FD on s, ds_dth, phi, dphi_dth
            p2 = eval_slider_crank(geo, th + 2.0 * h)
            p1 = eval_slider_crank(geo, th + h)
            m1 = eval_slider_crank(geo, th - h)
            m2 = eval_slider_crank(geo, th - 2.0 * h)

            fd_ds = (-p2.s + 8.0 * p1.s - 8.0 * m1.s + m2.s) / (12.0 * h)
            fd_d2s = (-p2.ds_dth + 8.0 * p1.ds_dth - 8.0 * m1.ds_dth + m2.ds_dth) / (12.0 * h)
            fd_dphi = (-p2.phi + 8.0 * p1.phi - 8.0 * m1.phi + m2.phi) / (12.0 * h)
            fd_d2phi = (-p2.dphi_dth + 8.0 * p1.dphi_dth - 8.0 * m1.dphi_dth + m2.dphi_dth) / (12.0 * h)

            max_ds_err = max(max_ds_err, abs(c.ds_dth - fd_ds) / geo.r)
            max_d2s_err = max(max_d2s_err, abs(c.d2s_dth2 - fd_d2s) / geo.r)
            max_dphi_err = max(max_dphi_err, abs(c.dphi_dth - fd_dphi))
            max_d2phi_err = max(max_d2phi_err, abs(c.d2phi_dth2 - fd_d2phi))

        passed = (
            cr_err <= 1e-12
            and abs(kin_tdc.ds_dth) <= 1e-13
            and abs(kin_bdc.ds_dth) <= 1e-13
            and max_ds_err <= 1e-10
            and max_d2s_err <= 1e-10
            and max_dphi_err <= 1e-10
            and max_d2phi_err <= 1e-10
            and max_geom_res <= 1e-14
        )
        cases[label] = {
            "e_pin_m": e_pin,
            "theta_tdc_deg": math.degrees(geo.theta_tdc),
            "theta_bdc_deg": math.degrees(geo.theta_bdc),
            "V_max_over_V_min": cr_meas,
            "cr_rel_err": cr_err,
            "ds_tdc_abs": abs(kin_tdc.ds_dth),
            "ds_bdc_abs": abs(kin_bdc.ds_dth),
            "max_ds_fd4_err": max_ds_err,
            "max_d2s_fd4_err": max_d2s_err,
            "max_dphi_fd4_err": max_dphi_err,
            "max_d2phi_fd4_err": max_d2phi_err,
            "max_geom_rel_res": max_geom_res,
            "pass": passed,
        }

    all_pass = all(c["pass"] for c in cases.values())
    return {"test": "K1", "pass": all_pass, "cases": cases}


def test_k2() -> Dict:
    """K2: Inertia Work Integral & Free-Spin Variable-Inertia Energy Conservation."""
    # K2a: Constant-omega integral of tau_inertia over [0, 2*pi]
    omega_const = 4000.0 * TWO_PI / 60.0
    N_quad = 720
    dth = TWO_PI / N_quad
    work_checks = {}
    for label, e_pin in [("1cyl_e0", 0.0), ("1cyl_e1p5mm", 0.0015)]:
        geo = CylinderGeom(bore=0.086, stroke=0.086, conrod=0.143, cr=10.5, e_pin=e_pin, m_piston=0.35, m_rod=0.50)
        integral_J = 0.0
        peak_tau = 0.0
        for i in range(N_quad):
            th = i * dth
            kin = eval_slider_crank(geo, th)
            tau_i = -geo.m_recip * (omega_const ** 2) * kin.ds_dth * kin.d2s_dth2
            integral_J += tau_i * dth
            peak_tau = max(peak_tau, abs(tau_i))
        work_checks[label] = {
            "integral_J": integral_J,
            "abs_integral_J": abs(integral_J),
            "peak_tau_Nm": peak_tau,
            "pass": abs(integral_J) <= 1e-12 and peak_tau > 10.0,
        }

    # K2b: Free-spinning frictionless slider-crank over 10 revolutions
    # Intentionally low J_crank so omega(theta) visibly oscillates (~10%)
    geo = CylinderGeom(bore=0.086, stroke=0.086, conrod=0.143, cr=10.5, e_pin=0.0015, m_piston=0.38, m_rod=0.52)
    cfg = make_layout("1CYL", geo, J_crank=0.0035, with_counterweights=False)
    theta = 0.0
    omega0 = 200.0
    omega = omega0
    J0, _ = eval_J_eff_and_grad(cfg, theta)
    E0 = 0.5 * J0 * (omega0 ** 2)

    dt = 5.0e-5
    max_rel_E_err = 0.0
    omega_min = omega0
    omega_max = omega0
    steps = 0
    zero_torque = lambda th, om: 0.0

    while theta < 10.0 * TWO_PI:
        theta, omega = rk4_step_crank(theta, omega, dt, cfg, zero_torque, include_var_inertia=True)
        J_cur, _ = eval_J_eff_and_grad(cfg, theta)
        E_cur = 0.5 * J_cur * (omega ** 2)
        rel_err = abs(E_cur - E0) / E0
        max_rel_E_err = max(max_rel_E_err, rel_err)
        omega_min = min(omega_min, omega)
        omega_max = max(omega_max, omega)
        steps += 1

    osc_frac = (omega_max - omega_min) / omega0

    # Negative control: drop the -0.5*(dJ_eff/dtheta)*omega^2 term
    th_nc, om_nc = 0.0, omega0
    max_rel_E_err_nc = 0.0
    for _ in range(steps // 10):  # 1 revolution is already enough to show huge drift
        th_nc, om_nc = rk4_step_crank(th_nc, om_nc, dt, cfg, zero_torque, include_var_inertia=False)
        J_cur, _ = eval_J_eff_and_grad(cfg, th_nc)
        E_cur = 0.5 * J_cur * (om_nc ** 2)
        max_rel_E_err_nc = max(max_rel_E_err_nc, abs(E_cur - E0) / E0)

    k2b_pass = (
        max_rel_E_err <= 1e-9
        and osc_frac >= 0.05
        and max_rel_E_err_nc > 0.05
    )

    return {
        "test": "K2",
        "pass": all(v["pass"] for v in work_checks.values()) and k2b_pass,
        "k2a_work": work_checks,
        "k2b_freespin": {
            "steps": steps,
            "revolutions": theta / TWO_PI,
            "E0_J": E0,
            "max_rel_energy_err": max_rel_E_err,
            "omega_min_rad_s": omega_min,
            "omega_max_rad_s": omega_max,
            "omega_osc_frac": osc_frac,
            "neg_ctrl_dropped_inertia_rel_err": max_rel_E_err_nc,
            "pass": k2b_pass,
        },
    }


def synthetic_fired_pressure(theta_cyc: float, geo: CylinderGeom, fired: bool = True, p_man: float = P_ATM) -> float:
    """
    Smooth C^2 4-pi-periodic thermodynamic pressure profile for K3/K6 tests.
    theta_cyc in [0, 4*pi) where 0 is firing TDC, +pi..+3pi is exhaust/intake, -pi..+pi is closed.
    """
    # Wrap to [-2*pi, +2*pi) around firing TDC = 0
    th = ((theta_cyc + TWO_PI) % FOUR_PI) - TWO_PI
    kin = eval_slider_crank(geo, th)
    # Closed compression/expansion stroke reference [-140 deg, +140 deg]
    th_ivc = math.radians(-140.0)
    th_evo = math.radians(140.0)
    kin_ivc = eval_slider_crank(geo, th_ivc)
    gamma = 1.33

    p_comp = p_man * ((kin_ivc.V / kin.V) ** gamma)
    p_comb = 0.0
    if fired:
        # Smooth Wiebe heat addition around firing TDC (-10 deg to +50 deg)
        th_soc = math.radians(-10.0)
        dur = math.radians(50.0)
        if th > th_soc:
            z = (th - th_soc) / dur
            xb = 1.0 - math.exp(-5.0 * (z ** 3))
        else:
            xb = 0.0
        # Energy density release scaled smoothly by (V_c / V)^gamma
        p_comb = 3.8e6 * xb * ((geo.V_c / kin.V) ** gamma) * (p_man / P_ATM)

    p_closed = p_comp + p_comb
    p_exh = 1.05e5

    # Smooth C^2 blends across EVO (+140..+170 deg), TDC_ex (+350..+360 / -360..-340), IVC (-170..-140 deg)
    blend_w = math.radians(30.0)
    if th_ivc <= th <= th_evo:
        return p_closed
    if th_evo < th < th_evo + blend_w:
        f = smoothstep5((th - th_evo) / blend_w)
        return (1.0 - f) * p_closed + f * p_exh
    if th >= th_evo + blend_w and th <= math.radians(345.0):
        return p_exh
    if th > math.radians(345.0):
        f = smoothstep5((th - math.radians(345.0)) / math.radians(30.0))
        return (1.0 - f) * p_exh + f * p_man
    if th < math.radians(-345.0):
        f = smoothstep5((th + TWO_PI + math.radians(15.0)) / math.radians(30.0))
        return (1.0 - f) * p_exh + f * p_man
    if math.radians(-345.0) <= th < th_ivc - blend_w:
        return p_man
    # IVC closing blend [th_ivc - blend_w, th_ivc]
    f = smoothstep5((th - (th_ivc - blend_w)) / blend_w)
    return (1.0 - f) * p_man + f * p_closed


def test_k3() -> Dict:
    """K3: Torque-Power, IMEP Identity & Shared-Pin V8 Vector Force Sum."""
    # K3a: 4-stroke identity mean(tau_gas) == IMEP * V_d / (4*pi) and P_ind == mean(tau_gas)*omega
    omega = 3000.0 * TWO_PI / 60.0
    N = 1440
    dth = FOUR_PI / N
    k3a_cases = {}

    for label, e_pin in [("e_0", 0.0), ("e_1p5mm", 0.0015)]:
        geo = CylinderGeom(bore=0.086, stroke=0.086, conrod=0.143, cr=10.5, e_pin=e_pin)
        w_ind = 0.0
        tau_sum = 0.0
        for i in range(N):
            th = i * dth
            kin = eval_slider_crank(geo, th)
            p = synthetic_fired_pressure(th, geo, fired=True, p_man=P_ATM)
            dp = p - P_ATM
            tau_g = -dp * geo.A_p * kin.ds_dth
            w_ind += dp * kin.dV_dth * dth
            tau_sum += tau_g * dth

        mean_tau = tau_sum / FOUR_PI
        imep = w_ind / geo.V_d
        tau_from_imep = imep * geo.V_d / FOUR_PI
        P_ind_work = w_ind * omega / FOUR_PI
        P_ind_tau = mean_tau * omega

        rel_tau_err = abs(mean_tau - tau_from_imep) / abs(mean_tau)
        rel_pow_err = abs(P_ind_work - P_ind_tau) / abs(P_ind_work)
        k3a_cases[label] = {
            "W_ind_J": w_ind,
            "IMEP_bar": imep * 1e-5,
            "mean_tau_Nm": mean_tau,
            "tau_from_imep_Nm": tau_from_imep,
            "P_ind_W": P_ind_work,
            "rel_tau_err": rel_tau_err,
            "rel_pow_err": rel_pow_err,
            "pass": rel_tau_err <= 1e-10 and rel_pow_err <= 1e-10 and imep > 5.0e5,
        }

    # K3b: Shared-pin V8 (90 deg bank, cyl 1 & cyl 2 sharing pin 0) vector sum vs scalar sum
    geo_v8 = CylinderGeom(bore=0.092, stroke=0.086, conrod=0.152, cr=10.5, m_piston=0.38, m_rod=0.54)
    cfg_v8 = make_layout("V8", geo_v8)
    omega_v8 = 6000.0 * TWO_PI / 60.0

    F_vec_max = 0.0
    F_scalar_max = 0.0
    max_angle_overstate_pct = 0.0
    max_tan_torque_err = 0.0
    N_v8 = 720
    for i in range(N_v8):
        th = FOUR_PI * i / N_v8
        # Cyl 0 (+45 deg) and Cyl 1 (-45 deg) share pin 0 (pin_phase = +45 deg)
        # Fire offsets: Cyl 0 fires at 0 deg, Cyl 1 fires at 630 deg (-90 deg = 90 deg before Cyl 0)
        Fx_sum = 0.0
        Fy_sum = 0.0
        F_mag_scalar = 0.0
        tau_cyl_sum = 0.0

        for k in (0, 1):
            th_k = th + cfg_v8.pin_phases[k] - cfg_v8.bank_angles[k]
            kin_k = eval_slider_crank(geo_v8, th_k)
            th_cyc = (th - cfg_v8.fire_offsets[k]) % FOUR_PI
            p_k = synthetic_fired_pressure(th_cyc, geo_v8, fired=True, p_man=P_ATM)
            frc = eval_cylinder_forces(geo_v8, kin_k, p_k, omega_v8, 0.0, cfg_v8.bank_angles[k])
            Fx_sum += frc.F_pin_gx
            Fy_sum += frc.F_pin_gy
            F_mag_scalar += math.hypot(frc.F_pin_gx, frc.F_pin_gy)
            tau_cyl_sum += frc.tau_gas + frc.tau_inertia

        F_vec = math.hypot(Fx_sum, Fy_sum)
        F_vec_max = max(F_vec_max, F_vec)
        F_scalar_max = max(F_scalar_max, F_mag_scalar)
        if F_vec > 100.0:
            max_angle_overstate_pct = max(max_angle_overstate_pct, 100.0 * (F_mag_scalar - F_vec) / F_vec)

        # Verify shared pin global tangential force * r == sum of individual cylinder torques
        th_pin = th + cfg_v8.pin_phases[0]
        et_gx = math.cos(th_pin)
        et_gy = -math.sin(th_pin)
        tau_from_pin = geo_v8.r * (Fx_sum * et_gx + Fy_sum * et_gy)
        max_tan_torque_err = max(max_tan_torque_err, abs(tau_from_pin - tau_cyl_sum) / max(1.0, abs(tau_cyl_sum)))

    overstate_pct = 100.0 * (F_scalar_max - F_vec_max) / F_vec_max
    k3b_pass = (
        F_scalar_max > F_vec_max * 1.02
        and max_angle_overstate_pct > 25.0
        and max_tan_torque_err <= 1e-11
    )

    return {
        "test": "K3",
        "pass": all(v["pass"] for v in k3a_cases.values()) and k3b_pass,
        "k3a_identity": k3a_cases,
        "k3b_shared_pin_v8": {
            "F_vec_peak_N": F_vec_max,
            "F_scalar_neg_ctrl_peak_N": F_scalar_max,
            "scalar_overstate_pct": overstate_pct,
            "max_angle_overstate_pct": max_angle_overstate_pct,
            "max_pin_torque_consistency_err": max_tan_torque_err,
            "pass": k3b_pass,
        },
    }


def test_k4() -> Dict:
    """K4: Multi-Cylinder Shaking Balance (I6, Flat-Plane I4, Cross-Plane V8)."""
    geo = CylinderGeom(bore=0.086, stroke=0.072, conrod=0.200, cr=10.5, m_piston=0.35, m_rod=0.45)
    # r = 0.036, l = 0.200 -> lambda = 0.18 (within 2% for exact non-approx peak AND 2nd-harmonic Fourier)
    # Test absolute <= 1e-12 N / N*m at omega = 75 rad/s (~716 rpm idle),
    # and also check relative balance <= 1e-14 at 5000 rpm.
    omega = 75.0
    omega_hi = 5000.0 * TWO_PI / 60.0
    N = 360

    # Verify all 10 layouts construct cleanly and satisfy firing/pin-phase consistency
    all_layouts = ["1CYL", "I2", "V2", "I3", "I4", "V4", "I5", "I6", "V6", "V8"]
    layout_checks = {name: make_layout(name, geo).n_cyl for name in all_layouts}

    # --- 1. I6 (1-5-3-6-2-4) ---
    cfg_i6 = make_layout("I6", geo, with_counterweights=True)
    i6_f1 = i6_f2 = i6_m1 = i6_m2 = i6_m_exact = 0.0
    i6_rel_hi = 0.0
    F_ref_hi = geo.m_recip * geo.r * (omega_hi ** 2)
    for i in range(N):
        th = TWO_PI * i / N
        sb = eval_shaking_balance(cfg_i6, th, omega)
        i6_f1 = max(i6_f1, math.hypot(sb.F1_x, sb.F1_y))
        i6_f2 = max(i6_f2, math.hypot(sb.F2_x, sb.F2_y))
        i6_m1 = max(i6_m1, math.hypot(sb.M1_x, sb.M1_y))
        i6_m2 = max(i6_m2, math.hypot(sb.M2_x, sb.M2_y))
        i6_m_exact = max(i6_m_exact, math.hypot(sb.M_exact_x, sb.M_exact_y))
        sb_hi = eval_shaking_balance(cfg_i6, th, omega_hi)
        i6_rel_hi = max(i6_rel_hi, math.hypot(sb_hi.F1_x, sb_hi.F1_y) / F_ref_hi)
    i6_pass = max(i6_f1, i6_f2, i6_m1, i6_m2, i6_m_exact) <= 1e-12 and i6_rel_hi <= 1e-14

    # --- 2. Flat-plane I4 (1-3-4-2) ---
    cfg_i4 = make_layout("I4", geo, with_counterweights=True)
    lam = geo.r / geo.conrod
    f2_analytic = 4.0 * geo.m_recip * geo.r * (omega ** 2) * lam
    i4_f1 = i4_m1 = i4_m2 = 0.0
    i4_f2_peak = 0.0
    i4_f_exact_peak = 0.0
    # Compute exact 2nd-harmonic Fourier component via discrete orthogonality
    c2_exact_re = 0.0
    c2_exact_im = 0.0
    for i in range(N):
        th = TWO_PI * i / N
        sb = eval_shaking_balance(cfg_i4, th, omega)
        i4_f1 = max(i4_f1, math.hypot(sb.F1_x, sb.F1_y))
        i4_m1 = max(i4_m1, math.hypot(sb.M1_x, sb.M1_y))
        i4_m2 = max(i4_m2, math.hypot(sb.M2_x, sb.M2_y))
        i4_f2_peak = max(i4_f2_peak, math.hypot(sb.F2_x, sb.F2_y))
        i4_f_exact_peak = max(i4_f_exact_peak, math.hypot(sb.F_exact_x, sb.F_exact_y))
        c2_exact_re += sb.F_exact_y * math.cos(2.0 * th) * (2.0 / N)
        c2_exact_im += sb.F_exact_y * math.sin(2.0 * th) * (2.0 / N)

    i4_f2_fourier_exact = math.hypot(c2_exact_re, c2_exact_im)
    # Exact analytical 2nd-harmonic Fourier amplitude of single-cyl s''(theta) for comparison:
    # c2 = (2/pi) * int_0^2pi (-s''/r)*cos(2*th) dth -> sum over 4 cylinders
    f2_single_c2 = 0.0
    for i in range(N):
        th = TWO_PI * i / N
        kin = eval_slider_crank(geo, th)
        f2_single_c2 += (-kin.d2s_dth2 / geo.r) * math.cos(2.0 * th) * (2.0 / N)
    f2_fourier_analytic = 4.0 * geo.m_recip * geo.r * (omega ** 2) * f2_single_c2

    i4_f2_exact_rel_err = abs(i4_f_exact_peak - f2_analytic) / f2_analytic
    i4_f2_harm_rel_err = abs(i4_f2_peak - f2_analytic) / f2_analytic
    i4_f2_fourier_err = abs(i4_f2_fourier_exact - f2_fourier_analytic) / f2_fourier_analytic
    i4_pass = (
        i4_f1 <= 1e-12
        and i4_m1 <= 1e-12
        and i4_m2 <= 1e-12
        and i4_f2_harm_rel_err <= 1e-12
        and i4_f2_fourier_err <= 1e-12
        and i4_f2_exact_rel_err <= 0.02
    )

    # --- 3. Cross-plane V8 (90 deg, 1-8-4-3-6-5-7-2) ---
    cfg_v8_cw = make_layout("V8", geo, with_counterweights=True)
    cfg_v8_nocw = make_layout("V8", geo, with_counterweights=False)
    v8_f1 = v8_f2 = v8_m1 = 0.0
    v8_nocw_m1 = 0.0
    for i in range(N):
        th = TWO_PI * i / N
        sb = eval_shaking_balance(cfg_v8_cw, th, omega)
        sb_nc = eval_shaking_balance(cfg_v8_nocw, th, omega)
        v8_f1 = max(v8_f1, math.hypot(sb.F1_x, sb.F1_y))
        v8_f2 = max(v8_f2, math.hypot(sb.F2_x, sb.F2_y))
        v8_m1 = max(v8_m1, math.hypot(sb.M1_x, sb.M1_y))
        v8_nocw_m1 = max(v8_nocw_m1, math.hypot(sb_nc.M1_x, sb_nc.M1_y))

    v8_pass = v8_f1 <= 1e-12 and v8_m1 <= 1e-12 and v8_f2 <= 1e-12 and v8_nocw_m1 > 50.0

    # --- 4. Phase-2 torsional crankshaft Gershgorin stability bound check ---
    # 4-throw I4 + flywheel: J_throw = 0.008 kg*m^2, J_fw = 0.14 kg*m^2, k_t = 3.5e5 N*m/rad
    J_m = [0.008, 0.008, 0.008, 0.008, 0.14]
    k_t = [3.5e5, 3.5e5, 3.5e5, 4.2e5]
    omega_gersh = max(math.sqrt(2.0 * k_t[m] * (1.0 / J_m[m] + 1.0 / J_m[m + 1])) for m in range(4))
    dt_rk4_torsion_bound = 2.828 / omega_gersh

    return {
        "test": "K4",
        "pass": i6_pass and i4_pass and v8_pass and len(layout_checks) == 10,
        "layouts_verified": layout_checks,
        "I6": {
            "max_F1_N": i6_f1,
            "max_F2_N": i6_f2,
            "max_M1_Nm": i6_m1,
            "max_M2_Nm": i6_m2,
            "max_M_exact_Nm": i6_m_exact,
            "max_F1_rel_5000rpm": i6_rel_hi,
            "pass": i6_pass,
        },
        "I4": {
            "lambda": lam,
            "max_F1_N": i4_f1,
            "max_M1_Nm": i4_m1,
            "max_M2_Nm": i4_m2,
            "F2_analytic_4mrw2lam_N": f2_analytic,
            "F2_2nd_harm_model_N": i4_f2_peak,
            "F2_exact_slider_peak_N": i4_f_exact_peak,
            "F2_exact_vs_4mrw2lam_rel": i4_f2_exact_rel_err,
            "F2_fourier_component_N": i4_f2_fourier_exact,
            "F2_fourier_rel_err": i4_f2_fourier_err,
            "pass": i4_pass,
        },
        "V8": {
            "max_F1_N_with_cw": v8_f1,
            "max_F2_N_with_cw": v8_f2,
            "max_M1_Nm_with_cw": v8_m1,
            "max_M1_Nm_without_cw": v8_nocw_m1,
            "pass": v8_pass,
        },
        "torsional_phase2": {
            "omega_gershgorin_max_rad_s": omega_gersh,
            "dt_rk4_limit_s": dt_rk4_torsion_bound,
        },
    }


def test_k5() -> Dict:
    """K5: Valvetrain C^2 Smoothness & Analytical vs Numerical Valve-Float RPM."""
    vt = ValvetrainParams(
        theta_ivo=math.radians(365.0),     # -355 deg aTDC firing in [0, 720)
        dur_in=math.radians(215.0),
        L_max_in=0.010,
        theta_evo=math.radians(140.0),
        dur_ex=math.radians(215.0),
        L_max_ex=0.0095,
        F_preload=280.0,
        k_s=45000.0,
        m_vt=0.110,
        recess_clear=0.0022,
    )

    # 1. C^2 endpoint checks at IVO, IVC, EVO, EVC and interior non-negativity
    endpoints = {}
    min_lift = 1.0
    eps = 1e-14
    for name, dur, Lmax in [("intake", vt.dur_in, vt.L_max_in), ("exhaust", vt.dur_ex, vt.L_max_ex)]:
        L0, dL0, d2L0 = eval_valve_c2(0.0, dur, Lmax)
        L0p, dL0p, d2L0p = eval_valve_c2(eps, dur, Lmax)
        L1, dL1, d2L1 = eval_valve_c2(dur, dur, Lmax)
        L1m, dL1m, d2L1m = eval_valve_c2(dur - eps, dur, Lmax)
        # Also verify FD2 smoothness across the boundary using h = 1e-4 rad
        h = 1e-4
        _, dLp, _ = eval_valve_c2(h, dur, Lmax)
        _, dLm, _ = eval_valve_c2(-h, dur, Lmax)
        endpoints[name] = {
            "open_L": max(abs(L0), abs(L0p)),
            "open_dL": max(abs(dL0), abs(dL0p)),
            "open_d2L": max(abs(d2L0), abs(d2L0p)),
            "close_L": max(abs(L1), abs(L1m)),
            "close_dL": max(abs(dL1), abs(dL1m)),
            "close_d2L": max(abs(d2L1), abs(d2L1m)),
            "dLp_at_1e_4": dLp,
            "dLm_at_neg1e_4": dLm,
        }
        for i in range(2880):
            th_rel = dur * (i / 2879.0)
            L, _, _ = eval_valve_c2(th_rel, dur, Lmax)
            min_lift = min(min_lift, L)

    c2_pass = min_lift >= 0.0 and all(
        max(v["open_L"], v["open_dL"], v["open_d2L"], v["close_L"], v["close_dL"], v["close_d2L"]) <= 1e-12
        for v in endpoints.values()
    )

    # 2. Analytical vs numerical float RPM (intake valve as primary check, plus exhaust)
    w_float_analytic = analytical_float_omega(vt.dur_in, vt.L_max_in, vt.F_preload, vt.k_s, vt.m_vt)
    rpm_analytic = w_float_analytic * 60.0 / TWO_PI

    # Grid search / bisection over 0.25-deg CA discrete cam grid
    grid_step = math.radians(0.25)
    n_grid = int(round(vt.dur_in / grid_step)) + 1

    def min_contact_at_rpm(rpm: float) -> float:
        om = rpm * TWO_PI / 60.0
        fmin = 1e12
        for i in range(n_grid):
            th_rel = i * grid_step
            if th_rel > vt.dur_in:
                th_rel = vt.dur_in
            L, _, d2L = eval_valve_c2(th_rel, vt.dur_in, vt.L_max_in)
            _, _, Fc, _ = eval_valve_dynamics(L, d2L, om, vt.F_preload, vt.k_s, vt.m_vt)
            fmin = min(fmin, Fc)
        return fmin

    lo, hi = 1000.0, 12000.0
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if min_contact_at_rpm(mid) > 0.0:
            lo = mid
        else:
            hi = mid
    rpm_numeric = 0.5 * (lo + hi)
    rel_rpm_err = abs(rpm_numeric - rpm_analytic) / rpm_analytic

    # 3. Piston-to-valve clearance check on reference geometry (non-vacuous overlap + negative control)
    geo = CylinderGeom(bore=0.086, stroke=0.086, conrod=0.143, cr=10.5)
    min_ptv = 1e9
    # Test active overlap cam timing: IVO = 335 deg (-25 deg BTDC_ex), EVC = 385 deg (+25 deg ATDC_ex)
    th_ivo_ov = math.radians(335.0)
    th_evo_ov = math.radians(170.0)
    for i in range(2880):
        th = FOUR_PI * i / 2879.0
        kin = eval_slider_crank(geo, th)
        piston_drop = geo.s_tdc - kin.s
        rel_in = (th - th_ivo_ov) % FOUR_PI
        rel_ex = (th - th_evo_ov) % FOUR_PI
        L_in, _, _ = eval_valve_c2(rel_in, vt.dur_in, vt.L_max_in)
        L_ex, _, _ = eval_valve_c2(rel_ex, vt.dur_ex, vt.L_max_ex)
        ptv_in = vt.recess_clear + piston_drop - L_in
        ptv_ex = vt.recess_clear + piston_drop - L_ex
        min_ptv = min(min_ptv, ptv_in, ptv_ex)

    # Negative control: zero recess clearance during overlap must violate PTV clearance (< 0)
    min_ptv_neg_ctrl = min_ptv - vt.recess_clear

    float_pass = (
        rel_rpm_err <= 1e-3
        and 0.0 < min_ptv < vt.recess_clear
        and min_ptv_neg_ctrl < 0.0
    )

    return {
        "test": "K5",
        "pass": c2_pass and float_pass,
        "endpoints": endpoints,
        "min_lift_m": min_lift,
        "rpm_float_analytic": rpm_analytic,
        "rpm_float_numeric": rpm_numeric,
        "rel_rpm_err": rel_rpm_err,
        "min_ptv_clearance_m": min_ptv,
        "min_ptv_neg_ctrl_m": min_ptv_neg_ctrl,
    }


def run_k6_scenario(frame_deltas: List[float], dt_fixed: float = 0.0005) -> Dict:
    """
    Execute K6 transient (0 RPM Starter -> Fired Idle -> Load Step -> Fuel-Cut Coastdown)
    driven by an external host frame-delta stream using a drift-free fixed-step accumulator.
    """
    geo = CylinderGeom(bore=0.086, stroke=0.086, conrod=0.143, cr=10.5, e_pin=0.001, m_piston=0.35, m_rod=0.48)
    cfg = make_layout("I4", geo, J_crank=0.16, with_counterweights=True)
    vt = ValvetrainParams(
        theta_ivo=math.radians(365.0),
        dur_in=math.radians(215.0),
        L_max_in=0.010,
        theta_evo=math.radians(140.0),
        dur_ex=math.radians(215.0),
        L_max_ex=0.0095,
        F_preload=280.0,
        k_s=45000.0,
        m_vt=0.110,
        recess_clear=0.0022,
    )

    theta = 0.0
    omega = 0.0
    t_wall = 0.0
    t_wall_comp = 0.0   # Neumaier compensation term
    t_sim = 0.0
    n_steps = 0

    omega_hist_checkpoints = {}
    theta_hist_checkpoints = {}
    nan_count = 0
    chatter_zero_crossings = 0
    prev_omega = 0.0
    pose_sample = None

    # Scenario schedule (in simulation time t_sim):
    # [0.0, 1.0) s : Starter cranking from 0 RPM, fuel enables at t >= 0.45 s
    # [1.0, 3.0) s : Fired Idle (~1200 RPM with smooth proportional idle air)
    # [3.0, 5.0) s : Dyno Load Step (+35 N*m brake + viscous load)
    # [5.0, 10.0] s: Fuel-Cut Coastdown to 0 RPM (smooth decay, no chatter)
    def step_physics(t_cur: float, th_cur: float, om_cur: float) -> Tuple[float, float]:
        def rhs(th_s: float, om_s: float) -> float:
            # Schedule strictly by simulation step time t_cur
            starter_on = t_cur < 0.85
            fuel_on = 0.45 <= t_cur < 5.0
            load_on = 3.0 <= t_cur < 5.0

            # Manifold pressure: crank 0.90 bar, idle 0.42 bar, load step 0.42 bar, coastdown 0.32 bar
            if t_cur < 0.45:
                p_man = 0.90e5
            elif t_cur < 3.0:
                p_man = 0.42e5
            elif t_cur < 5.0:
                p_man = 0.42e5
            else:
                p_man = 0.32e5

            # Blowby pressure decay at near-zero cranking/stall speed (< 5 rad/s)
            # Ensures stationary cylinders at t=0 or coasted-to-rest cylinders settle to p_atm
            press_scale = math.tanh(abs(om_s) / 3.0) if not fuel_on else 1.0

            tau_gas = 0.0
            p_peak_est = P_ATM
            for k in range(cfg.n_cyl):
                th_k = th_s + cfg.pin_phases[k] - cfg.bank_angles[k]
                kin = eval_slider_crank(geo, th_k)
                th_cyc = (th_s - cfg.fire_offsets[k]) % FOUR_PI
                p_raw = synthetic_fired_pressure(th_cyc, geo, fired=fuel_on, p_man=p_man)
                p_eff = P_ATM + press_scale * (p_raw - P_ATM)
                tau_gas += -(p_eff - P_ATM) * geo.A_p * kin.ds_dth
                if p_eff > p_peak_est:
                    p_peak_est = p_eff

            tau_starter = 0.0
            if starter_on:
                # Overrunning Sprag clutch: starter drives only when om_s < omega_free
                om_free = 45.0
                if om_s < om_free:
                    tau_starter = 120.0 * (1.0 - max(om_s, 0.0) / om_free)

            tau_fric = chen_flynn_torque(cfg, om_s, p_peak_est, omega_eps=8.0)
            tau_acc = 4.0 * math.tanh(om_s / 8.0) + 0.015 * om_s
            tau_load = 0.0
            if load_on:
                tau_load = 14.0 * math.tanh(om_s / 8.0) + 0.0008 * om_s * abs(om_s)
            elif t_cur >= 5.0:
                # Coastdown viscous pump/driveline drag + Chen-Flynn + accessory drag
                tau_load = 0.0008 * om_s * abs(om_s)

            return tau_gas - tau_fric - tau_acc - tau_load + tau_starter

        return rk4_step_crank(th_cur, om_cur, dt_fixed, cfg, rhs, include_var_inertia=True)

    # Checkpoint times aligned to fixed step multiples (e.g. 0.5, 1.0, 2.5, 3.0, 4.5, 5.0, 10.0)
    checkpoints = [0.5, 1.0, 2.5, 3.0, 4.5, 5.0, 7.5, 10.0]
    ckpt_steps = {int(round(t_c / dt_fixed)): t_c for t_c in checkpoints}

    for fdt in frame_deltas:
        # Neumaier compensated summation eliminates IEEE-754 frame-rate sum drift
        t_next = t_wall + fdt
        t_wall_comp += (t_wall - t_next) + fdt if abs(t_wall) >= abs(fdt) else (fdt - t_next) + t_wall
        t_wall = t_next
        t_target = t_wall + t_wall_comp
        while t_sim + dt_fixed <= t_target + 1.0e-12 * dt_fixed:
            theta, omega = step_physics(t_sim, theta, omega)
            n_steps += 1
            t_sim = n_steps * dt_fixed
            if not (math.isfinite(theta) and math.isfinite(omega)):
                nan_count += 1
            if t_sim > 5.5 and (prev_omega * omega < 0.0):
                chatter_zero_crossings += 1
            prev_omega = omega
            if n_steps in ckpt_steps:
                tc = ckpt_steps[n_steps]
                omega_hist_checkpoints[tc] = omega
                theta_hist_checkpoints[tc] = theta
            if n_steps == int(round(3.5 / dt_fixed)):
                p_list = [
                    synthetic_fired_pressure((theta - cfg.fire_offsets[k]) % FOUR_PI, geo, fired=True, p_man=0.88e5)
                    for k in range(cfg.n_cyl)
                ]
                pose_sample = build_pose_frame(cfg, vt, theta, omega, 0.0, p_list)

    return {
        "n_steps": n_steps,
        "t_sim": t_sim,
        "final_theta": theta,
        "final_omega": omega,
        "final_rpm": omega * 60.0 / TWO_PI,
        "omega_checkpoints": omega_hist_checkpoints,
        "theta_checkpoints": theta_hist_checkpoints,
        "nan_count": nan_count,
        "coastdown_zero_crossings": chatter_zero_crossings,
        "pose_len": len(pose_sample) if pose_sample is not None else 0,
    }


def test_k6() -> Dict:
    """K6: Crankshaft Transient & Bit-Identical Frame-Rate Independence (30/60/144 Hz)."""
    T_total = 10.0
    dt_fixed = 0.0005  # 2000 Hz physics step

    # Frame patterns summing to 10.0 s
    frames_30 = [1.0 / 30.0] * 300
    frames_60 = [1.0 / 60.0] * 600
    frames_144 = [1.0 / 144.0] * 1440
    # Mixed jitter pattern: alternating 30/60/144 Hz frame slices over 10.0 s (1.0 s blocks)
    frames_jitter = (
        [1.0 / 30.0] * 30
        + [1.0 / 144.0] * 144
        + [1.0 / 60.0] * 60
        + [1.0 / 144.0] * 144
        + [1.0 / 30.0] * 60
        + [1.0 / 60.0] * 120
        + [1.0 / 144.0] * 432
    )  # 1+1+1+1+2+2+3 = 11s? Oops check sum: 1+1+1+1+2+2+3 = 11 -> make last 288 -> 10.0s!
    frames_jitter = (
        [1.0 / 30.0] * 30
        + [1.0 / 144.0] * 144
        + [1.0 / 60.0] * 60
        + [1.0 / 144.0] * 144
        + [1.0 / 30.0] * 60
        + [1.0 / 60.0] * 120
        + [1.0 / 144.0] * 288
    )

    r30 = run_k6_scenario(frames_30, dt_fixed)
    r60 = run_k6_scenario(frames_60, dt_fixed)
    r144 = run_k6_scenario(frames_144, dt_fixed)
    rjit = run_k6_scenario(frames_jitter, dt_fixed)

    # Bit-identical comparison vs 60 Hz reference
    max_theta_diff = max(
        abs(r30["final_theta"] - r60["final_theta"]),
        abs(r144["final_theta"] - r60["final_theta"]),
        abs(rjit["final_theta"] - r60["final_theta"]),
        max(abs(r30["theta_checkpoints"][t] - r60["theta_checkpoints"][t]) for t in r60["theta_checkpoints"]),
        max(abs(r144["theta_checkpoints"][t] - r60["theta_checkpoints"][t]) for t in r60["theta_checkpoints"]),
        max(abs(rjit["theta_checkpoints"][t] - r60["theta_checkpoints"][t]) for t in r60["theta_checkpoints"]),
    )
    max_omega_diff = max(
        abs(r30["final_omega"] - r60["final_omega"]),
        abs(r144["final_omega"] - r60["final_omega"]),
        abs(rjit["final_omega"] - r60["final_omega"]),
        max(abs(r30["omega_checkpoints"][t] - r60["omega_checkpoints"][t]) for t in r60["omega_checkpoints"]),
        max(abs(r144["omega_checkpoints"][t] - r60["omega_checkpoints"][t]) for t in r60["omega_checkpoints"]),
        max(abs(rjit["omega_checkpoints"][t] - r60["omega_checkpoints"][t]) for t in r60["omega_checkpoints"]),
    )

    rpm_at = {t: r60["omega_checkpoints"][t] * 60.0 / TWO_PI for t in sorted(r60["omega_checkpoints"])}

    # Petroff bearing identity sanity check (pure algebraic check)
    T_pet, P_pet = petroff_bearing_loss(mu=0.012, omega=200.0, D=0.052, L=0.024, c=3.0e-5)
    N_rps = 200.0 / TWO_PI
    P_pet_rps = (PI ** 3) * 0.012 * (N_rps ** 2) * (0.052 ** 3) * 0.024 / 3.0e-5
    petroff_rel_err = abs(P_pet - P_pet_rps) / P_pet

    passed = (
        r60["nan_count"] == 0
        and r60["n_steps"] == r30["n_steps"] == r144["n_steps"] == rjit["n_steps"] == 20000
        and max_theta_diff == 0.0
        and max_omega_diff == 0.0
        and r60["coastdown_zero_crossings"] == 0
        and rpm_at[0.5] > 150.0          # starter cranked cleanly from 0 RPM
        and rpm_at[2.5] > 900.0          # fired idle established
        and 400.0 < rpm_at[4.5] < rpm_at[2.5] - 100.0  # load step dropped RPM cleanly without stalling
        and abs(r60["final_rpm"]) < 1.0  # fuel-cut coastdown settled near 0 RPM
        and petroff_rel_err <= 1e-14
        and r60["pose_len"] == 4 * POSE_STRIDE
    )

    return {
        "test": "K6",
        "pass": passed,
        "n_steps": r60["n_steps"],
        "rpm_checkpoints": rpm_at,
        "final_rpm": r60["final_rpm"],
        "final_omega_rad_s": r60["final_omega"],
        "max_theta_diff_30_60_144_jitter": max_theta_diff,
        "max_omega_diff_30_60_144_jitter": max_omega_diff,
        "coastdown_zero_crossings": r60["coastdown_zero_crossings"],
        "nan_count": r60["nan_count"],
        "petroff_T_Nm": T_pet,
        "petroff_P_W": P_pet,
        "petroff_rel_err": petroff_rel_err,
        "pose_buffer_doubles": r60["pose_len"],
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Run Workstream C K1-K6 verification tests.")
    parser.add_argument("tests", nargs="*", help="Subset of K1..K6 to run (default: all).")
    parser.add_argument("--json", type=str, default="", help="Optional output path for JSON results.")
    args = parser.parse_args()

    runners = {
        "K1": test_k1,
        "K2": test_k2,
        "K3": test_k3,
        "K4": test_k4,
        "K5": test_k5,
        "K6": test_k6,
    }
    selected = args.tests if args.tests else ["K1", "K2", "K3", "K4", "K5", "K6"]

    t0 = time.perf_counter()
    results = {}
    all_pass = True
    for name in selected:
        if name not in runners:
            print(f"Unknown test: {name}", file=sys.stderr)
            return 2
        res = runners[name]()
        results[name] = res
        all_pass = all_pass and res["pass"]

    elapsed = time.perf_counter() - t0

    print("=== WORKSTREAM C VERIFICATION SUMMARY (t_c.py) ===")
    for name in selected:
        r = results[name]
        status = "PASS" if r["pass"] else "FAIL"
        print(f"[{status}] {name}")
        if name == "K1":
            for k, c in r["cases"].items():
                print(
                    f"  {k}: Vmax/Vmin={c['V_max_over_V_min']:.12f} (err={c['cr_rel_err']:.2e}), "
                    f"ds_err={c['max_ds_fd4_err']:.2e}, d2s_err={c['max_d2s_fd4_err']:.2e}, "
                    f"dphi_err={c['max_dphi_fd4_err']:.2e}, th_tdc={c['theta_tdc_deg']:.6f} deg"
                )
        elif name == "K2":
            for k, w in r["k2a_work"].items():
                print(f"  K2a {k}: |int tau_inertia dth| = {w['abs_integral_J']:.3e} J (peak={w['peak_tau_Nm']:.2f} N*m)")
            f = r["k2b_freespin"]
            print(
                f"  K2b free-spin ({f['revolutions']:.1f} rev, {f['steps']} steps): "
                f"max |dE|/E0 = {f['max_rel_energy_err']:.3e}, omega=[{f['omega_min_rad_s']:.3f}, {f['omega_max_rad_s']:.3f}] rad/s "
                f"(osc={f['omega_osc_frac']*100:.2f}%), neg_ctrl_err={f['neg_ctrl_dropped_inertia_rel_err']:.3e}"
            )
        elif name == "K3":
            for k, c in r["k3a_identity"].items():
                print(
                    f"  K3a {k}: IMEP={c['IMEP_bar']:.4f} bar, mean_tau={c['mean_tau_Nm']:.6f} N*m, "
                    f"tau_err={c['rel_tau_err']:.3e}, pow_err={c['rel_pow_err']:.3e}"
                )
            v = r["k3b_shared_pin_v8"]
            print(
                f"  K3b V8 shared pin: F_vec_peak={v['F_vec_peak_N']:.2f} N, "
                f"F_scalar_neg_ctrl={v['F_scalar_neg_ctrl_peak_N']:.2f} N (+{v['scalar_overstate_pct']:.2f}% peak, "
                f"max_angle +{v['max_angle_overstate_pct']:.2f}%), "
                f"pin_torque_err={v['max_pin_torque_consistency_err']:.3e}"
            )
        elif name == "K4":
            i6 = r["I6"]
            i4 = r["I4"]
            v8 = r["V8"]
            print(
                f"  K4 I6: F1={i6['max_F1_N']:.2e} N, F2={i6['max_F2_N']:.2e} N, "
                f"M1={i6['max_M1_Nm']:.2e} N*m, M2={i6['max_M2_Nm']:.2e} N*m"
            )
            print(
                f"  K4 I4: F1={i4['max_F1_N']:.2e} N, F2_4mrw2lam={i4['F2_analytic_4mrw2lam_N']:.4f} N, "
                f"F2_exact_peak={i4['F2_exact_slider_peak_N']:.4f} N (diff={i4['F2_exact_vs_4mrw2lam_rel']*100:.3f}%), "
                f"F2_fourier_err={i4['F2_fourier_rel_err']:.2e}"
            )
            print(
                f"  K4 V8: F1_cw={v8['max_F1_N_with_cw']:.2e} N, F2_cw={v8['max_F2_N_with_cw']:.2e} N, "
                f"M1_cw={v8['max_M1_Nm_with_cw']:.2e} N*m (no-cw M1={v8['max_M1_Nm_without_cw']:.2f} N*m)"
            )
        elif name == "K5":
            print(
                f"  K5 min_lift={r['min_lift_m']:.2e} m, float_analytic={r['rpm_float_analytic']:.4f} rpm, "
                f"float_numeric={r['rpm_float_numeric']:.4f} rpm (rel_err={r['rel_rpm_err']:.3e}), "
                f"min_ptv={r['min_ptv_clearance_m']*1e3:.3f} mm"
            )
        elif name == "K6":
            ck = r["rpm_checkpoints"]
            print(
                f"  K6 steps={r['n_steps']}, RPM(0.5/1.0/2.5/4.5/7.5/10.0s)="
                f"{ck[0.5]:.1f}/{ck[1.0]:.1f}/{ck[2.5]:.1f}/{ck[4.5]:.1f}/{ck[7.5]:.1f}/{ck[10.0]:.4f}, "
                f"max_dtheta={r['max_theta_diff_30_60_144_jitter']:.1e}, "
                f"max_domega={r['max_omega_diff_30_60_144_jitter']:.1e}, "
                f"zero_cross={r['coastdown_zero_crossings']}, nan={r['nan_count']}"
            )
            print(
                f"  K6 Petroff: T={r['petroff_T_Nm']:.6f} N*m, P={r['petroff_P_W']:.4f} W "
                f"(rel_err={r['petroff_rel_err']:.2e}), pose_len={r['pose_buffer_doubles']}"
            )

    print(f"Elapsed: {elapsed:.3f} s | OVERALL: {'PASS' if all_pass else 'FAIL'}")

    if args.json:
        with open(args.json, "w", encoding="utf-8") as fh:
            json.dump(results, fh, indent=2)

    return 0 if all_pass else 1


if __name__ == "__main__":
    raise SystemExit(main())
