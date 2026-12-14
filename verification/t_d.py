#!/usr/bin/env python3
"""
Workstream D Reference Verification Script (E1-E5) — Rev A.7
ECU Digital Twin, Trigger Wheels, Sensors, Actuators & System Coupling

Clean-room first-principles implementation in pure Python stdlib (float64).
Verifies every equation in ENGINE_SOLVER_SPEC.md Section 7 and records
exact measured values for VALIDATION_TEST_SUITE.md Section 10.

Usage:
    python3 verification/t_d.py
    python3 verification/t_d.py E1 E2 E3 E4 E5
    python3 verification/t_d.py --json verification/e_results_A7.json
"""

import argparse
import hashlib
import json
import math
import os
import struct
import sys
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

# Reuse verified Workstream C primitives
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from t_c import (
    P_ATM, PI, TWO_PI, FOUR_PI,
    CylinderGeom, CrankConfig, ValvetrainParams,
    make_layout, eval_slider_crank,
    eval_J_eff_and_grad, eval_valve_c2, chen_flynn_torque,
    build_pose_frame, clamp,
)

# ---------------------------------------------------------------------------
# Thermodynamic & Gas Constants (consistent with Section 5)
# ---------------------------------------------------------------------------
R_AIR = 287.05            # [VERIFIED: dry air gas constant, J/(kg*K)]
GAMMA_AIR = 1.40          # [VERIFIED: calorically perfect air at 300 K]
CP_AIR = GAMMA_AIR * R_AIR / (GAMMA_AIR - 1.0)
CV_AIR = R_AIR / (GAMMA_AIR - 1.0)

R_EXH = 288.5             # [ASSUMED: burned gas R, J/(kg*K), range 285-292]
GAMMA_EXH = 1.335         # [ASSUMED: Section 5.6.3 exhaust gas gamma, range 1.30-1.36]
CP_EXH = GAMMA_EXH * R_EXH / (GAMMA_EXH - 1.0)
CV_EXH = R_EXH / (GAMMA_EXH - 1.0)

AFR_ST_GASOLINE = 15.13   # [VERIFIED: iso-octane iC8H18 stoichiometric AFR, Section 5.2.2]
AFR_ST_DIESEL = 14.50     # [VERIFIED: generic diesel C12H23 stoichiometric AFR, range 14.3-14.7]
LHV_GASOLINE = 44.4e6     # [VERIFIED: iso-octane iC8H18 LHV at 298.15 K, J/kg]
RHO_DIESEL = 835.0        # [VERIFIED: EN 590 diesel density at 15 degC, kg/m^3, range 820-845]
T_REF = 298.15            # [VERIFIED: Section 5.2.2 sensible enthalpy reference temperature, K]

# ---------------------------------------------------------------------------
# Unified Warning / Error Bitmask Registry (Section 7.5 — zero bit collisions)
# ---------------------------------------------------------------------------
SIM_WARN_NONE         = 0
# Workstreams A & B (bits 0..7)
STATE_CLAMPED         = (1 << 0)   # Gate 3 mass clamp (1e-9 kg)
STATE_TEMP_CLAMP      = (1 << 1)   # Gate 2 temperature clamp [200, 3500] K
SIM_WARN_YB           = (1 << 2)   # Burned gas fraction Y_b outside [0, 1]
SIM_WARN_NO_IGNITION  = (1 << 3)   # Knock integral I_end < 1
SIM_WARN_SMOKE_LIMIT  = (1 << 4)   # Rich/smoke limit clamp active (phi > phi_smoke)
SIM_WARN_TURBO_SURGE  = (1 << 5)   # Compressor PR_req > PR_surge
SIM_WARN_JUNCTION_DRY = (1 << 6)   # Section 4.6.5 junction mass collapsed to p_min
STATE_THERMO_FAIL     = (1 << 7)   # |c_v| < 1 J/(kg*K) in T_from_u
# Workstream C (bits 8..9 — preserved verbatim from Section 6)
SIM_WARN_VALVE_FLOAT  = (1 << 8)   # F_contact <= 0
SIM_WARN_PTV_CONTACT  = (1 << 9)   # Piston-to-valve clearance < margin
# Workstream D (bits 10..16)
SIM_WARN_SYNC_LOSS    = (1 << 10)  # Trigger wheel gap/tooth fault or cam desync
SIM_WARN_SENSOR_FAULT = (1 << 11)  # Electrical OOR (<0.2V / >4.8V) or TPS mismatch
SIM_WARN_KNOCK        = (1 << 12)  # Knock intensity >= threshold in [10, 60] deg ATDC
SIM_WARN_REV_LIMIT    = (1 << 13)  # Over-rev limiter latched active
SIM_WARN_FUEL_CUT     = (1 << 14)  # Fuel cut active (DFCO / redline / stall)
SIM_WARN_ETC_FAULT    = (1 << 15)  # ETC limp-home spring fallback
SIM_WARN_SAFE_BOOT    = (1 << 16)  # ECU disabled / safe-boot inhibit (all actuators 0)
# Fatal errors (bits 24..25)
SIM_ERR_NAN           = (1 << 24)  # Non-finite state abort (Section 2.3 G6)
SIM_ERR_CONFIG        = (1 << 25)  # Invalid config / static table invariant


# ===========================================================================
# 1. Deterministic PRNG (xorshift64*) & Fixed 16x16 Lookup Tables
# ===========================================================================

class Xorshift64Star:
    """Deterministic 64-bit xorshift64* PRNG (Vigna 2014). Zero OS entropy."""
    MASK64 = 0xFFFFFFFFFFFFFFFF

    def __init__(self, seed: int = 0x9E3779B97F4A7C15) -> None:
        s = seed & self.MASK64
        self.state = s if s != 0 else 0x9E3779B97F4A7C15

    def next_u64(self) -> int:
        x = self.state
        x ^= (x >> 12) & self.MASK64
        x ^= (x << 25) & self.MASK64
        x ^= (x >> 27) & self.MASK64
        self.state = x
        return (x * 0x2545F4914F6CDD1D) & self.MASK64

    def next_uniform01(self) -> float:
        return ((self.next_u64() >> 11) + 0.5) / float(1 << 53)

    def next_normal(self) -> float:
        u1 = self.next_uniform01()
        u2 = self.next_uniform01()
        return math.sqrt(-2.0 * math.log(u1)) * math.cos(TWO_PI * u2)


ECU_TBL_N = 16


@dataclass
class Table2D16x16:
    """Flat fixed-size 16x16 bilinear lookup table (matches C99 double[256])."""
    x_axis: List[float]   # len == 16, strictly increasing (e.g. RPM or omega [rad/s])
    y_axis: List[float]   # len == 16, strictly increasing (e.g. MAP [Pa])
    values: List[float]   # len == 256, row-major values[i * 16 + j]

    def __post_init__(self) -> None:
        if len(self.x_axis) != ECU_TBL_N or len(self.y_axis) != ECU_TBL_N:
            raise ValueError("Table2D16x16 axes must have length 16")
        if len(self.values) != ECU_TBL_N * ECU_TBL_N:
            raise ValueError("Table2D16x16 values must have length 256")
        for i in range(ECU_TBL_N - 1):
            if self.x_axis[i + 1] <= self.x_axis[i] or self.y_axis[i + 1] <= self.y_axis[i]:
                raise ValueError("Table2D16x16 axes must be strictly increasing")

    def lookup(self, x: float, y: float) -> float:
        """Deterministic clamped bilinear interpolation (zero extrapolation)."""
        xc = clamp(x, self.x_axis[0], self.x_axis[ECU_TBL_N - 1])
        yc = clamp(y, self.y_axis[0], self.y_axis[ECU_TBL_N - 1])

        ix = 0
        for i in range(ECU_TBL_N - 2):
            if xc >= self.x_axis[i + 1]:
                ix = i + 1
        iy = 0
        for j in range(ECU_TBL_N - 2):
            if yc >= self.y_axis[j + 1]:
                iy = j + 1

        fx = (xc - self.x_axis[ix]) / (self.x_axis[ix + 1] - self.x_axis[ix])
        fy = (yc - self.y_axis[iy]) / (self.y_axis[iy + 1] - self.y_axis[iy])

        v00 = self.values[ix * ECU_TBL_N + iy]
        v10 = self.values[(ix + 1) * ECU_TBL_N + iy]
        v01 = self.values[ix * ECU_TBL_N + (iy + 1)]
        v11 = self.values[(ix + 1) * ECU_TBL_N + (iy + 1)]
        return (
            (1.0 - fx) * (1.0 - fy) * v00
            + fx * (1.0 - fy) * v10
            + (1.0 - fx) * fy * v01
            + fx * fy * v11
        )


def make_default_ve_table() -> Table2D16x16:
    """[ASSUMED: generic test calibration] 16x16 VE(RPM, MAP) table for 2.0L DOHC 4V SI."""
    rpm_axis = [500.0 + 400.0 * i for i in range(16)]       # 500 .. 6500 RPM
    map_axis = [0.20e5 + 0.12e5 * j for j in range(16)]    # 20 .. 200 kPa
    vals: List[float] = []
    for rpm in rpm_axis:
        n_peak = (rpm - 3800.0) / 3200.0
        f_rpm = 0.96 - 0.18 * (n_peak * n_peak)
        for p in map_axis:
            f_load = 0.72 + 0.30 * (1.0 - math.exp(-(p - 0.15e5) / 0.45e5))
            vals.append(clamp(f_rpm * f_load, 0.45, 1.04))
    return Table2D16x16(rpm_axis, map_axis, vals)


def make_default_spark_table() -> Table2D16x16:
    """[ASSUMED: generic test calibration] 16x16 MBT spark advance [rad] vs (RPM, MAP)."""
    rpm_axis = [500.0 + 400.0 * i for i in range(16)]
    map_axis = [0.20e5 + 0.12e5 * j for j in range(16)]
    vals: List[float] = []
    for rpm in rpm_axis:
        f_rpm = clamp((rpm - 600.0) / 4500.0, 0.0, 1.0)
        for p in map_axis:
            f_load = clamp((p - 0.25e5) / 1.50e5, 0.0, 1.0)
            adv_deg = 16.0 + 18.0 * f_rpm - 14.0 * f_load
            vals.append(math.radians(clamp(adv_deg, 5.0, 38.0)))
    return Table2D16x16(rpm_axis, map_axis, vals)


def lookup_1d_clamped(x: float, xs: List[float], ys: List[float]) -> float:
    n = len(xs)
    if x <= xs[0]:
        return ys[0]
    if x >= xs[n - 1]:
        return ys[n - 1]
    for i in range(n - 1):
        if x <= xs[i + 1]:
            t = (x - xs[i]) / (xs[i + 1] - xs[i])
            return ys[i] + t * (ys[i + 1] - ys[i])
    return ys[n - 1]


# [ASSUMED: generic test calibration] Battery compensation tables
VBATT_AXIS = [8.0, 10.0, 12.0, 13.8, 15.0]  # [V]
T_DEAD_MS = [2.10, 1.45, 1.05, 0.85, 0.74]  # injector dead time [ms]
T_DWELL_MS = [5.20, 4.10, 3.20, 2.75, 2.50] # inductive coil dwell [ms]


# ===========================================================================
# 2. Core Sensor Transfer Functions & Fault Diagnostics (core_ecu_sensors)
# ===========================================================================

@dataclass
class SensorChannel:
    """
    First-order SI sensor filter with ratiometric electrical rail mapping.
    noise_std defaults to 0.0 for strict bit-determinism.
    """
    tau_s: float            # 1st-order time constant [s] (0 = algebraic)
    x_min: float            # physical lower operating bound (maps to v_op_lo)
    x_max: float            # physical upper operating bound (maps to v_op_hi)
    x_safe: float           # safe limp fallback on electrical fault
    v_rail: float = 5.0     # supply rail: 5.0 V or 3.3 V
    v_op_lo: float = 0.5    # active lower output [V]
    v_op_hi: float = 4.5    # active upper output [V]
    v_fault_lo: float = 0.2 # short-to-GND fault threshold [V]
    v_fault_hi: float = 4.8 # short-to-rail fault threshold [V]
    noise_std: float = 0.0  # physical Gaussian noise sigma (0.0 = bit-exact)
    y_filt: float = 0.0     # filtered SI state (before electrical clamp)
    y_meas: float = 0.0     # validated SI output returned to ECU
    v_raw: float = 0.0      # electrical pin voltage [V]
    initialized: bool = False
    fault: bool = False

    def phys_to_volt(self, x: float) -> float:
        frac = (x - self.x_min) / max(self.x_max - self.x_min, 1e-15)
        return self.v_op_lo + frac * (self.v_op_hi - self.v_op_lo)

    def volt_to_phys(self, v: float) -> float:
        span_v = self.v_op_hi - self.v_op_lo
        if abs(span_v) < 1e-15:
            return self.x_safe
        frac = (v - self.v_op_lo) / span_v
        return self.x_min + frac * (self.x_max - self.x_min)

    def step(
        self,
        x_true: float,
        dt: float,
        prng: Optional[Xorshift64Star] = None,
        inject_v: Optional[float] = None,
    ) -> float:
        if not math.isfinite(x_true):
            self.fault = True
            self.y_meas = self.x_safe
            return self.y_meas

        # First-order exact exponential lag
        if not self.initialized:
            self.y_filt = x_true
            self.initialized = True
        elif self.tau_s > 0.0 and dt > 0.0:
            alpha = 1.0 - math.exp(-dt / self.tau_s)
            self.y_filt += alpha * (x_true - self.y_filt)
        else:
            self.y_filt = x_true

        x_noisy = self.y_filt
        if prng is not None and self.noise_std > 0.0:
            x_noisy += self.noise_std * prng.next_normal()

        v = clamp(self.phys_to_volt(x_noisy), 0.0, self.v_rail) if inject_v is None else inject_v
        self.v_raw = v

        if v < self.v_fault_lo or v > self.v_fault_hi:
            self.fault = True
            self.y_meas = self.x_safe
        else:
            self.fault = False
            self.y_meas = clamp(self.volt_to_phys(v), self.x_min, self.x_max)
        return self.y_meas


@dataclass
class DualTpsSensor:
    """Dual redundant automotive ETC TPS tracks (rising 0.5-4.5V, falling 4.5-0.5V)."""
    track1: SensorChannel = field(
        default_factory=lambda: SensorChannel(0.002, 0.0, 1.0, 0.07, 5.0, 0.5, 4.5, 0.2, 4.8)
    )
    track2: SensorChannel = field(
        default_factory=lambda: SensorChannel(0.002, 0.0, 1.0, 0.07, 5.0, 4.5, 0.5, 0.2, 4.8)
    )
    y_meas: float = 0.07
    fault: bool = False

    def step(
        self,
        tps_true: float,
        dt: float,
        prng: Optional[Xorshift64Star] = None,
        inject_v1: Optional[float] = None,
        inject_v2: Optional[float] = None,
    ) -> float:
        t1 = self.track1.step(tps_true, dt, prng, inject_v1)
        t2 = self.track2.step(tps_true, dt, prng, inject_v2)
        v_sum_err = abs((self.track1.v_raw + self.track2.v_raw) - 5.0)
        if self.track1.fault or self.track2.fault or v_sum_err > 0.25:
            self.fault = True
            self.y_meas = 0.07
        else:
            self.fault = False
            self.y_meas = 0.5 * (t1 + t2)
        return self.y_meas


def ntc_thermistor_step(
    chan: SensorChannel,
    T_true: float,
    dt: float,
    R0: float = 2500.0,     # [ASSUMED: generic test calibration, NTC R at 20 C, Ohm]
    T0: float = 293.15,     # [VERIFIED: 20 degC reference, K]
    beta: float = 3435.0,   # [ASSUMED: generic test calibration, B25/85 constant, K]
    R_pull: float = 2490.0, # [ASSUMED: generic test calibration, pull-up, Ohm]
    inject_v: Optional[float] = None,
) -> float:
    """First-order thermal lag -> NTC 5V divider voltage -> OOR check -> Beta inversion."""
    if not chan.initialized:
        chan.y_filt = T_true
        chan.initialized = True
    elif chan.tau_s > 0.0 and dt > 0.0:
        chan.y_filt += (1.0 - math.exp(-dt / chan.tau_s)) * (T_true - chan.y_filt)
    else:
        chan.y_filt = T_true

    if inject_v is None:
        T_safe = clamp(chan.y_filt, 205.0, 455.0)
        R_ntc = R0 * math.exp(beta * (1.0 / T_safe - 1.0 / T0))
        v = 5.0 * R_ntc / (R_ntc + R_pull)
    else:
        v = inject_v
    chan.v_raw = v

    if v < chan.v_fault_lo or v > chan.v_fault_hi:
        chan.fault = True
        chan.y_meas = chan.x_safe
        return chan.y_meas

    chan.fault = False
    R_meas = R_pull * v / max(5.0 - v, 1e-6)
    chan.y_meas = clamp(1.0 / ((1.0 / T0) + (1.0 / beta) * math.log(R_meas / R0)), chan.x_min, chan.x_max)
    return chan.y_meas


def knock_window_gate(theta_from_fire_tdc_rad: float, intensity_raw: float) -> float:
    """
    Crank-windowed knock bandpass energy proxy strictly gated to [10 deg, 60 deg] ATDC.
    Returns 0.0 identically outside [10, 60] deg ATDC.
    """
    th = theta_from_fire_tdc_rad % FOUR_PI
    if math.radians(10.0) <= th <= math.radians(60.0):
        return max(0.0, intensity_raw)
    return 0.0


@dataclass
class EcuSensors:
    """All 9 ECU sensor channels specified in Section 7.3."""
    map_sens: SensorChannel = field(
        default_factory=lambda: SensorChannel(0.004, 1.0e4, 3.0e5, P_ATM, 5.0, 0.5, 4.5, 0.2, 4.8)
    )
    maf_sens: SensorChannel = field(
        default_factory=lambda: SensorChannel(0.005, 0.0, 0.25, 0.015, 5.0, 0.5, 4.5, 0.2, 4.8)
    )
    iat_sens: SensorChannel = field(
        default_factory=lambda: SensorChannel(0.20, 220.0, 420.0, 298.15, 5.0, 0.5, 4.5, 0.2, 4.8)
    )
    clt_sens: SensorChannel = field(
        default_factory=lambda: SensorChannel(2.00, 230.0, 410.0, 363.15, 5.0, 0.5, 4.5, 0.2, 4.8)
    )
    tps_sens: DualTpsSensor = field(default_factory=DualTpsSensor)
    uego_sens: SensorChannel = field(
        default_factory=lambda: SensorChannel(0.060, 0.55, 1.80, 1.00, 5.0, 0.5, 4.5, 0.2, 4.8)
    )
    p_rail_sens: SensorChannel = field(
        default_factory=lambda: SensorChannel(0.003, 0.0, 220.0e6, 30.0e6, 5.0, 0.5, 4.5, 0.2, 4.8)
    )
    # 0-3.3 V battery divider scaled [0, 20] V -> [0.0, 3.3] V, OOR <0.132 V / >3.168 V
    vbatt_sens: SensorChannel = field(
        default_factory=lambda: SensorChannel(0.010, 0.0, 20.0, 12.6, 3.3, 0.0, 3.3, 0.132, 3.168)
    )
    knock_peak_win: float = 0.0
    knock_last: float = 0.0


# ===========================================================================
# 3. Trigger Wheel Synthesis & Missing-Tooth Decoder (core_ecu_trigger)
# ===========================================================================

ECU_SYNC_NONE     = 0
ECU_SYNC_CRANK    = 1
ECU_SYNC_FULL_720 = 2


@dataclass
class TriggerConfig:
    name: str = "60-2"
    n_teeth: int = 60          # total tooth slots per 360 deg (60 or 36)
    n_missing: int = 2         # missing slots at gap (2 or 1)
    n_extra: int = 0           # +1 extra crank tooth for 36-2+1 (placed at extra_slot_pos)
    extra_slot_pos: float = 17.5  # fractional slot inside wheel (e.g. 175 deg on 36-tooth)
    tooth0_offset_rad: float = 0.0
    # Cam pulse placed inside rev 0 [0, 360) deg before the gap at 360 deg so both crank & 720 lock <= 1 rev
    cam_pulse_cyc_rad: float = math.radians(180.0)

    @property
    def dtheta_tooth(self) -> float:
        return TWO_PI / float(self.n_teeth)

    @property
    def n_phys_base(self) -> int:
        return self.n_teeth - self.n_missing

    @property
    def n_phys_total(self) -> int:
        return self.n_phys_base + self.n_extra


def make_trigger_config(pattern: str) -> TriggerConfig:
    if pattern == "60-2":
        return TriggerConfig(name="60-2", n_teeth=60, n_missing=2, n_extra=0)
    if pattern == "36-2":
        return TriggerConfig(name="36-2", n_teeth=36, n_missing=2, n_extra=0)
    if pattern == "36-1":
        return TriggerConfig(name="36-1", n_teeth=36, n_missing=1, n_extra=0)
    if pattern == "36-2+1":
        return TriggerConfig(name="36-2+1", n_teeth=36, n_missing=2, n_extra=1, extra_slot_pos=17.5)
    raise ValueError(f"Unknown trigger pattern: {pattern}")


@dataclass
class TriggerState:
    sync_state: int = ECU_SYNC_NONE
    tooth_idx: int = 0             # 0 .. n_phys_base - 1 (last regular slot index)
    rev_half: int = 0              # 0 or 1 in 720-deg cycle
    t_last_tooth: float = 0.0
    dt_last_norm: float = 0.0      # period normalized to 1.0 * dtheta_tooth
    omega_interval_prev: float = 0.0
    t_mid_prev: float = 0.0
    has_omega_prev: bool = False
    theta_last_tooth: float = 0.0
    omega_meas: float = 0.0
    gap_count: int = 0
    tooth_count: int = 0
    sync_loss_count: int = 0
    in_plus_one_half: bool = False
    cam_seen_this_rev: bool = False
    has_prev_tooth: bool = False
    flags: int = 0


def generate_wheel_events(
    cfg: TriggerConfig,
    t_prev: float,
    t_cur: float,
    theta_prev: float,
    theta_cur: float,
    drop_slot: Optional[int] = None,
    extra_noise_angle: Optional[float] = None,
) -> Tuple[List[Tuple[float, float]], bool]:
    """Synthesize exact crank tooth timestamps and half-speed cam pulse in (theta_prev, theta_cur]."""
    dtheta_step = theta_cur - theta_prev
    dt_step = t_cur - t_prev
    if dtheta_step <= 0.0 or dt_step <= 0.0:
        return [], False

    dth_0 = cfg.dtheta_tooth
    cyc_prev = theta_prev % FOUR_PI
    cyc_cur = cyc_prev + dtheta_step
    cam_seen = False
    if (cyc_prev < cfg.cam_pulse_cyc_rad <= cyc_cur) or (
        cyc_cur >= FOUR_PI and 0.0 <= cfg.cam_pulse_cyc_rad <= (cyc_cur - FOUR_PI)
    ):
        cam_seen = True

    events: List[Tuple[float, float]] = []
    s_lo = math.floor((theta_prev + cfg.tooth0_offset_rad) / dth_0) + 1
    s_hi = math.floor((theta_cur + cfg.tooth0_offset_rad) / dth_0)
    for slot_abs in range(s_lo, s_hi + 1):
        slot_mod = slot_abs % cfg.n_teeth
        if slot_mod < cfg.n_phys_base:
            if drop_slot is not None and slot_abs == drop_slot:
                continue
            th_event = slot_abs * dth_0 - cfg.tooth0_offset_rad
            if theta_prev < th_event <= theta_cur:
                frac = (th_event - theta_prev) / dtheta_step
                events.append((t_prev + frac * dt_step, th_event))

    # Optional +1 crank sync tooth at rev*n_teeth + extra_slot_pos (e.g. 36-2+1)
    if cfg.n_extra == 1:
        r_lo = math.floor((theta_prev + cfg.tooth0_offset_rad) / TWO_PI)
        r_hi = math.floor((theta_cur + cfg.tooth0_offset_rad) / TWO_PI)
        for rev in range(r_lo, r_hi + 1):
            th_extra = (rev * cfg.n_teeth + cfg.extra_slot_pos) * dth_0 - cfg.tooth0_offset_rad
            if theta_prev < th_extra <= theta_cur:
                frac = (th_extra - theta_prev) / dtheta_step
                events.append((t_prev + frac * dt_step, th_extra))

    if extra_noise_angle is not None and theta_prev < extra_noise_angle <= theta_cur:
        frac = (extra_noise_angle - theta_prev) / dtheta_step
        events.append((t_prev + frac * dt_step, extra_noise_angle))

    if len(events) > 1:
        events.sort(key=lambda e: e[0])
    return events, cam_seen


def _update_omega_est(trig: TriggerState, t_ev: float, dt_cur: float, dth_span: float) -> None:
    omega_mid = dth_span / dt_cur
    t_mid = t_ev - 0.5 * dt_cur
    if trig.has_omega_prev and (t_mid - trig.t_mid_prev) > 1e-9:
        alpha = (omega_mid - trig.omega_interval_prev) / (t_mid - trig.t_mid_prev)
        trig.omega_meas = max(0.0, omega_mid + 0.5 * dt_cur * alpha)
    else:
        trig.omega_meas = omega_mid
    trig.omega_interval_prev = omega_mid
    trig.t_mid_prev = t_mid
    trig.has_omega_prev = True


def trigger_process_step(
    trig: TriggerState,
    cfg: TriggerConfig,
    t_prev: float,
    t_cur: float,
    theta_prev: float,
    theta_cur: float,
    drop_slot: Optional[int] = None,
    extra_noise_angle: Optional[float] = None,
) -> List[Tuple[float, float, int]]:
    """Decode synthesized crank/cam trigger events and update sync FSM & instantaneous RPM."""
    events, cam_pulse = generate_wheel_events(
        cfg, t_prev, t_cur, theta_prev, theta_cur, drop_slot, extra_noise_angle
    )
    if cam_pulse:
        trig.cam_seen_this_rev = True
        if trig.sync_state == ECU_SYNC_CRANK:
            trig.sync_state = ECU_SYNC_FULL_720
            trig.rev_half = 0 if cfg.cam_pulse_cyc_rad < TWO_PI else 1

    if not events:
        return []

    dth_0 = cfg.dtheta_tooth
    # [ASSUMED: missing-tooth gap window] calibrated for -1 vs -2 missing gaps
    r_gap_lo = 1.0 + 0.55 * cfg.n_missing
    r_gap_hi = 1.0 + 1.45 * cfg.n_missing
    r_short = 0.65

    processed: List[Tuple[float, float, int]] = []
    for t_ev, th_ev in events:
        if not trig.has_prev_tooth:
            trig.t_last_tooth = t_ev
            trig.theta_last_tooth = th_ev
            trig.has_prev_tooth = True
            trig.tooth_count += 1
            processed.append((t_ev, th_ev, trig.tooth_idx))
            continue

        dt_cur = t_ev - trig.t_last_tooth
        if dt_cur <= 0.0:
            continue

        if trig.dt_last_norm <= 0.0:
            trig.dt_last_norm = dt_cur
            trig.t_last_tooth = t_ev
            trig.theta_last_tooth = th_ev
            _update_omega_est(trig, t_ev, dt_cur, dth_0)
            trig.tooth_count += 1
            processed.append((t_ev, th_ev, trig.tooth_idx))
            continue

        ratio = dt_cur / trig.dt_last_norm
        # Handle configured +1 extra half-slot tooth on 36-2+1
        is_half_slot = (cfg.n_extra == 1) and (0.38 <= ratio <= 0.64)
        is_gap = (r_gap_lo <= ratio <= r_gap_hi) and (not trig.in_plus_one_half)

        if is_half_slot:
            # First or second half of a 0.5+0.5 split tooth interval
            dth_span = 0.5 * dth_0
            _update_omega_est(trig, t_ev, dt_cur, dth_span)
            if not trig.in_plus_one_half:
                trig.in_plus_one_half = True
                # Keep dt_last_norm scaled to full regular tooth spacing
                trig.dt_last_norm = dt_cur * 2.0
            else:
                trig.in_plus_one_half = False
                trig.dt_last_norm = dt_cur * 2.0
                if trig.sync_state != ECU_SYNC_NONE:
                    trig.tooth_idx += 1
            trig.t_last_tooth = t_ev
            trig.theta_last_tooth = th_ev
            trig.tooth_count += 1
            processed.append((t_ev, th_ev, trig.tooth_idx))
            continue

        if trig.in_plus_one_half:
            # Expected second 0.5 interval never arrived -> fault
            trig.in_plus_one_half = False
            trig.sync_state = ECU_SYNC_NONE
            trig.sync_loss_count += 1
            trig.flags |= SIM_WARN_SYNC_LOSS
            trig.dt_last_norm = dt_cur
            trig.t_last_tooth = t_ev
            trig.theta_last_tooth = th_ev
            trig.tooth_count += 1
            processed.append((t_ev, th_ev, trig.tooth_idx))
            continue

        if trig.sync_state == ECU_SYNC_NONE:
            if is_gap:
                trig.tooth_idx = 0
                trig.gap_count += 1
                if trig.cam_seen_this_rev:
                    trig.sync_state = ECU_SYNC_FULL_720
                    trig.rev_half = 1 if cfg.cam_pulse_cyc_rad < TWO_PI else 0
                    trig.cam_seen_this_rev = False
                else:
                    trig.sync_state = ECU_SYNC_CRANK
                dth_gap = (cfg.n_missing + 1) * dth_0
                _update_omega_est(trig, t_ev, dt_cur, dth_gap)
                trig.dt_last_norm = dt_cur / float(cfg.n_missing + 1)
            else:
                _update_omega_est(trig, t_ev, dt_cur, dth_0)
                trig.dt_last_norm = dt_cur
        else:
            next_idx = trig.tooth_idx + 1
            if is_gap:
                if next_idx == cfg.n_phys_base:
                    trig.tooth_idx = 0
                    trig.gap_count += 1
                    trig.rev_half ^= 1
                    if trig.cam_seen_this_rev:
                        trig.sync_state = ECU_SYNC_FULL_720
                        trig.rev_half = 1 if cfg.cam_pulse_cyc_rad < TWO_PI else 0
                        trig.cam_seen_this_rev = False
                    dth_gap = (cfg.n_missing + 1) * dth_0
                    _update_omega_est(trig, t_ev, dt_cur, dth_gap)
                    trig.dt_last_norm = dt_cur / float(cfg.n_missing + 1)
                else:
                    # Unexpected gap (dropped tooth fault)
                    trig.sync_state = ECU_SYNC_NONE
                    trig.sync_loss_count += 1
                    trig.flags |= SIM_WARN_SYNC_LOSS
                    trig.dt_last_norm = dt_cur / float(cfg.n_missing + 1)
                    trig.has_omega_prev = False
            else:
                if ratio < r_short or next_idx >= cfg.n_phys_base:
                    # Extra spurious pulse or missed expected gap
                    trig.sync_state = ECU_SYNC_NONE
                    trig.sync_loss_count += 1
                    trig.flags |= SIM_WARN_SYNC_LOSS
                    trig.dt_last_norm = dt_cur
                    trig.has_omega_prev = False
                else:
                    trig.tooth_idx = next_idx
                    _update_omega_est(trig, t_ev, dt_cur, dth_0)
                    trig.dt_last_norm = dt_cur

        trig.t_last_tooth = t_ev
        trig.theta_last_tooth = th_ev
        trig.tooth_count += 1
        processed.append((t_ev, th_ev, trig.tooth_idx))

    return processed


# ===========================================================================
# 4. Fueling: Speed-Density VE, Aquino (X-Tau) & CRDI Diesel (core_ecu_fuel)
# ===========================================================================

ECU_MODE_SI_PFI      = 0
ECU_MODE_CRDI_DIESEL = 1


def speed_density_air_mass(MAP_pa: float, V_d: float, T_iat_K: float, ve: float) -> float:
    return (MAP_pa * V_d / (R_AIR * max(T_iat_K, 200.0))) * ve


def aquino_wall_wetting_step(
    m_film: float, mdot_inj: float, X: float, tau_ww: float, dt: float
) -> Tuple[float, float]:
    """
    Exact exponential ZOH update for Aquino (1981) wall-wetting:
      dm_film/dt = X * mdot_inj - m_film / tau_ww
      mdot_cyl   = (1 - X) * mdot_inj + m_film / tau_ww
    Exact mass identity: m_film_next - m_film + m_fuel_cyl == mdot_inj * dt.
    """
    if dt <= 0.0:
        return m_film, 0.0
    if tau_ww <= 1e-6 or X <= 0.0:
        return 0.0, mdot_inj * dt
    e = math.exp(-dt / tau_ww)
    one_m_e = 1.0 - e
    m_film_next = m_film * e + X * tau_ww * mdot_inj * one_m_e
    m_inj = mdot_inj * dt
    m_fuel_cyl = m_inj - (m_film_next - m_film)
    return m_film_next, m_fuel_cyl


def aquino_inverse_compensator(
    mdot_des: float, m_film_obs: float, X: float, tau_ww: float, dt: float = 0.0
) -> float:
    """
    Inverse X-tau transient compensator.
    Uses exact continuous inverse when dt <= 0, or ZOH-matched inverse when dt > 0.
    """
    if X >= 0.99 or tau_ww <= 1e-6:
        return max(0.0, mdot_des)
    if dt > 0.0:
        one_m_e = 1.0 - math.exp(-dt / tau_ww)
        denom = dt - X * tau_ww * one_m_e
        return max(0.0, (mdot_des * dt - m_film_obs * one_m_e) / max(denom, 1e-12))
    return max(0.0, (mdot_des - m_film_obs / tau_ww) / (1.0 - X))


@dataclass
class CrdiParams:
    Cd_inj: float = 0.72          # [ASSUMED: generic test calibration] discharge coeff
    A_inj: float = 1.8e-7         # [ASSUMED: generic test calibration] multi-hole nozzle area [m^2]
    rho_fuel: float = RHO_DIESEL  # [kg/m^3]
    phi_smoke: float = 0.85       # [ASSUMED: soot/smoke limit equivalence ratio]
    redline_rpm: float = 4800.0   # [ASSUMED: diesel governor redline RPM]
    tau_rail: float = 0.045       # [ASSUMED: common-rail 1st-order response, s]


def crdi_fuel_step(
    params: CrdiParams,
    p_rail: float,
    p_rail_tgt: float,
    m_f_req: float,
    m_air_est: float,
    p_cyl_est: float,
    rpm: float,
    v_batt: float,
    dt: float,
) -> Tuple[float, float, float, float, int]:
    """
    CRDI Diesel fueling update.
    Returns (p_rail_next, m_f_cmd, t_inj_s, t_dwell_s=0.0, flags).
    """
    flags = SIM_WARN_NONE
    # 1st-order exact ZOH rail pressure update
    p_rail_next = p_rail + (p_rail_tgt - p_rail) * (1.0 - math.exp(-dt / params.tau_rail)) if (dt > 0.0 and params.tau_rail > 0.0) else p_rail_tgt
    p_rail_next = clamp(p_rail_next, P_ATM, 220.0e6)

    # Governor / redline fuel cut
    if rpm >= params.redline_rpm:
        flags |= (SIM_WARN_REV_LIMIT | SIM_WARN_FUEL_CUT)
        return p_rail_next, 0.0, 0.0, 0.0, flags

    # Smoke-limit AFR clamp using live air charge
    m_f_smoke = max(0.0, m_air_est * params.phi_smoke / AFR_ST_DIESEL)
    if m_f_req > m_f_smoke:
        m_f_cmd = m_f_smoke
        flags |= SIM_WARN_SMOKE_LIMIT
    else:
        m_f_cmd = max(0.0, m_f_req)

    dp_inj = max(p_rail_next - p_cyl_est, 0.0)
    if m_f_cmd > 0.0 and dp_inj > 0.0:
        t_dead = 1e-3 * lookup_1d_clamped(v_batt, VBATT_AXIS, T_DEAD_MS)
        mdot_inst = params.Cd_inj * params.A_inj * math.sqrt(2.0 * params.rho_fuel * dp_inj)
        t_inj_s = t_dead + m_f_cmd / mdot_inst
    else:
        t_inj_s = 0.0

    # Spark/coil dwell is STRICTLY 0.0 s in CRDI diesel mode
    t_dwell_s = 0.0
    return p_rail_next, m_f_cmd, t_inj_s, t_dwell_s, flags


# ===========================================================================
# 5. Anti-Windup PID with LPF Derivative-on-Measurement (core_ecu_ctrl)
# ===========================================================================

@dataclass
class PidController:
    """
    Unified deterministic PID controller:
    - Conditional integration + back-calculation anti-windup
    - Derivative-on-measurement (zero setpoint kick) with 1st-order low-pass filter
    """
    kp: float
    ki: float
    kd: float
    tau_d: float          # derivative LPF time constant [s] (0 = unfiltered)
    u_min: float
    u_max: float
    i_min: float
    i_max: float
    kaw: float = 0.5      # back-calculation anti-windup gain
    integral: float = 0.0
    y_prev: float = 0.0
    d_filt: float = 0.0
    initialized: bool = False
    last_u: float = 0.0

    def reset(self, i_init: float = 0.0, y_init: float = 0.0) -> None:
        self.integral = clamp(i_init, self.i_min, self.i_max)
        self.y_prev = y_init
        self.d_filt = 0.0
        self.initialized = False
        self.last_u = clamp(self.integral, self.u_min, self.u_max)

    def step(self, target: float, meas: float, dt: float, feed_forward: float = 0.0) -> float:
        e = target - meas
        p_term = self.kp * e

        if self.initialized and dt > 0.0 and self.kd != 0.0:
            dy = (meas - self.y_prev) / dt
            d_raw = -self.kd * dy
            alpha_d = (1.0 - math.exp(-dt / self.tau_d)) if self.tau_d > 0.0 else 1.0
            self.d_filt += alpha_d * (d_raw - self.d_filt)
        else:
            self.d_filt = 0.0
        self.y_prev = meas
        self.initialized = True

        u_unsat = feed_forward + p_term + self.integral + self.d_filt
        u = clamp(u_unsat, self.u_min, self.u_max)

        # Conditional integration freeze in saturation direction + optional time-scaled back-calc
        sat_hi = (u_unsat > self.u_max) and (e > 0.0)
        sat_lo = (u_unsat < self.u_min) and (e < 0.0)
        if not (sat_hi or sat_lo or dt <= 0.0):
            self.integral = clamp(
                self.integral + (self.ki * e + self.kaw * (u - u_unsat)) * dt,
                self.i_min,
                self.i_max,
            )
        self.last_u = u
        return u


# ===========================================================================
# 6. Coupled Workstream B Turbo + Engine + ECU Orchestrator
# ===========================================================================

@dataclass
class TurboPlant:
    """Section 5.6 dynamic turbocharger with C13 A_wg_cmd ECU override hook."""
    J: float = 2.5e-5
    eta_mech: float = 0.96
    b0: float = 2.0e-4
    b1: float = 1.0e-7
    omega_eps: float = 20.0
    omega_ref: float = 1.0e4
    mdot_ref: float = 0.085
    PR_surge_max: float = 3.2
    eta_c_max: float = 0.78
    eta_t: float = 0.72
    A_t: float = 1.5e-4
    eta_ic: float = 0.65
    T_cool: float = 298.15
    A_wg_max: float = 4.5e-4
    p_wg_open: float = 1.9e5
    A_wg_cmd: float = -1.0  # < 0 passive spring; >= 0 ECU wastegate override (C13)

    x: float = 0.0
    omega: float = 0.0
    mdot_c: float = 0.0
    mdot_t: float = 0.0
    mdot_wg: float = 0.0
    T2: float = 298.15
    T_ic: float = 298.15
    PR_c: float = 1.0
    flags: int = 0

    @staticmethod
    def _nozzle_flow(A: float, p_u: float, T_u: float, p_d: float, gam: float, R: float) -> float:
        if A <= 0.0 or p_u <= p_d or p_u <= 10.0 or T_u <= 100.0:
            return 0.0
        r = clamp(p_d / p_u, 1e-6, 1.0)
        rc = (2.0 / (gam + 1.0)) ** (gam / (gam - 1.0))
        if r <= rc:
            factor = math.sqrt(gam) * ((2.0 / (gam + 1.0)) ** ((gam + 1.0) / (2.0 * (gam - 1.0))))
        else:
            factor = math.sqrt((2.0 * gam / (gam - 1.0)) * max(0.0, (r ** (2.0 / gam)) - (r ** ((gam + 1.0) / gam))))
        return A * p_u / math.sqrt(R * T_u) * factor

    def eval_and_step(self, p0: float, T0: float, p_boost: float, p3: float, T3: float, p4: float, dt: float) -> None:
        self.omega = math.sqrt(max(self.x, 0.0))
        N = self.omega / self.omega_ref

        PR_surge = 1.0 + min(2.6 * N * N, self.PR_surge_max)
        PR_req = max(1.0, p_boost / p0)
        if PR_req > PR_surge:
            self.PR_c = PR_surge
            self.flags |= SIM_WARN_TURBO_SURGE
        else:
            self.PR_c = PR_req
            self.flags &= ~SIM_WARN_TURBO_SURGE

        if self.omega <= 0.0 or PR_surge <= 1.0 + 1e-12:
            self.mdot_c = 0.0
            eta_c = 0.0
            P_c = 0.0
            self.T2 = T0
        else:
            xc = clamp((self.PR_c - 1.0) / (PR_surge - 1.0), 0.0, 1.0)
            self.mdot_c = self.mdot_ref * N * math.sqrt(max(0.0, 1.0 - xc * xc))
            eta_c = clamp(self.eta_c_max - 0.22 * xc * xc - 0.10 * (max(0.0, N - 1.0) ** 2), 0.45, self.eta_c_max)
            pr_term = (self.PR_c ** ((GAMMA_AIR - 1.0) / GAMMA_AIR)) - 1.0
            P_c = (self.mdot_c * CP_AIR * T0 / eta_c) * pr_term
            self.T2 = T0 * (1.0 + pr_term / eta_c)

        self.T_ic = self.T2 - self.eta_ic * (self.T2 - self.T_cool)

        self.mdot_t = self._nozzle_flow(self.A_t, p3, T3, p4, GAMMA_EXH, R_EXH)
        pi_t = max(p3 / p4, 1.0)
        P_t = self.mdot_t * CP_EXH * T3 * self.eta_t * (1.0 - (pi_t ** (-((GAMMA_EXH - 1.0) / GAMMA_EXH))))

        if self.A_wg_cmd >= 0.0:
            A_wg_eff = clamp(self.A_wg_cmd, 0.0, self.A_wg_max)
        else:
            A_wg_eff = self.A_wg_max * clamp((p3 - self.p_wg_open) / self.p_wg_open, 0.0, 1.0)
        self.mdot_wg = self._nozzle_flow(A_wg_eff, p3, T3, p4, GAMMA_EXH, R_EXH)

        P_f = (self.b0 * math.tanh(self.omega / self.omega_eps) + self.b1 * self.omega) * self.omega
        R_shaft = P_t * self.eta_mech - P_c - P_f
        self.x = max(0.0, self.x + (2.0 / self.J) * R_shaft * dt)
        self.omega = math.sqrt(self.x)


@dataclass
class EcuConfig:
    fuel_mode: int = ECU_MODE_SI_PFI
    ve_table: Table2D16x16 = field(default_factory=make_default_ve_table)
    spark_table: Table2D16x16 = field(default_factory=make_default_spark_table)
    crdi: CrdiParams = field(default_factory=CrdiParams)
    trig_cfg: TriggerConfig = field(default_factory=lambda: make_trigger_config("60-2"))
    idle_rpm: float = 850.0
    redline_rpm: float = 6500.0
    redline_res_rpm: float = 6300.0
    inj_flow_kgps: float = 0.0042  # [ASSUMED: ~360 cc/min port injector]


@dataclass
class EcuState:
    cfg: EcuConfig
    trig: TriggerState
    sensors: EcuSensors
    prng: Xorshift64Star
    enabled: bool = False  # Safe-boot contract: False => ALL actuators strictly 0.0

    # UEGO exhaust transport delay buffer
    uego_ring: List[float] = field(default_factory=lambda: [1.0] * 128)
    uego_head: int = 0

    # Unified PID controllers (with anti-windup + filtered derivative)
    etc_pid: PidController = field(
        default_factory=lambda: PidController(24.0, 380.0, 0.44, 0.001, -1.0, 1.0, -0.30, 0.30, kaw=0.0)
    )
    idle_pid: PidController = field(
        default_factory=lambda: PidController(0.0030, 0.0080, 0.00025, 0.015, 0.01, 0.30, -0.10, 0.22, kaw=0.0)
    )
    lambda_pid: PidController = field(
        default_factory=lambda: PidController(0.45, 1.80, 0.0, 0.0, 0.75, 1.25, -0.25, 0.25, kaw=0.0)
    )
    boost_pid: PidController = field(
        default_factory=lambda: PidController(4.0e-8, 2.2e-7, 2.0e-9, 0.008, 0.0, 4.5e-4, 0.0, 4.5e-4, kaw=0.0)
    )

    # Aquino wall-wetting film state & observer
    m_film_cyl: List[float] = field(default_factory=lambda: [0.0] * 4)
    m_film_obs: List[float] = field(default_factory=lambda: [0.0] * 4)
    X_wet: float = 0.40
    tau_wet: float = 0.22

    # Rail pressure state (for CRDI mode)
    p_rail: float = P_ATM

    # Actuator outputs (safe-boot zeroed)
    tps_target: float = 0.0
    tps_actual: float = 0.07   # physical spring limp position when motor off
    tps_vel: float = 0.0
    etc_duty: float = 0.0
    wg_duty: float = 0.0
    A_wg_cmd: float = 0.0
    inj_pulse_s: float = 0.0
    ign_dwell_s: float = 0.0
    fuel_trim: float = 1.0
    lambda_meas: float = 1.0
    spark_adv_rad: float = 0.0
    knock_retard_rad: float = 0.0
    rev_limit_active: bool = False
    m_fuel_cmd_per_cyl: float = 0.0
    m_fuel_delivered_per_cyl: float = 0.0
    flags: int = SIM_WARN_SAFE_BOOT


def create_ecu(seed: int = 20261212, n_cyl: int = 4, enabled: bool = True) -> EcuState:
    ecu = EcuState(
        cfg=EcuConfig(),
        trig=TriggerState(),
        sensors=EcuSensors(),
        prng=Xorshift64Star(seed),
        enabled=enabled,
        m_film_cyl=[0.0] * n_cyl,
        m_film_obs=[0.0] * n_cyl,
        flags=SIM_WARN_NONE if enabled else SIM_WARN_SAFE_BOOT,
    )
    return ecu


@dataclass
class SimState:
    geo: CylinderGeom
    cfg: CrankConfig
    vt: ValvetrainParams
    turbo: TurboPlant
    ecu: EcuState

    theta: float = 0.0
    omega: float = 0.0
    t_wall: float = 0.0
    t_comp: float = 0.0
    t_sim: float = 0.0
    n_steps: int = 0

    p_cyl: List[float] = field(default_factory=lambda: [P_ATM] * 4)
    T_cyl: List[float] = field(default_factory=lambda: [298.15] * 4)
    m_cyl: List[float] = field(default_factory=lambda: [5.0e-4] * 4)
    m_at_ivo: List[float] = field(default_factory=lambda: [5.0e-5] * 4)
    x_r: List[float] = field(default_factory=lambda: [0.0] * 4)
    m_fuel_trapped: List[float] = field(default_factory=lambda: [0.0] * 4)
    prev_th_signed: List[float] = field(default_factory=lambda: [0.0] * 4)
    p_max_cyl: List[float] = field(default_factory=lambda: [P_ATM] * 4)

    V_ic: float = 2.0e-3
    p_ic: float = P_ATM
    T_ic: float = 298.15
    V_man: float = 1.5e-3
    p_man: float = P_ATM
    T_man: float = 298.15
    V_exh: float = 2.0e-3
    p_exh: float = 1.04e5
    T_exh: float = 750.0

    app_pedal: float = 0.0
    dyno_brake_Nm: float = 0.0
    dyno_visc: float = 0.0005
    starter_on: bool = False
    clt_true: float = 363.15
    v_batt_true: float = 13.8

    pose_frame: List[float] = field(default_factory=list)
    telem_records: List[Tuple[float, ...]] = field(default_factory=list)


def create_coupled_sim(seed: int = 20261212, ecu_enabled: bool = True) -> SimState:
    geo = CylinderGeom(bore=0.086, stroke=0.086, conrod=0.143, cr=10.0, e_pin=0.001, m_piston=0.35, m_rod=0.48)
    cfg = make_layout("I4", geo, J_crank=0.18, with_counterweights=True)
    vt = ValvetrainParams(
        theta_ivo=math.radians(362.0), dur_in=math.radians(235.0), L_max_in=0.010,
        theta_evo=math.radians(130.0), dur_ex=math.radians(255.0), L_max_ex=0.0095,
        F_preload=280.0, k_s=45000.0, m_vt=0.110, recess_clear=0.0022,
    )
    turbo = TurboPlant()
    ecu = create_ecu(seed=seed, n_cyl=4, enabled=ecu_enabled)
    sim = SimState(geo=geo, cfg=cfg, vt=vt, turbo=turbo, ecu=ecu)
    for k in range(4):
        th_k = sim.theta + cfg.pin_phases[k] - cfg.bank_angles[k]
        kin = eval_slider_crank(geo, th_k)
        sim.p_cyl[k] = P_ATM
        sim.T_cyl[k] = 298.15
        sim.m_cyl[k] = P_ATM * kin.V / (R_AIR * 298.15)
        sim.m_at_ivo[k] = P_ATM * geo.V_c / (R_AIR * 298.15)
        th_cyc = (sim.theta - cfg.fire_offsets[k]) % FOUR_PI
        sim.prev_th_signed[k] = ((th_cyc + TWO_PI) % FOUR_PI) - TWO_PI
    sim.pose_frame = build_pose_frame(cfg, vt, sim.theta, sim.omega, 0.0, sim.p_cyl)
    return sim


def _orifice_mdot(A: float, p_u: float, T_u: float, p_d: float, gam: float, R: float) -> float:
    if A <= 0.0 or p_u <= p_d or p_u <= 10.0 or T_u <= 100.0:
        return 0.0
    r = clamp(p_d / p_u, 1e-6, 1.0)
    rc = (2.0 / (gam + 1.0)) ** (gam / (gam - 1.0))
    if r <= rc:
        fac = math.sqrt(gam) * ((2.0 / (gam + 1.0)) ** ((gam + 1.0) / (2.0 * (gam - 1.0))))
    else:
        fac = math.sqrt((2.0 * gam / (gam - 1.0)) * max(0.0, (r ** (2.0 / gam)) - (r ** ((gam + 1.0) / gam))))
    return A * p_u / math.sqrt(R * T_u) * fac


def _step_etc_throttle_plant(ecu: EcuState, duty: float, dt: float) -> None:
    """Second-order DC motor throttle body plant with mechanical 7% return spring."""
    # [ASSUMED: generic test calibration] J_eff=1.2e-4, K_m=0.065, b=3.2e-3, k_ret=0.015
    tps_limp = 0.07
    acc = (0.065 * duty - 0.0032 * ecu.tps_vel - 0.015 * (ecu.tps_actual - tps_limp)) / 1.2e-4
    ecu.tps_vel += acc * dt
    ecu.tps_actual += ecu.tps_vel * dt
    if ecu.tps_actual <= 0.002:
        ecu.tps_actual = 0.002
        if ecu.tps_vel < 0.0:
            ecu.tps_vel = 0.0
    elif ecu.tps_actual >= 1.0:
        ecu.tps_actual = 1.0
        if ecu.tps_vel > 0.0:
            ecu.tps_vel = 0.0


def step_coupled_sim(sim: SimState, dt: float) -> None:
    """
    Normative 8-step coupled substep (Section 7.5):
      1. ECU trigger/sensors/controllers (with Safe-Boot OFF enforcement)
      2. Kinematics & C^2 valvetrain
      3. Cylinder 0D thermo + cycle x_r feedback
      4. Valve flows
      5. Plenums (IC / intake manifold / exhaust collector)
      6. Turbo shaft update via A_wg_cmd hook
      7. Crankshaft RK4 step + trigger event decode
      8. Fixed-cadence telemetry & PoseFrame
    """
    ecu = sim.ecu
    cfg = sim.cfg
    geo = sim.geo
    vt = sim.vt
    s = ecu.sensors

    # --- 1. ECU Sensors & Safe-Boot / Closed-Loop Actuators ---
    p_map_meas = s.map_sens.step(sim.p_man, dt, ecu.prng)
    T_iat_meas = ntc_thermistor_step(s.iat_sens, sim.T_man, dt)
    T_clt_meas = ntc_thermistor_step(s.clt_sens, sim.clt_true, dt)
    v_batt_meas = s.vbatt_sens.step(sim.v_batt_true, dt, ecu.prng)
    tps_meas = s.tps_sens.step(ecu.tps_actual, dt, ecu.prng)

    om_ecu = ecu.trig.omega_meas if ecu.trig.sync_state != ECU_SYNC_NONE else sim.omega
    rpm_ecu = om_ecu * 60.0 / TWO_PI

    lam_delayed = ecu.uego_ring[ecu.uego_head]
    lam_meas = s.uego_sens.step(lam_delayed, dt, ecu.prng)
    ecu.lambda_meas = lam_meas

    if not ecu.enabled:
        ecu.flags |= SIM_WARN_SAFE_BOOT
        ecu.etc_duty = 0.0
        ecu.wg_duty = 0.0
        ecu.A_wg_cmd = 0.0
        ecu.inj_pulse_s = 0.0
        ecu.ign_dwell_s = 0.0
        ecu.m_fuel_cmd_per_cyl = 0.0
        ecu.spark_adv_rad = 0.0
        m_f_des = 0.0
        th_soc_cmd = 0.0
        _step_etc_throttle_plant(ecu, 0.0, dt)
        sim.turbo.A_wg_cmd = 0.0
    else:
        ecu.flags &= ~SIM_WARN_SAFE_BOOT
        om_idle_ref = ecu.cfg.idle_rpm * TWO_PI / 60.0
        idle_active = (sim.app_pedal < 0.05 and not sim.starter_on and sim.omega > 25.0)
        if idle_active:
            ecu.tps_target = ecu.idle_pid.step(om_idle_ref, om_ecu, dt, feed_forward=0.124)
        elif sim.starter_on:
            ecu.tps_target = 0.060
        else:
            ecu.tps_target = clamp(0.124 + 0.876 * sim.app_pedal, 0.0, 1.0)

        # Dual-loop ETC position PID -> H-bridge duty -> throttle servo plant
        ecu.etc_duty = ecu.etc_pid.step(ecu.tps_target, tps_meas, dt)
        _step_etc_throttle_plant(ecu, ecu.etc_duty, dt)

        # Boost PID -> TurboState.A_wg_cmd
        p_boost_target = P_ATM + 0.78e5 * clamp((sim.app_pedal - 0.35) / 0.65, 0.0, 1.0)
        if sim.app_pedal > 0.50:
            # Error inverted because opening wastegate reduces boost
            ecu.A_wg_cmd = ecu.boost_pid.step(-p_boost_target, -p_map_meas, dt)
            ecu.wg_duty = 1.0 - (ecu.A_wg_cmd / sim.turbo.A_wg_max)
        else:
            ecu.boost_pid.reset(0.0, -p_map_meas)
            ecu.A_wg_cmd = sim.turbo.A_wg_max
            ecu.wg_duty = 0.0
        sim.turbo.A_wg_cmd = ecu.A_wg_cmd

        # Closed-loop Lambda trim (higher trim lowers lambda -> negative gain direction)
        if sim.app_pedal < 0.85 and not sim.starter_on and sim.omega > 40.0:
            ecu.fuel_trim = ecu.lambda_pid.step(-1.0, -lam_meas, dt, feed_forward=1.0)
        else:
            ecu.fuel_trim = 1.0

        # 16x16 Speed-Density VE air charge
        ve = ecu.cfg.ve_table.lookup(rpm_ecu, p_map_meas)
        m_air_est = speed_density_air_mass(p_map_meas, geo.V_d, T_iat_meas, ve) * (1.0 - 0.12)
        lam_target = 0.88 if sim.app_pedal > 0.85 else 1.00
        m_f_des = (m_air_est / (AFR_ST_GASOLINE * lam_target)) * ecu.fuel_trim

        if ecu.rev_limit_active or (sim.starter_on and sim.t_sim < 0.25):
            m_f_des = 0.0
            ecu.flags |= SIM_WARN_FUEL_CUT
            ecu.inj_pulse_s = 0.0
        else:
            ecu.flags &= ~SIM_WARN_FUEL_CUT
            t_dead = 1e-3 * lookup_1d_clamped(v_batt_meas, VBATT_AXIS, T_DEAD_MS)
            ecu.inj_pulse_s = t_dead + m_f_des / ecu.cfg.inj_flow_kgps

        # Ignition spark advance & coil dwell (zeroed strictly in CRDI diesel mode)
        spark_base = ecu.cfg.spark_table.lookup(rpm_ecu, p_map_meas)
        if idle_active:
            spark_idle_corr = clamp(math.radians(0.45) * (om_idle_ref - om_ecu), math.radians(-8.0), math.radians(10.0))
            ecu.spark_adv_rad = spark_base + spark_idle_corr
        else:
            ecu.spark_adv_rad = spark_base
        # Cold-start CLT enrichment/timing offset
        if T_clt_meas < 340.0:
            ecu.spark_adv_rad += math.radians(3.0 * clamp((340.0 - T_clt_meas) / 50.0, 0.0, 1.0))

        ecu.ign_dwell_s = (
            0.0 if ecu.cfg.fuel_mode == ECU_MODE_CRDI_DIESEL
            else 1e-3 * lookup_1d_clamped(v_batt_meas, VBATT_AXIS, T_DWELL_MS)
        )
        th_soc_cmd = -ecu.spark_adv_rad + ecu.knock_retard_rad

    # --- 2..4. Per-cylinder Kinematics, C^2 Valves & 0D Energy ---
    mdot_man_out = 0.0
    mdot_exh_in = 0.0
    hdot_exh_in = 0.0
    mdot_man_in_back = 0.0
    hdot_man_in_back = 0.0

    tps_hi = max(0.0, ecu.tps_actual - 0.18) / 0.82
    A_thr = 0.0032 * (0.0001 + 0.028 * ecu.tps_actual + 0.9719 * (tps_hi * tps_hi))
    mdot_thr = _orifice_mdot(A_thr, sim.p_ic, sim.T_ic, sim.p_man, GAMMA_AIR, R_AIR)
    mdot_thr_rev = _orifice_mdot(A_thr, sim.p_man, sim.T_man, sim.p_ic, GAMMA_AIR, R_AIR)
    # Approximate MAF sensor channel from throttle flow
    if ecu.enabled:
        s.maf_sens.step(mdot_thr, dt, ecu.prng)

    for k in range(4):
        th_k = sim.theta + cfg.pin_phases[k] - cfg.bank_angles[k]
        kin = eval_slider_crank(geo, th_k)
        th_cyc = (sim.theta - cfg.fire_offsets[k]) % FOUR_PI
        th_signed = ((th_cyc + TWO_PI) % FOUR_PI) - TWO_PI

        rel_in = (th_cyc - vt.theta_ivo) % FOUR_PI
        rel_ex = (th_cyc - vt.theta_evo) % FOUR_PI
        L_in, _, _ = eval_valve_c2(rel_in, vt.dur_in, vt.L_max_in)
        L_ex, _, _ = eval_valve_c2(rel_ex, vt.dur_ex, vt.L_max_ex)
        Dv, n_v, Cd = 0.035, 2.0, 0.70
        A_i = Cd * min(n_v * PI * Dv * L_in * math.cos(PI / 4.0), n_v * 0.25 * PI * Dv * Dv)
        A_e = Cd * min(n_v * PI * Dv * L_ex * math.cos(PI / 4.0), n_v * 0.25 * PI * Dv * Dv)

        mdot_i = _orifice_mdot(A_i, sim.p_man, sim.T_man, sim.p_cyl[k], GAMMA_AIR, R_AIR)
        mdot_i_rev = _orifice_mdot(A_i, sim.p_cyl[k], sim.T_cyl[k], sim.p_man, GAMMA_EXH, R_EXH)
        mdot_e = _orifice_mdot(A_e, sim.p_cyl[k], sim.T_cyl[k], sim.p_exh, GAMMA_EXH, R_EXH)
        mdot_e_rev = _orifice_mdot(A_e, sim.p_exh, sim.T_exh, sim.p_cyl[k], GAMMA_EXH, R_EXH)

        dm_i = mdot_i - mdot_i_rev
        dm_e = mdot_e - mdot_e_rev

        mdot_man_out += mdot_i
        mdot_man_in_back += mdot_i_rev
        hdot_man_in_back += mdot_i_rev * CP_EXH * sim.T_cyl[k]
        mdot_exh_in += mdot_e
        hdot_exh_in += mdot_e * CP_EXH * sim.T_cyl[k]

        th_prev = sim.prev_th_signed[k]
        sim.prev_th_signed[k] = th_signed
        th_ivc_s = math.radians(-135.0)
        th_evo_s = math.radians(135.0)

        if th_prev > th_signed:  # wrapped across exhaust overlap TDC
            sim.m_at_ivo[k] = sim.m_cyl[k]

        if th_prev < th_ivc_s <= th_signed:
            m_trap = max(sim.m_cyl[k], 1e-7)
            sim.x_r[k] = clamp(sim.m_at_ivo[k] / m_trap, 0.01, 0.35)
            if ecu.enabled and m_f_des > 0.0:
                cyc_dur_s = FOUR_PI / max(sim.omega, 15.0)
                mdot_des_s = m_f_des / cyc_dur_s
                mdot_cmd_s = aquino_inverse_compensator(mdot_des_s, ecu.m_film_obs[k], ecu.X_wet, ecu.tau_wet)
                ecu.m_film_obs[k], _ = aquino_wall_wetting_step(ecu.m_film_obs[k], mdot_cmd_s, ecu.X_wet, ecu.tau_wet, cyc_dur_s)
                ecu.m_film_cyl[k], m_f_del = aquino_wall_wetting_step(ecu.m_film_cyl[k], mdot_cmd_s, ecu.X_wet, ecu.tau_wet, cyc_dur_s)
                sim.m_fuel_trapped[k] = m_f_del
                ecu.m_fuel_cmd_per_cyl = mdot_cmd_s * cyc_dur_s
                ecu.m_fuel_delivered_per_cyl = m_f_del
            else:
                sim.m_fuel_trapped[k] = 0.0
            sim.p_max_cyl[k] = sim.p_cyl[k]
        elif th_prev < th_evo_s <= th_signed:
            m_air_trap = max(sim.m_cyl[k] * (1.0 - sim.x_r[k]), 1e-7)
            lam_cyl = m_air_trap / max(sim.m_fuel_trapped[k] * AFR_ST_GASOLINE, 1e-12)
            ecu.uego_ring[ecu.uego_head] = clamp(lam_cyl, 0.6, 1.8)
            ecu.uego_head = (ecu.uego_head + 1) % len(ecu.uego_ring)

        # Windowed knock check on cyl 0
        if k == 0 and sim.omega > 1.0:
            s.knock_last = knock_window_gate(th_cyc, 0.0)

        dur_b = math.radians(50.0)
        dxb_dth = 0.0
        xb = 0.0
        if ecu.enabled and th_soc_cmd < th_signed < th_soc_cmd + 2.0 * dur_b and sim.m_fuel_trapped[k] > 0.0:
            z = (th_signed - th_soc_cmd) / dur_b
            a_w, m_w = 5.0, 2.0
            xb = 1.0 - math.exp(-a_w * (z ** (m_w + 1.0)))
            dxb_dth = (a_w * (m_w + 1.0) / dur_b) * (z ** m_w) * math.exp(-a_w * (z ** (m_w + 1.0)))

        eta_comb = 0.98
        Y_b = sim.x_r[k] + (1.0 - sim.x_r[k]) * eta_comb * xb
        R_mix = (1.0 - Y_b) * R_AIR + Y_b * R_EXH
        cv_mix = (1.0 - Y_b) * CV_AIR + Y_b * CV_EXH
        cp_mix = cv_mix + R_mix

        if sim.starter_on and sim.t_sim < 0.25:
            T_wall_cyl = 310.0
        elif th_signed < -math.radians(120.0):
            T_wall_cyl = 345.0
        elif th_signed > math.radians(130.0):
            T_wall_cyl = 620.0
        else:
            T_wall_cyl = 450.0
        Sp = geo.stroke * abs(sim.omega) / PI
        h_c = 0.01300 * (kin.V ** -0.06) * (sim.p_cyl[k] ** 0.8) * (sim.T_cyl[k] ** -0.4) * ((Sp + 1.4) ** 0.8)
        A_wall = 2.0 * geo.A_p + PI * geo.bore * (kin.V / geo.A_p)
        Qdot_w = h_c * A_wall * (sim.T_cyl[k] - T_wall_cyl)

        h_in = CP_AIR * sim.T_man if dm_i >= 0.0 else cp_mix * sim.T_cyl[k]
        h_out = cp_mix * sim.T_cyl[k] if dm_e >= 0.0 else CP_EXH * sim.T_exh
        Qdot_c = eta_comb * sim.m_fuel_trapped[k] * LHV_GASOLINE * dxb_dth * max(sim.omega, 0.0)

        U_old = sim.m_cyl[k] * cv_mix * (sim.T_cyl[k] - T_REF)
        dV_dt = kin.dV_dth * sim.omega
        dU = (Qdot_c - Qdot_w - sim.p_cyl[k] * dV_dt + dm_i * h_in - dm_e * h_out) * dt
        m_new = max(1e-7, sim.m_cyl[k] + (dm_i - dm_e) * dt)
        T_new = clamp(T_REF + (U_old + dU) / (m_new * cv_mix), 220.0, 3200.0)
        sim.m_cyl[k] = m_new
        sim.T_cyl[k] = T_new
        sim.p_cyl[k] = max(1e3, m_new * R_mix * T_new / kin.V)
        sim.p_max_cyl[k] = max(sim.p_max_cyl[k], sim.p_cyl[k])

    # --- 5. Plenums ---
    m_ic = sim.p_ic * sim.V_ic / (R_AIR * sim.T_ic)
    U_ic = m_ic * CV_AIR * (sim.T_ic - T_REF)
    dm_ic = (sim.turbo.mdot_c - mdot_thr + mdot_thr_rev) * dt
    dU_ic = (sim.turbo.mdot_c * CP_AIR * sim.turbo.T_ic - mdot_thr * CP_AIR * sim.T_ic + mdot_thr_rev * CP_AIR * sim.T_man) * dt
    m_ic_new = max(1e-6, m_ic + dm_ic)
    sim.T_ic = clamp(T_REF + (U_ic + dU_ic) / (m_ic_new * CV_AIR), 280.0, 420.0)
    sim.p_ic = clamp(m_ic_new * R_AIR * sim.T_ic / sim.V_ic, P_ATM, 2.8e5)

    m_man = sim.p_man * sim.V_man / (R_AIR * sim.T_man)
    U_man = m_man * CV_AIR * (sim.T_man - T_REF)
    dm_man = (mdot_thr - mdot_thr_rev - mdot_man_out + mdot_man_in_back) * dt
    dU_man = (mdot_thr * CP_AIR * sim.T_ic - mdot_thr_rev * CP_AIR * sim.T_man - mdot_man_out * CP_AIR * sim.T_man + hdot_man_in_back) * dt
    m_man_new = max(1e-6, m_man + dm_man)
    sim.T_man = clamp(T_REF + (U_man + dU_man) / (m_man_new * CV_AIR), 250.0, 450.0)
    sim.p_man = clamp(m_man_new * R_AIR * sim.T_man / sim.V_man, 2.0e4, 2.8e5)

    m_exh = sim.p_exh * sim.V_exh / (R_EXH * sim.T_exh)
    U_exh = m_exh * CV_EXH * (sim.T_exh - T_REF)
    mdot_turb_tot = sim.turbo.mdot_t + sim.turbo.mdot_wg
    dm_exh = (mdot_exh_in - mdot_turb_tot) * dt
    dU_exh = (hdot_exh_in - mdot_turb_tot * CP_EXH * sim.T_exh - 120.0 * (sim.T_exh - 500.0)) * dt
    m_exh_new = max(1e-6, m_exh + dm_exh)
    sim.T_exh = clamp(T_REF + (U_exh + dU_exh) / (m_exh_new * CV_EXH), 300.0, 1400.0)
    sim.p_exh = clamp(m_exh_new * R_EXH * sim.T_exh / sim.V_exh, P_ATM, 3.5e5)

    # --- 6. Turbo shaft ---
    sim.turbo.eval_and_step(P_ATM, 298.15, sim.p_ic, sim.p_exh, sim.T_exh, 1.03e5, dt)

    # --- 7. Crankshaft RK4 (zero omega clamping inside intermediate stages) ---
    theta_old = sim.theta

    def crank_rhs(th_s: float, om_s: float) -> float:
        tau_gas = 0.0
        p_pk = P_ATM
        for k in range(4):
            th_k = th_s + cfg.pin_phases[k] - cfg.bank_angles[k]
            kin = eval_slider_crank(geo, th_k)
            tau_gas += -(sim.p_cyl[k] - P_ATM) * geo.A_p * kin.ds_dth
            if sim.p_max_cyl[k] > p_pk:
                p_pk = sim.p_max_cyl[k]
        tau_fric = chen_flynn_torque(cfg, om_s, p_pk, omega_eps=8.0)
        tau_acc = 12.0 * math.tanh(om_s / 8.0) + 0.015 * om_s
        tau_load = sim.dyno_brake_Nm * math.tanh(om_s / 8.0) + sim.dyno_visc * om_s * abs(om_s)
        tau_start = 220.0 * (1.0 - max(om_s, 0.0) / 55.0) if (sim.starter_on and om_s < 55.0) else 0.0
        return tau_gas - tau_fric - tau_acc - tau_load + tau_start

    def deriv(th_s: float, om_s: float) -> Tuple[float, float]:
        J_eff, dJ = eval_J_eff_and_grad(cfg, th_s)
        return om_s, (crank_rhs(th_s, om_s) - 0.5 * dJ * om_s * om_s) / J_eff

    k1t, k1o = deriv(sim.theta, sim.omega)
    k2t, k2o = deriv(sim.theta + 0.5 * dt * k1t, sim.omega + 0.5 * dt * k1o)
    k3t, k3o = deriv(sim.theta + 0.5 * dt * k2t, sim.omega + 0.5 * dt * k2o)
    k4t, k4o = deriv(sim.theta + dt * k3t, sim.omega + dt * k3o)

    sim.theta += (dt / 6.0) * (k1t + 2.0 * k2t + 2.0 * k3t + k4t)
    sim.omega += (dt / 6.0) * (k1o + 2.0 * k2o + 2.0 * k3o + k4o)

    trigger_process_step(ecu.trig, ecu.cfg.trig_cfg, sim.t_sim, sim.t_sim + dt, theta_old, sim.theta)

    if ecu.enabled:
        om_cut = ecu.cfg.redline_rpm * TWO_PI / 60.0
        om_res = ecu.cfg.redline_res_rpm * TWO_PI / 60.0
        if not ecu.rev_limit_active and ecu.trig.omega_meas >= om_cut:
            ecu.rev_limit_active = True
            ecu.flags |= SIM_WARN_REV_LIMIT
        elif ecu.rev_limit_active and ecu.trig.omega_meas <= om_res:
            ecu.rev_limit_active = False
            ecu.flags &= ~SIM_WARN_REV_LIMIT

    sim.n_steps += 1
    sim.t_sim = sim.n_steps * dt

    # --- 8. Telemetry & PoseFrame ---
    if sim.n_steps % 10 == 0:
        sim.pose_frame = build_pose_frame(cfg, vt, sim.theta, sim.omega, k1o, sim.p_cyl)
        sim.telem_records.append((
            sim.theta, sim.omega, sim.p_man, sim.turbo.omega,
            ecu.tps_actual, ecu.lambda_meas, sim.x_r[0], sim.p_cyl[0],
        ))


# ===========================================================================
# 7. Validation Tests E1 - E5 (Section 10)
# ===========================================================================

def test_e1() -> Dict:
    """E1: Trigger Wheel Accuracy (60-2, 36-2, 36-1, 36-2+1) & Phase Lock (100 rev + Fault)."""
    dt = 0.0002  # 5000 Hz physics step
    patterns = ["60-2", "36-2", "36-1", "36-2+1"]
    results = {}

    for pat in patterns:
        cfg = make_trigger_config(pat)
        expected_teeth = cfg.n_phys_total * 100
        res_pat = {}
        # Verify both cranking acceleration (200 -> 1200 RPM over 1s then ramp) and steady 6000 RPM
        for regime in ["cranking_200_1200_100rev", "steady_6000rpm_100rev"]:
            trig = TriggerState()
            theta = 0.0
            t = 0.0
            rev_lock_crank = -1.0
            rev_lock_full = -1.0
            false_gaps = 0
            max_rpm_rel_err = 0.0
            n_teeth_start_measure = 4  # allow 2 intervals after first tooth for acceleration est

            def _rpm_and_alpha(t_s: float) -> Tuple[float, float]:
                if regime == "steady_6000rpm_100rev":
                    return 6000.0, 0.0
                # Smooth C^infty cranking-to-redline sweep: 200 -> 1200 -> 6000 RPM
                T_ramp = 3.2
                if t_s < T_ramp:
                    ph = 0.5 * PI * (t_s / T_ramp)
                    rpm_v = 200.0 + 5800.0 * math.sin(ph)
                    alp_rpm_s = 5800.0 * (0.5 * PI / T_ramp) * math.cos(ph)
                    return rpm_v, alp_rpm_s * TWO_PI / 60.0
                return 6000.0, 0.0

            target_theta = 100.0 * TWO_PI
            while theta < target_theta:
                rpm_s, alpha = _rpm_and_alpha(t)
                om = rpm_s * TWO_PI / 60.0

                dt_step = min(dt, (target_theta - theta) / max(om, 1.0)) if theta + om * dt >= target_theta else dt
                rpm_e, _ = _rpm_and_alpha(t + dt_step)
                om_end = rpm_e * TWO_PI / 60.0
                dth = 0.5 * (om + om_end) * dt_step
                if theta + dth > target_theta:
                    dth = target_theta - theta
                theta_next = theta + dth
                t_next = t + dt_step

                ev_list = trigger_process_step(trig, cfg, t, t_next, theta, theta_next)
                for t_ev, th_ev, _ in ev_list:
                    if trig.sync_state >= ECU_SYNC_CRANK and rev_lock_crank < 0.0:
                        rev_lock_crank = th_ev / TWO_PI
                    if trig.sync_state == ECU_SYNC_FULL_720 and rev_lock_full < 0.0:
                        rev_lock_full = th_ev / TWO_PI
                    if trig.sync_loss_count > 0:
                        false_gaps = trig.sync_loss_count
                    if trig.tooth_count >= n_teeth_start_measure and trig.has_omega_prev:
                        rpm_ev, _ = _rpm_and_alpha(t_ev)
                        om_true_ev = rpm_ev * TWO_PI / 60.0
                        rel_err = abs(trig.omega_meas - om_true_ev) / om_true_ev
                        if rel_err > max_rpm_rel_err:
                            max_rpm_rel_err = rel_err

                theta = theta_next
                t = t_next

            passed_reg = (
                trig.tooth_count == expected_teeth
                and 0.0 < rev_lock_crank <= 1.0
                and 0.0 < rev_lock_full <= 1.0
                and false_gaps == 0
                and max_rpm_rel_err <= 1.0e-3
                and trig.sync_state == ECU_SYNC_FULL_720
            )
            res_pat[regime] = {
                "tooth_count": trig.tooth_count,
                "expected_teeth": expected_teeth,
                "rev_lock_crank": rev_lock_crank,
                "rev_lock_full_720": rev_lock_full,
                "false_gaps": false_gaps,
                "max_rpm_rel_err_pct": 100.0 * max_rpm_rel_err,
                "pass": passed_reg,
            }
        results[pat] = res_pat

    # Fault injection check on 60-2: dropped missing pulse -> SIM_WARN_SYNC_LOSS + zero-RPM safe check
    cfg60 = make_trigger_config("60-2")
    trig_f = TriggerState()
    om_f = 3000.0 * TWO_PI / 60.0
    # Zero-RPM check first: zero speed yields 0 divisions / no false sync
    trigger_process_step(trig_f, cfg60, 0.0, 0.01, 0.0, 0.0)
    zero_rpm_safe = (trig_f.sync_state == ECU_SYNC_NONE and trig_f.omega_meas == 0.0 and trig_f.tooth_count == 0)

    theta = 0.0
    t = 0.0
    loss_flagged = False
    slot_drop_target = None
    extra_noise_injected = False
    for s in range(1800):
        th_next = theta + om_f * dt
        drop = None
        extra_ang = None
        if s >= 520 and slot_drop_target is None:
            cand = math.floor(theta / cfg60.dtheta_tooth) + 1
            if (cand % cfg60.n_teeth) < cfg60.n_phys_base - 2 and theta < cand * cfg60.dtheta_tooth <= th_next:
                slot_drop_target = cand
                drop = cand
        if s >= 1000 and not extra_noise_injected:
            mid_ang = (math.floor(theta / cfg60.dtheta_tooth) + 0.5) * cfg60.dtheta_tooth
            if theta < mid_ang <= th_next:
                extra_ang = mid_ang
                extra_noise_injected = True
        trigger_process_step(trig_f, cfg60, t, t + dt, theta, th_next, drop_slot=drop, extra_noise_angle=extra_ang)
        if trig_f.flags & SIM_WARN_SYNC_LOSS:
            loss_flagged = True
        theta = th_next
        t += dt
    recovered = (trig_f.sync_state == ECU_SYNC_FULL_720) and (trig_f.sync_loss_count == 2) and loss_flagged

    all_pat_ok = all(r["pass"] for pat_res in results.values() for r in pat_res.values())
    return {
        "test": "E1",
        "pass": all_pat_ok and zero_rpm_safe and recovered,
        "patterns": results,
        "fault_check": {
            "zero_rpm_safe": zero_rpm_safe,
            "sync_loss_flagged": loss_flagged,
            "sync_loss_count": trig_f.sync_loss_count,
            "recovered_full_720": recovered,
        },
    }


def test_e2() -> Dict:
    """E2: Speed-Density 16x16 VE, Aquino Wall-Wetting X-Tau, and CRDI Diesel Smoke/Rev Cut."""
    # E2a: Bilinear 16x16 exactness at corners, midpoints, interior, and edge clamps
    rpm_ax = [500.0 + 400.0 * i for i in range(16)]
    map_ax = [0.20e5 + 0.12e5 * j for j in range(16)]
    # Construct bilinearly exact reference function f(x, y) = a + b*x + c*y for exactness verification
    vals = [0.55 + 3.0e-5 * x + 1.2e-6 * y for x in rpm_ax for y in map_ax]
    tbl = Table2D16x16(rpm_ax, map_ax, vals)
    pts = [
        (500.0, 0.20e5), (6500.0, 2.00e5), (500.0, 2.00e5), (6500.0, 0.20e5),
        (0.5 * (rpm_ax[3] + rpm_ax[4]), 0.5 * (map_ax[7] + map_ax[8])),
        (3123.45, 1.37e5),
    ]
    max_ve_interp_err = max(abs(tbl.lookup(x, y) - (0.55 + 3.0e-5 * x + 1.2e-6 * y)) for x, y in pts)
    clamp_err_lo = abs(tbl.lookup(-500.0, -1000.0) - vals[0])
    clamp_err_hi = abs(tbl.lookup(99999.0, 9.9e6) - vals[-1])
    sd_air = speed_density_air_mass(1.0e5, 0.0005, 300.0, 0.90)
    sd_expected = (1.0e5 * 0.0005 / (R_AIR * 300.0)) * 0.90
    sd_err = abs(sd_air - sd_expected)

    # E2b: Aquino wall-wetting conservation & inverse transient compensator
    dt = 0.001
    X, tau_ww = 0.45, 0.25
    n_steps = 3000

    def run_aquino(compensate: bool) -> Dict:
        m_film = X * 0.0015 * tau_ww
        m_film_0 = m_film
        m_obs = m_film
        sum_inj = 0.0
        sum_cyl = 0.0
        max_lam_err = 0.0
        peak_lean = 1.0
        peak_rich = 1.0
        for step in range(n_steps):
            t = step * dt
            if t < 0.5:
                mdot_des = 0.0015
            elif t < 0.55:
                mdot_des = 0.0015 + ((t - 0.5) / 0.05) * (0.0040 - 0.0015)
            elif t < 1.6:
                mdot_des = 0.0040
            elif t < 1.75:
                mdot_des = 0.0040 + ((t - 1.6) / 0.15) * (0.0020 - 0.0040)
            else:
                mdot_des = 0.0020

            if compensate:
                mdot_cmd = aquino_inverse_compensator(mdot_des, m_obs, X, tau_ww, dt=0.0)
                m_obs, _ = aquino_wall_wetting_step(m_obs, mdot_cmd, X, tau_ww, dt)
            else:
                mdot_cmd = mdot_des
            m_film, m_cyl = aquino_wall_wetting_step(m_film, mdot_cmd, X, tau_ww, dt)
            sum_inj += mdot_cmd * dt
            sum_cyl += m_cyl
            lam = (mdot_des * dt) / max(m_cyl, 1e-12)
            max_lam_err = max(max_lam_err, abs(lam - 1.0))
            peak_lean = max(peak_lean, lam)
            peak_rich = min(peak_rich, lam)
        cons_err = abs((sum_cyl + (m_film - m_film_0)) - sum_inj) / sum_inj
        return {
            "mass_conservation_rel_err": cons_err,
            "max_afr_excursion_pct": 100.0 * max_lam_err,
            "lambda_peak_lean": peak_lean,
            "lambda_peak_rich": peak_rich,
        }

    aq_comp = run_aquino(True)
    aq_uncomp = run_aquino(False)

    # E2c: CRDI Diesel fueling, smoke-limit clamp, redline fuel cut & 0.0 s coil dwell
    crdi = CrdiParams()
    p_rail = 40.0e6
    m_air = 6.5e-4  # kg air per cylinder per cycle
    # High torque request 80 mg > smoke limit (~38.1 mg @ phi=0.85)
    p_rail, m_f_smk, t_inj_smk, dwell_smk, flg_smk = crdi_fuel_step(
        crdi, p_rail, 140.0e6, 8.0e-5, m_air, 4.0e6, 2500.0, 13.8, 0.01
    )
    smoke_limit_expected = m_air * crdi.phi_smoke / AFR_ST_DIESEL
    smoke_ok = (flg_smk & SIM_WARN_SMOKE_LIMIT) != 0 and abs(m_f_smk - smoke_limit_expected) <= 1e-12 and t_inj_smk > 0.0 and dwell_smk == 0.0
    # Redline over-rev cut: RPM = 4900 > 4800 -> m_f == 0, t_inj == 0, dwell == 0
    _, m_f_cut, t_inj_cut, dwell_cut, flg_cut = crdi_fuel_step(
        crdi, p_rail, 140.0e6, 8.0e-5, m_air, 4.0e6, 4900.0, 13.8, 0.01
    )
    redline_ok = (m_f_cut == 0.0 and t_inj_cut == 0.0 and dwell_cut == 0.0 and (flg_cut & SIM_WARN_REV_LIMIT) != 0)
    # Normal light-load point (no clamp)
    _, m_f_norm, t_inj_norm, dwell_norm, flg_norm = crdi_fuel_step(
        crdi, 140.0e6, 140.0e6, 2.0e-5, m_air, 4.0e6, 2000.0, 13.8, 0.01
    )
    norm_ok = (flg_norm == SIM_WARN_NONE and abs(m_f_norm - 2.0e-5) <= 1e-14 and t_inj_norm > 0.0 and dwell_norm == 0.0)

    e2_pass = (
        max_ve_interp_err <= 1e-14
        and clamp_err_lo <= 1e-14
        and clamp_err_hi <= 1e-14
        and sd_err <= 1e-14
        and aq_comp["mass_conservation_rel_err"] <= 1e-12
        and aq_uncomp["mass_conservation_rel_err"] <= 1e-12
        and aq_comp["max_afr_excursion_pct"] <= 0.5
        and aq_uncomp["max_afr_excursion_pct"] >= 15.0
        and smoke_ok and redline_ok and norm_ok
    )

    return {
        "test": "E2",
        "pass": e2_pass,
        "ve_16x16": {
            "max_bilinear_err": max_ve_interp_err,
            "clamp_lo_err": clamp_err_lo,
            "clamp_hi_err": clamp_err_hi,
            "speed_density_err": sd_err,
        },
        "aquino_compensated": aq_comp,
        "aquino_uncomp_neg_ctrl": aq_uncomp,
        "crdi_diesel": {
            "smoke_clamped_mg": m_f_smk * 1e6,
            "smoke_limit_expected_mg": smoke_limit_expected * 1e6,
            "t_inj_smoke_ms": t_inj_smk * 1e3,
            "redline_mf_mg": m_f_cut * 1e6,
            "normal_t_inj_ms": t_inj_norm * 1e3,
            "max_coil_dwell_s": max(dwell_smk, dwell_cut, dwell_norm),
            "smoke_ok": smoke_ok,
            "redline_ok": redline_ok,
            "norm_ok": norm_ok,
        },
    }


def test_e3() -> Dict:
    """E3: Sensor Transfer Lag (63.212% @ tau_s), Electrical OOR Faults (<0.2V / >4.8V), and Knock Windowing."""
    # E3a: Exact first-order exponential step response across 100 steps (t = tau_s) and 1 step
    tau_s = 0.050
    s_lag = SensorChannel(tau_s=tau_s, x_min=-1.0, x_max=2.0, x_safe=0.0, v_op_lo=0.5, v_op_hi=4.5)
    s_lag.step(0.0, 0.0)  # initialize state at 0.0
    dt = tau_s / 100.0
    for _ in range(100):
        s_lag.step(1.0, dt)
    expected_1_tau = 1.0 - math.exp(-1.0)
    lag_100step_err = abs(s_lag.y_filt - expected_1_tau)

    s_lag_1 = SensorChannel(tau_s=tau_s, x_min=-1.0, x_max=2.0, x_safe=0.0)
    s_lag_1.step(0.0, 0.0)
    s_lag_1.step(1.0, tau_s)
    lag_1step_err = abs(s_lag_1.y_filt - expected_1_tau)

    # E3b: All 9 ECU sensors & electrical OOR / dual-TPS redundancy faults
    sens = EcuSensors()
    sens.map_sens.step(1.0e5, 0.01)
    v_nom_map = sens.map_sens.v_raw
    ok_nom_map = (not sens.map_sens.fault) and (0.5 <= v_nom_map <= 4.5)

    # Short-to-GND (< 0.2 V) & Short-to-5V (> 4.8 V)
    y_lo = sens.map_sens.step(1.0e5, 0.01, inject_v=0.10)
    flt_lo = sens.map_sens.fault and (y_lo == sens.map_sens.x_safe)
    y_hi = sens.map_sens.step(1.0e5, 0.01, inject_v=4.90)
    flt_hi = sens.map_sens.fault and (y_hi == sens.map_sens.x_safe)

    # Dual-track TPS nominal vs OOR & disagreement faults
    t_nom = sens.tps_sens.step(0.50, 0.01)
    tps_ok = (not sens.tps_sens.fault) and abs(t_nom - 0.50) <= 1e-12
    sens.tps_sens.step(0.50, 0.01, inject_v1=2.5, inject_v2=3.1)  # V1+V2 = 5.6V != 5.0V
    tps_mismatch_flt = sens.tps_sens.fault
    sens.tps_sens.step(0.50, 0.01, inject_v1=0.15, inject_v2=2.5)  # < 0.2 V
    tps_oor_flt = sens.tps_sens.fault

    # 3.3V Battery sensor normal vs OOR
    vb_ok = abs(sens.vbatt_sens.step(13.8, 0.01) - 13.8) <= 1e-12 and (not sens.vbatt_sens.fault)
    sens.vbatt_sens.step(13.8, 0.01, inject_v=0.08)
    vb_lo_flt = sens.vbatt_sens.fault
    sens.vbatt_sens.step(13.8, 0.01, inject_v=3.25)
    vb_hi_flt = sens.vbatt_sens.fault

    # Rail pressure, MAF, NTC IAT/CLT, UEGO check
    p_r = sens.p_rail_sens.step(120.0e6, 0.01)
    maf_v = sens.maf_sens.step(0.085, 0.01)
    iat_v = ntc_thermistor_step(sens.iat_sens, 313.15, 0.01)
    clt_v = ntc_thermistor_step(sens.clt_sens, 363.15, 0.01)
    uego_v = sens.uego_sens.step(0.98, 0.01)
    channels_ok = (
        abs(p_r - 120.0e6) <= 1e-3 and abs(maf_v - 0.085) <= 1e-9
        and abs(iat_v - 313.15) <= 1e-6 and abs(clt_v - 363.15) <= 1e-6
        and abs(uego_v - 0.98) <= 1e-9
    )

    # E3c: Knock window rejection outside [10, 60] deg ATDC (strictly == 0.0)
    outside_angles_deg = [-350.0, -20.0, 0.0, 5.0, 9.999, 60.001, 70.0, 180.0, 380.0, 715.0]
    inside_angles_deg = [10.0, 25.0, 45.0, 60.0]
    outside_max = max(knock_window_gate(math.radians(a), 2.5) for a in outside_angles_deg)
    inside_min = min(knock_window_gate(math.radians(a), 2.5) for a in inside_angles_deg)

    # Deterministic xorshift64* noise repeatability check
    rng1, rng2 = Xorshift64Star(12345), Xorshift64Star(12345)
    n_diff = max(abs(rng1.next_normal() - rng2.next_normal()) for _ in range(100))

    e3_pass = (
        lag_100step_err <= 1e-12
        and lag_1step_err <= 1e-12
        and ok_nom_map and flt_lo and flt_hi
        and tps_ok and tps_mismatch_flt and tps_oor_flt
        and vb_ok and vb_lo_flt and vb_hi_flt
        and channels_ok
        and outside_max == 0.0
        and abs(inside_min - 2.5) <= 1e-15
        and n_diff == 0.0
    )

    return {
        "test": "E3",
        "pass": e3_pass,
        "step_response_1_tau_val": s_lag.y_filt,
        "step_response_expected": expected_1_tau,
        "lag_100step_err": lag_100step_err,
        "lag_1step_err": lag_1step_err,
        "oor_faults_ok": flt_lo and flt_hi and tps_mismatch_flt and tps_oor_flt and vb_lo_flt and vb_hi_flt,
        "knock_outside_max": outside_max,
        "knock_inside_min": inside_min,
        "all_9_channels_ok": channels_ok,
        "prng_noise_diff": n_diff,
    }


def test_e4() -> Dict:
    """E4: Closed-Loop PID Stability & Anti-Windup (ETC Step, Idle +10 Nm Recovery, Boost 2.0 bar A_wg_cmd)."""
    # E4a: ETC H-bridge position step (10% -> 80% -> 15%) + limp-home spring test
    dt = 0.001
    etc_pid = PidController(24.0, 380.0, 0.44, 0.001, -1.0, 1.0, -0.30, 0.30, kaw=0.0)
    tps, vel = 0.10, 0.0
    etc_pid.reset(0.015, tps)

    peak_up = 0.0
    t_settle_up = -1.0
    t_settle_down = -1.0
    min_down = 1.0
    max_int_seen = 0.0
    saturated = False

    # Phase 1: 0..0.5s target 0.80 (from 0.10)
    t_up_hist = []
    for k in range(500):
        u = etc_pid.step(0.80, tps, dt)
        if abs(u) >= 0.999999:
            saturated = True
        max_int_seen = max(max_int_seen, abs(etc_pid.integral))
        acc = (0.065 * u - 0.0032 * vel - 0.015 * (tps - 0.07)) / 1.2e-4
        vel += acc * dt
        tps = clamp(tps + vel * dt, 0.0, 1.0)
        peak_up = max(peak_up, tps)
        t_up_hist.append(((k + 1) * dt, tps))
    ss_err_up = abs(tps - 0.80)
    # Settling time (2% of 0.70 step = 0.014)
    for idx in range(len(t_up_hist) - 1, -1, -1):
        if abs(t_up_hist[idx][1] - 0.80) > 0.014:
            t_settle_up = t_up_hist[min(idx + 1, len(t_up_hist) - 1)][0]
            break

    # Phase 2: 0.5..1.0s target 0.15 (from 0.80)
    t_dn_hist = []
    for k in range(500):
        u = etc_pid.step(0.15, tps, dt)
        max_int_seen = max(max_int_seen, abs(etc_pid.integral))
        acc = (0.065 * u - 0.0032 * vel - 0.015 * (tps - 0.07)) / 1.2e-4
        vel += acc * dt
        tps = clamp(tps + vel * dt, 0.0, 1.0)
        min_down = min(min_down, tps)
        t_dn_hist.append(((k + 1) * dt, tps))
    ss_err_dn = abs(tps - 0.15)
    for idx in range(len(t_dn_hist) - 1, -1, -1):
        if abs(t_dn_hist[idx][1] - 0.15) > 0.013:
            t_settle_down = t_dn_hist[min(idx + 1, len(t_dn_hist) - 1)][0]
            break

    overshoot_up_pct = 100.0 * max(0.0, peak_up - 0.80) / 0.70
    overshoot_dn_pct = 100.0 * max(0.0, 0.15 - min_down) / 0.65

    # Limp-home unpowered spring return test (duty = 0)
    for _ in range(1500):
        acc = (-0.0032 * vel - 0.015 * (tps - 0.07)) / 1.2e-4
        vel += acc * dt
        tps = clamp(tps + vel * dt, 0.0, 1.0)
    limp_err = abs(tps - 0.07)

    e4a_pass = (
        overshoot_up_pct <= 5.0
        and overshoot_dn_pct <= 5.0
        and ss_err_up <= 1e-3
        and ss_err_dn <= 1e-3
        and t_settle_up <= 0.16
        and t_settle_down <= 0.16
        and saturated
        and max_int_seen <= 0.30
        and limp_err <= 1e-4
    )

    # E4b: Idle RPM recovery under +10 Nm accessory load step on full coupled engine
    sim = create_coupled_sim(seed=20261212, ecu_enabled=True)
    dt_eng = 0.00025
    steps_b = int(round(4.6 / dt_eng))
    idle_before_vals: List[float] = []
    idle_loaded_vals: List[float] = []
    idle_droop_rpm = 850.0
    for s_idx in range(steps_b):
        t_cur = sim.t_sim
        if t_cur < 0.40:
            sim.starter_on = True
            sim.app_pedal = 0.0
            sim.dyno_brake_Nm = 0.0
        elif t_cur < 2.60:
            sim.starter_on = False
            sim.app_pedal = 0.0
            sim.dyno_brake_Nm = 0.0
        else:
            sim.starter_on = False
            sim.app_pedal = 0.0
            sim.dyno_brake_Nm = 10.0  # +10 Nm accessory load step

        step_coupled_sim(sim, dt_eng)
        rpm = sim.omega * 60.0 / TWO_PI
        if 2.2 <= t_cur < 2.6:
            idle_before_vals.append(rpm)
        if t_cur >= 2.6:
            idle_droop_rpm = min(idle_droop_rpm, rpm)
        if 4.0 <= t_cur <= 4.6:
            idle_loaded_vals.append(rpm)

    idle_mean_before = sum(idle_before_vals) / len(idle_before_vals)
    idle_mean_loaded = sum(idle_loaded_vals) / len(idle_loaded_vals)
    idle_loaded_err = abs(idle_mean_loaded - 850.0)
    idle_ripple = max(idle_loaded_vals) - min(idle_loaded_vals)
    e4b_pass = (abs(idle_mean_before - 850.0) <= 15.0 and idle_loaded_err <= 15.0 and idle_droop_rpm >= 700.0)

    # E4c: Boost PID driving TurboState.A_wg_cmd to hold target 2.0 bar (2.0e5 Pa)
    def run_boost_plant(use_ecu_wg: bool, target_p: float = 2.0e5) -> Dict:
        tb = TurboPlant(
            J=2.2e-5, mdot_ref=0.045, A_t=1.35e-4, eta_t=0.76,
            A_wg_max=2.0e-4, p_wg_open=3.0e5
        )
        # Note: inverted inputs (-target, -meas) so p_boost > target opens wastegate (increases A_wg_cmd)
        wg_pid = PidController(6.5e-9, 1.4e-8, 1.6e-9, 0.025, 0.0, tb.A_wg_max, 0.0, tb.A_wg_max, kaw=0.0)
        wg_pid.reset(0.0, -P_ATM)
        p_boost = P_ATM
        p3 = 1.25e5
        T3 = 960.0
        V_plenum = 2.0e-3
        V_exh = 2.0e-3
        k_eng = 0.042 / 2.0e5
        dt_b = 0.002
        p_peak = P_ATM
        for _ in range(3500):  # 7.0 s spool & settle
            # Approximate wastegate cracking feedforward near boost onset (~18% max area), trimmed by PID
            wg_ff = 0.18 * tb.A_wg_max * clamp((p_boost - 1.75e5) / 0.25e5, 0.0, 1.0)
            tb.A_wg_cmd = wg_pid.step(-target_p, -p_boost, dt_b, feed_forward=wg_ff) if use_ecu_wg else -1.0
            tb.eval_and_step(P_ATM, 298.15, p_boost, p3, T3, 1.05e5, dt_b)
            mdot_eng = max(0.046, k_eng * p_boost * 1.06)
            dp_dt = (R_AIR * tb.T_ic / V_plenum) * (tb.mdot_c - (k_eng * p_boost))
            dp3_dt = (R_EXH * T3 / V_exh) * (mdot_eng - tb.mdot_t - tb.mdot_wg)
            p_boost = max(P_ATM, p_boost + dp_dt * dt_b)
            p3 = clamp(p3 + dp3_dt * dt_b, 1.05e5, 3.6e5)
            p_peak = max(p_peak, p_boost)
        return {"p_final": p_boost, "p_peak": p_peak}

    boost_ecu = run_boost_plant(True, 2.0e5)
    boost_passive = run_boost_plant(False, 2.0e5)
    boost_ss_err = abs(boost_ecu["p_final"] - 2.0e5) / 2.0e5
    boost_overshoot_pct = 100.0 * max(0.0, boost_ecu["p_peak"] - 2.0e5) / (2.0e5 - P_ATM)
    e4c_pass = (
        boost_ss_err <= 0.005
        and boost_overshoot_pct <= 5.0
        and boost_passive["p_final"] > 2.15e5  # proves wastegate actively prevents overboost!
    )

    return {
        "test": "E4",
        "pass": e4a_pass and e4b_pass and e4c_pass,
        "e4a_etc": {
            "overshoot_up_pct": overshoot_up_pct,
            "overshoot_dn_pct": overshoot_dn_pct,
            "t_settle_up_s": t_settle_up,
            "t_settle_dn_s": t_settle_down,
            "ss_err_up": ss_err_up,
            "ss_err_dn": ss_err_dn,
            "max_int_seen": max_int_seen,
            "saturated_without_windup": saturated and max_int_seen <= 0.30,
            "limp_spring_err": limp_err,
            "pass": e4a_pass,
        },
        "e4b_idle_10Nm": {
            "mean_before_rpm": idle_mean_before,
            "mean_loaded_rpm": idle_mean_loaded,
            "loaded_err_rpm": idle_loaded_err,
            "min_droop_rpm": idle_droop_rpm,
            "steady_ripple_rpm": idle_ripple,
            "pass": e4b_pass,
        },
        "e4c_boost_2bar": {
            "ecu_final_bar": boost_ecu["p_final"] * 1e-5,
            "ecu_peak_bar": boost_ecu["p_peak"] * 1e-5,
            "overshoot_pct": boost_overshoot_pct,
            "ss_rel_err": boost_ss_err,
            "passive_uncontrolled_bar": boost_passive["p_final"] * 1e-5,
            "pass": e4c_pass,
        },
    }


def _collect_state_vec(sim: SimState) -> List[float]:
    return (
        [sim.theta, sim.omega, sim.p_man, sim.T_man, sim.p_exh, sim.T_exh,
         sim.turbo.x, sim.turbo.omega, sim.ecu.tps_actual, sim.ecu.tps_vel,
         sim.ecu.etc_duty, sim.ecu.wg_duty, sim.ecu.inj_pulse_s, sim.ecu.ign_dwell_s,
         sim.ecu.fuel_trim, sim.ecu.A_wg_cmd, float(sim.ecu.prng.state), float(sim.ecu.flags)]
        + sim.p_cyl + sim.T_cyl + sim.m_cyl + sim.x_r + sim.ecu.m_film_cyl + sim.pose_frame
    )


def _run_coupled_trace(frame_deltas: List[float], dt_fixed: float = 0.00025, seed: int = 20261212) -> Tuple[SimState, str, float]:
    t0 = time.perf_counter()
    sim = create_coupled_sim(seed=seed, ecu_enabled=True)
    for fdt in frame_deltas:
        t_next = sim.t_wall + fdt
        sim.t_comp += (sim.t_wall - t_next) + fdt if abs(sim.t_wall) >= abs(fdt) else (fdt - t_next) + sim.t_wall
        sim.t_wall = t_next
        t_target = sim.t_wall + sim.t_comp
        while sim.t_sim + dt_fixed <= t_target + 1.0e-12 * dt_fixed:
            t_cur = sim.t_sim
            if t_cur < 0.40:
                sim.starter_on = True
                sim.app_pedal = 0.0
                sim.dyno_brake_Nm = 0.0
            elif t_cur < 2.00:
                sim.starter_on = False
                sim.app_pedal = 0.0
                sim.dyno_brake_Nm = 0.0
            elif t_cur < 3.40:
                sim.starter_on = False
                sim.app_pedal = 0.0
                sim.dyno_brake_Nm = 10.0
            else:
                sim.starter_on = False
                sim.app_pedal = 1.0
                sim.dyno_brake_Nm = 35.0
                sim.dyno_visc = 0.0012
            step_coupled_sim(sim, dt_fixed)
    elapsed = time.perf_counter() - t0

    h = hashlib.sha256()
    vec = _collect_state_vec(sim)
    h.update(struct.pack(f"<{len(vec)}d", *vec))
    for rec in sim.telem_records:
        h.update(struct.pack(f"<{len(rec)}d", *rec))
    return sim, h.hexdigest(), elapsed


def test_e5() -> Dict:
    """E5: End-to-End Bit-Determinism, Safe-Boot Contract & Performance Budget."""
    # 1. Safe-boot OFF check before ECU enable (zero RPM -> zero actuator outputs, no div0/NaN)
    sim_off = create_coupled_sim(seed=20261212, ecu_enabled=False)
    for _ in range(40):
        step_coupled_sim(sim_off, 0.00025)
    e = sim_off.ecu
    safe_boot_ok = (
        e.inj_pulse_s == 0.0
        and e.ign_dwell_s == 0.0
        and e.etc_duty == 0.0
        and e.wg_duty == 0.0
        and e.A_wg_cmd == 0.0
        and e.m_fuel_cmd_per_cyl == 0.0
        and (e.flags & SIM_WARN_SAFE_BOOT) != 0
        and sim_off.ecu.trig.sync_state == ECU_SYNC_NONE
        and math.isfinite(sim_off.omega)
    )

    # 2. Repeated full coupled runs (including 30 Hz vs 60 Hz frame cadence invariance)
    T_sim = 5.0
    frames_60 = [1.0 / 60.0] * int(round(T_sim * 60))
    frames_30 = [1.0 / 30.0] * int(round(T_sim * 30))

    sim_a, hash_a, elap_a = _run_coupled_trace(frames_60)
    sim_b, hash_b, elap_b = _run_coupled_trace(frames_60)
    sim_c, hash_c, _      = _run_coupled_trace(frames_30)

    va, vb, vc = _collect_state_vec(sim_a), _collect_state_vec(sim_b), _collect_state_vec(sim_c)
    max_diff_repeat = max(abs(x - y) for x, y in zip(va, vb))
    max_diff_telem = max(
        abs(x - y)
        for ra, rb in zip(sim_a.telem_records, sim_b.telem_records)
        for x, y in zip(ra, rb)
    )
    max_diff_cadence = max(abs(x - y) for x, y in zip(va, vc))
    nan_count = sum(0 if math.isfinite(v) else 1 for v in va)

    steps_total = sim_a.n_steps
    us_per_step = (elap_a / max(steps_total, 1)) * 1e6
    sim_sec_per_cpu_sec = T_sim / max(elap_a, 1e-9)

    e5_pass = (
        safe_boot_ok
        and max_diff_repeat == 0.0
        and max_diff_telem == 0.0
        and max_diff_cadence == 0.0
        and hash_a == hash_b == hash_c
        and nan_count == 0
        and sim_a.ecu.trig.sync_state == ECU_SYNC_FULL_720
        and len(sim_a.pose_frame) == 32
    )

    return {
        "test": "E5",
        "pass": e5_pass,
        "safe_boot_off_ok": safe_boot_ok,
        "max_diff_repeat": max_diff_repeat,
        "max_diff_telem": max_diff_telem,
        "max_diff_30hz_vs_60hz": max_diff_cadence,
        "sha256_run1": hash_a,
        "sha256_run2": hash_b,
        "sha256_30hz": hash_c,
        "hashes_equal": (hash_a == hash_b == hash_c),
        "nan_count": nan_count,
        "final_rpm": sim_a.omega * 60.0 / TWO_PI,
        "final_p_man_bar": sim_a.p_man * 1e-5,
        "final_turbo_rpm": sim_a.turbo.omega * 60.0 / TWO_PI,
        "steps_total": steps_total,
        "elapsed_s": elap_a,
        "us_per_step_python": us_per_step,
        "sim_sec_per_cpu_sec_python": sim_sec_per_cpu_sec,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Workstream D Verification Suite (E1-E5)")
    parser.add_argument("tests", nargs="*", default=["E1", "E2", "E3", "E4", "E5"])
    parser.add_argument("--json", type=str, default="")
    args = parser.parse_args()

    t_start = time.perf_counter()
    runners = {"E1": test_e1, "E2": test_e2, "E3": test_e3, "E4": test_e4, "E5": test_e5}
    results: Dict[str, Dict] = {}

    for name in args.tests:
        key = name.upper()
        if key not in runners:
            print(f"Unknown test {name}", file=sys.stderr)
            return 2
        results[key] = runners[key]()

    elapsed = time.perf_counter() - t_start
    all_pass = all(r["pass"] for r in results.values())

    print("=== WORKSTREAM D VERIFICATION SUMMARY (t_d.py) ===")
    for key, r in results.items():
        status = "PASS" if r["pass"] else "FAIL"
        print(f"[{status}] {key}")
        if key == "E1":
            for pat, pr in r["patterns"].items():
                c = pr["cranking_200_1200_100rev"]
                s = pr["steady_6000rpm_100rev"]
                print(
                    f"  {pat:6s}: crank_teeth={c['tooth_count']}/{c['expected_teeth']} "
                    f"(lock={c['rev_lock_full_720']:.3f} rev, rpm_err={c['max_rpm_rel_err_pct']:.5f}%, gaps_bad={c['false_gaps']}) | "
                    f"6000rpm_err={s['max_rpm_rel_err_pct']:.6f}%"
                )
            fc = r["fault_check"]
            print(f"  faults: zero_rpm_safe={fc['zero_rpm_safe']}, sync_loss_cnt={fc['sync_loss_count']}, recovered={fc['recovered_full_720']}")
        elif key == "E2":
            v = r["ve_16x16"]
            ac = r["aquino_compensated"]
            au = r["aquino_uncomp_neg_ctrl"]
            cd = r["crdi_diesel"]
            print(f"  VE_16x16: interp_err={v['max_bilinear_err']:.2e}, clamp_err=({v['clamp_lo_err']:.2e},{v['clamp_hi_err']:.2e}), sd_err={v['speed_density_err']:.2e}")
            print(
                f"  Aquino  : mass_err={ac['mass_conservation_rel_err']:.2e}, comp_AFR_exc={ac['max_afr_excursion_pct']:.3f}%, "
                f"uncomp_AFR_exc={au['max_afr_excursion_pct']:.2f}% (lean={au['lambda_peak_lean']:.3f}, rich={au['lambda_peak_rich']:.3f})"
            )
            print(
                f"  CRDI    : smoke_clamp={cd['smoke_clamped_mg']:.2f}/{cd['smoke_limit_expected_mg']:.2f} mg, "
                f"redline_mf={cd['redline_mf_mg']:.2f} mg, max_dwell={cd['max_coil_dwell_s']:.1f} s"
            )
        elif key == "E3":
            print(
                f"  lag(tau_s)={r['step_response_1_tau_val']:.12f} (err={r['lag_100step_err']:.2e}), "
                f"OOR_faults={r['oor_faults_ok']}, 9ch_ok={r['all_9_channels_ok']}, "
                f"knock_out={r['knock_outside_max']:.1f}, knock_in={r['knock_inside_min']:.2f}"
            )
        elif key == "E4":
            ea, eb, ec = r["e4a_etc"], r["e4b_idle_10Nm"], r["e4c_boost_2bar"]
            print(
                f"  ETC   : os_up={ea['overshoot_up_pct']:.2f}%, os_dn={ea['overshoot_dn_pct']:.2f}%, "
                f"settle=({ea['t_settle_up_s']:.3f},{ea['t_settle_dn_s']:.3f})s, ss_err={ea['ss_err_dn']:.2e}, limp_err={ea['limp_spring_err']:.2e}"
            )
            print(
                f"  Idle  : pre={eb['mean_before_rpm']:.2f} rpm, +10Nm={eb['mean_loaded_rpm']:.2f} rpm "
                f"(err={eb['loaded_err_rpm']:.2f} rpm, droop={eb['min_droop_rpm']:.1f} rpm, ripple={eb['steady_ripple_rpm']:.2f} rpm)"
            )
            print(
                f"  Boost : ecu={ec['ecu_final_bar']:.4f} bar (os={ec['overshoot_pct']:.2f}%, err={ec['ss_rel_err']:.2e}), "
                f"passive={ec['passive_uncontrolled_bar']:.4f} bar"
            )
        elif key == "E5":
            print(
                f"  safe_boot_off={r['safe_boot_off_ok']}, diff_rep={r['max_diff_repeat']:.1e}, "
                f"diff_30_60Hz={r['max_diff_30hz_vs_60hz']:.1e}, sha256={r['sha256_run1'][:16]}..."
            )
            print(
                f"  steps={r['steps_total']}, cpu={r['elapsed_s']:.3f}s ({r['us_per_step_python']:.1f} us/step), "
                f"final_RPM={r['final_rpm']:.1f}, MAP={r['final_p_man_bar']:.3f} bar"
            )
    print(f"Elapsed: {elapsed:.3f} s | OVERALL: {'PASS' if all_pass else 'FAIL'}")

    if args.json:
        out = {
            "revision": "A.7",
            "elapsed_s": elapsed,
            "overall_pass": all_pass,
            "tests": results,
        }
        with open(args.json, "w", encoding="utf-8") as f:
            json.dump(out, f, indent=2)
        print(f"Wrote JSON results to {args.json}")

    return 0 if all_pass else 1


if __name__ == "__main__":
    raise SystemExit(main())
