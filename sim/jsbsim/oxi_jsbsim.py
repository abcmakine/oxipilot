# SPDX-License-Identifier: BSD-3-Clause
"""JSBSim <-> Oxipilot bridge (oxi-simlink adapter).

JSBSim provides rigid-body dynamics, WGS84 gravity/geodesy, the standard
atmosphere and spring-damper ground contact. This adapter:

  * every 1 ms derives (noisy) sensor measurements from the JSBSim state and
    sends them to the autopilot as a ``SensorFrame``,
  * runs the motor commands in the reply ``ActuatorFrame`` through the motor model,
    and writes the rotor thrusts and yaw moment into JSBSim as external forces,
  * does not advance until the reply arrives (lockstep).

Usage (autopilot first)::

    sim-runner --external 127.0.0.1:9002 --expect-hover
    python oxi_jsbsim.py --duration 40

Frames: the JSBSim body axes are FRD and the local frame is NED, the same as
the protocol, so no conversion is needed. Protocol definition: ``sim/simlink/src/lib.rs``.
"""

import argparse
import math
import os
import random
import socket
import struct
import sys
import time

import jsbsim

# --- protocol (same as sim/simlink) ---------------------------------------
MAGIC = int.from_bytes(b"OXSL", "little")
VERSION = 1
KIND_SENSOR, KIND_ACTUATOR = 1, 2
F_IMU, F_BARO, F_GNSS, F_MAG, F_TRUTH = 1, 2, 4, 8, 16
SENSOR_FMT = "<IHHIQI3f3f2f3i3f3fB3x3f3f3f4f"
ACTUATOR_FMT = "<IHHIQBBBx12f8f"
assert struct.calcsize(SENSOR_FMT) == 148
assert struct.calcsize(ACTUATOR_FMT) == 104

# --- vehicle (same as core-vehicle QuadXParams::quad_x_2kg) ------------------
MAX_THRUST_N = 12.0
MOTOR_TAU_S = 0.03
YAW_MOMENT_PER_THRUST_M = 0.016
YAW_SIGN = (1.0, 1.0, -1.0, -1.0)
YAW_COUPLE_D_M = 0.2
DRAG_NS_PER_M = 0.1
# Rotor reaction (sim_vehicles QuadParams::quad_x_2kg): J_r * Omega_max of a
# 10-inch propeller and motor bell, N m s. Speeding a rotor up pushes the
# frame the other way, the same sign as its drag torque (ADR-0020).
ROTOR_MOMENTUM_NMS = 5.5e-5 * 1000.0

N_TO_LBF = 0.224809
FT = 0.3048
PSF_TO_PA = 47.880258
EARTH_R_M = 6_378_137.0
MAG_NED_GAUSS = (0.2, 0.0, 0.4)


def quat_from_euler(phi, theta, psi):
    cr, sr = math.cos(phi / 2), math.sin(phi / 2)
    cp, sp = math.cos(theta / 2), math.sin(theta / 2)
    cy, sy = math.cos(psi / 2), math.sin(psi / 2)
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


def rotate_inv(q, v):
    """Rotates a NED vector into the body frame (q: body to NED)."""
    w, x, y, z = q
    # R^T v
    r = (
        (1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)),
        (2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)),
        (2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)),
    )
    return tuple(r[0][i] * v[0] + r[1][i] * v[1] + r[2][i] * v[2] for i in range(3))


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--server", default="127.0.0.1:9002")
    ap.add_argument("--duration", type=float, default=40.0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--lat", type=float, default=41.0)
    ap.add_argument("--lon", type=float, default=29.0)
    a = ap.parse_args()
    host, port = a.server.rsplit(":", 1)
    server = (host, int(port))
    rng = random.Random(a.seed)
    gauss = rng.gauss

    here = os.path.dirname(os.path.abspath(__file__))
    # The root folder is this directory; model paths are resolved against it.
    fdm = jsbsim.FGFDMExec(here)
    fdm.set_debug_level(0)
    fdm.set_aircraft_path("aircraft")
    fdm.set_engine_path("aircraft")
    fdm.set_systems_path("aircraft")
    if not fdm.load_model("oxiquad"):
        sys.exit("failed to load the oxiquad model")
    fdm["ic/lat-geod-deg"] = a.lat
    fdm["ic/long-gc-deg"] = a.lon
    fdm["ic/terrain-elevation-ft"] = 0.0
    fdm["ic/h-agl-ft"] = 0.12 / FT
    for k in ("ic/phi-rad", "ic/theta-rad", "ic/psi-true-rad", "ic/u-fps", "ic/v-fps",
              "ic/w-fps", "ic/p-rad_sec", "ic/q-rad_sec", "ic/r-rad_sec"):
        fdm[k] = 0.0
    dt = 1e-3
    fdm.set_dt(dt)
    fdm.run_ic()

    lat0, lon0 = math.radians(a.lat), math.radians(a.lon)
    h0 = fdm["position/h-agl-ft"] * FT
    alpha = 1.0 - math.exp(-dt / MOTOR_TAU_S)
    speed = [0.0] * 4

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(0.2)
    steps = int(a.duration / dt)
    for k in range(steps):
        t_us = k * 1000
        mass_slug = fdm["inertia/mass-slugs"]
        q = quat_from_euler(fdm["attitude/phi-rad"], fdm["attitude/theta-rad"],
                            fdm["attitude/psi-rad"])
        # Specific force = total non-gravity force / mass (body frame).
        f_b = [fdm["forces/fb%s-total-lbs" % c] / mass_slug * FT for c in "xyz"]
        gyro = [fdm["velocities/%s-rad_sec" % c] for c in "pqr"]
        v_ned = [fdm["velocities/v-north-fps"] * FT, fdm["velocities/v-east-fps"] * FT,
                 fdm["velocities/v-down-fps"] * FT]
        lat = math.radians(fdm["position/lat-geod-deg"])
        lon = math.radians(fdm["position/long-gc-deg"])
        h_agl = fdm["position/h-agl-ft"] * FT
        pos_ned = [(lat - lat0) * EARTH_R_M, (lon - lon0) * EARTH_R_M * math.cos(lat0),
                   -(h_agl - h0)]

        flags = F_IMU | F_TRUTH
        gyro_n = [g + gauss(0, 0.003) for g in gyro]
        acc_n = [x + gauss(0, 0.03) for x in f_b]
        pressure = fdm["atmosphere/P-psf"] * PSF_TO_PA
        temp_c = (fdm["atmosphere/T-R"] - 491.67) * 5.0 / 9.0
        lat_e7 = lon_e7 = alt_mm = 0
        gvel = [0.0] * 3
        if k % 20 == 0:
            flags |= F_BARO | F_MAG
            pressure += gauss(0, 1.0)
        if k % 100 == 0:
            flags |= F_GNSS
            lat_e7 = int(round((fdm["position/lat-geod-deg"] + gauss(0, 0.3) / 111_320.0) * 1e7))
            lon_e7 = int(round((fdm["position/long-gc-deg"]
                                + gauss(0, 0.3) / (111_320.0 * math.cos(lat0))) * 1e7))
            alt_mm = int(round((fdm["position/h-sl-meters"] + gauss(0, 0.5)) * 1000))
            gvel = [v + gauss(0, 0.05) for v in v_ned]
        mag = [m + gauss(0, 0.005) for m in rotate_inv(q, MAG_NED_GAUSS)]

        frame = struct.pack(
            SENSOR_FMT, MAGIC, VERSION, KIND_SENSOR, k & 0xFFFF_FFFF, t_us, flags,
            *gyro_n, *acc_n, pressure, temp_c, lat_e7, lon_e7, alt_mm, *gvel,
            0.5, 0.8, 0.1, 14, *mag, *pos_ned, *v_ned, *q)

        # The same frame is re-sent until a reply arrives. It is bounded by time:
        # the autopilot may start late (Windows scans a new .exe on first launch);
        # a packet sent in the meantime raises ConnectionResetError.
        reply = None
        deadline = time.monotonic() + (15.0 if k == 0 else 2.0)
        while time.monotonic() < deadline:
            sock.sendto(frame, server)
            try:
                data, _ = sock.recvfrom(512)
            except socket.timeout:
                continue
            except ConnectionResetError:
                time.sleep(0.05)
                continue
            if len(data) != 104:
                continue
            u = struct.unpack(ACTUATOR_FMT, data)
            if u[0] == MAGIC and u[2] == KIND_ACTUATOR and u[3] == (k & 0xFFFF_FFFF):
                reply = u
                break
        if reply is None:
            sys.exit("autopilot is not responding (t = %.3f s)" % (t_us * 1e-6))
        armed = reply[5] != 0
        motors = reply[8:12] if armed else (0.0, 0.0, 0.0, 0.0)

        # Motor model: first-order speed, thrust ∝ speed², rotor reaction.
        yaw_nm = 0.0
        for i in range(4):
            c = min(max(motors[i], 0.0), 1.0)
            d_speed = (c - speed[i]) * alpha
            speed[i] += d_speed
            thrust = MAX_THRUST_N * speed[i] ** 2
            fdm["external_reactions/rotor%d/magnitude" % i] = thrust * N_TO_LBF
            yaw_nm += YAW_SIGN[i] * YAW_MOMENT_PER_THRUST_M * thrust
            yaw_nm += YAW_SIGN[i] * ROTOR_MOMENTUM_NMS * d_speed / dt
        couple = -yaw_nm / (2.0 * YAW_COUPLE_D_M)
        fdm["external_reactions/yaw_right/magnitude"] = couple * N_TO_LBF
        fdm["external_reactions/yaw_left/magnitude"] = couple * N_TO_LBF
        v_body = rotate_inv(q, v_ned)
        for c, v in zip("xyz", v_body):
            fdm["external_reactions/drag_%s/magnitude" % c] = -DRAG_NS_PER_M * v * N_TO_LBF
        fdm.run()

    print("JSBSim: simulated %.1f s" % a.duration)


if __name__ == "__main__":
    main()
