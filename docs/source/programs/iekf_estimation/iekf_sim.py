"""
Simulation, experiment and plotting helpers for ``iekf.ipynb``.

The filter itself (``iekf``) and the SO(3) maps live in ``iekf.py``.
This module holds what the notebook runs with them:

* setup: ``reference_directions``, ``filter_setup``
* the filters: ``euler_filter``, ``iekf_filter``, one cycle of each ``euler_step``, ``iekf_step``,
  and their attitude errors ``euler_error``, ``iekf_error``
* the flight: ``fly`` (truth-fed cascade-PID figure-8, four filters on the same samples)
* experiments: ``replay``, ``monte_carlo``, ``gravity_only``

Histories are kept with the ``c4dynamics`` state mechanism: the plant, the
sensors and the filters ``store()`` / ``storeparams()`` during a run, and
everything after the run reads them back with ``data()``.
* results: ``convergence_time``, ``convergence_table``, ``mc_table``
* figures: ``plot_iekf_cycle``, ``plot_convergence``, ``plot_monte_carlo``,
  ``plot_tracking``, ``plot_bias``, ``plot_nees``
* checks (notebook appendix): ``check_so3_maps``, ``check_reference_directions``,
  ``check_truth_model``, ``check_replay``
"""
from types import SimpleNamespace

import numpy as np
import matplotlib.pyplot as plt
from scipy.integrate import solve_ivp

import c4dynamics as c4d
from c4dynamics.rotmat import dcm321, dcm321euler
from c4dynamics.controllers.quad_pid import (dynamics, ground_contact, InitializeControllers,
                                             position_reference, velocity_reference)
from c4dynamics.sensors.navigation import imu, magnetometer, gps
from c4dynamics.utils.use_cases.quad_ekf import ekf_quad, STATE_NAMES

from iekf import iekf, expSO3, logSO3


EULER_COLOR, IEKF_COLOR = '#e8720c', '#1f6feb'
GATE_ACC, GATE_MAG = 5.99, 7.81       # the same chi-square thresholds as ekf_quad (95%)
RUN_NAMES = ('Euler EKF, gates off', 'IEKF, gates off', 'Euler EKF, gates on', 'IEKF, gates on')


# =============================================================================
# Attitude helpers
# =============================================================================
def geodesic_deg(WB_true, WB_est):
    '''Angle of the rotation between two attitudes [deg].'''
    return np.rad2deg(np.linalg.norm(logSO3(WB_true.T @ WB_est)))


def P0block(sigAttDeg, sigBiasDegS):
    '''Block-diagonal IEKF P0: attitude [deg] and bias [deg/s] standard deviations.'''
    P0 = np.zeros((6, 6))
    P0[0:3, 0:3] = np.deg2rad(sigAttDeg)**2 * np.eye(3)
    P0[3:6, 3:6] = np.deg2rad(sigBiasDegS)**2 * np.eye(3)
    return P0


# =============================================================================
# Setup
# =============================================================================
def _ideal_directions(ekf_cfg, g, phi, theta, psi):
    '''Noise-free accelerometer and magnetometer directions at rest, at the given Euler angles.'''
    rb = c4d.rigidbody(phi=phi, theta=theta, psi=psi)
    imu_ideal = imu(isideal=True, g=g, frame='ENU')
    imu_ideal.measure(rb, t=0.0)
    acc = np.array(imu_ideal.measure(rb, t=0.01)[:3])          # zero v-dot: specific force at rest
    mag_ideal = magnetometer(isideal=True, inclination=ekf_cfg['mag_inclination'],
                             declination=ekf_cfg['mag_declination'], frame='ENU')
    mag = np.array(mag_ideal.measure(np.array([0, 0, 0, 0, 0, 0, phi, theta, psi, 0, 0, 0])))
    return dcm321(phi, theta, psi).T, acc / np.linalg.norm(acc), mag / np.linalg.norm(mag)


def reference_directions(ekf_cfg, g):
    '''World-frame unit directions of gravity and of the magnetic field, from the sensor models.

    At zero attitude the body and world frames coincide,
    so the noise-free measured directions are the reference vectors.
    '''
    _, gRef, mRef = _ideal_directions(ekf_cfg, g, 0.0, 0.0, 0.0)
    return gRef, mRef


def _make_sensors(ekf_cfg, g, gyro_bias):
    return SimpleNamespace(
        imu=imu(gyro_std=ekf_cfg['gyro_std'], acc_std=ekf_cfg['acc_std'],
                gyro_bias=gyro_bias, g=g, frame='ENU'),
        mag=magnetometer(noise_std=ekf_cfg['mag_std'], inclination=ekf_cfg['mag_inclination'],
                         declination=ekf_cfg['mag_declination'], frame='ENU'),
        gps=gps(noise_std=ekf_cfg['gps_std']))


def filter_setup(ekf_cfg, gyro_bias, g, sigma_sf=1.0, sigma_b0=1.0, sigma_bias=1e-3):
    '''The sensor and filter settings both filters share, in one object.

    The vehicle model and the time step the Euler-angle EKF also needs
    are added by ``fly`` from the flight configuration.

    Parameters
    ----------
    ekf_cfg : dict
        ``default_ekf_config()``: sensor noise, rates and the Euler-angle EKF tuning.
    gyro_bias : array (3,)
        True gyro bias injected by the simulated IMU [rad/s].
    g : float
        Gravity [m/s^2].
    sigma_sf : float
        Unmodeled acceleration covered by the IEKF accelerometer noise [m/s^2].
    sigma_b0 : float
        Initial IEKF bias standard deviation [deg/s].
    sigma_bias : float
        IEKF bias random-walk standard deviation [rad/s^2].
    '''
    gRef, mRef = reference_directions(ekf_cfg, g)
    s = SimpleNamespace(
        ekf_cfg=ekf_cfg, g=g,
        gyro_bias=np.asarray(gyro_bias, dtype=float),
        gRef=gRef, mRef=mRef,
        sigma_sf=sigma_sf / g,                                   # in unit-vector units
        sigma_b0=sigma_b0, sigma_bias=sigma_bias,
        mag_decim=ekf_cfg['mag_rate'], gps_decim=ekf_cfg['gps_rate'],
        mag_mref=_make_sensors(ekf_cfg, g, gyro_bias).mag.mref)
    s.Racc = ((ekf_cfg['acc_std'] / g)**2 + s.sigma_sf**2) * np.eye(3)   # unit-vector units
    s.Rmag = ekf_cfg['R_mag']                                            # normalized field
    return s


def euler_filter(setup, WB0, x_true0, sig0_deg, gates):
    '''The Euler-angle EKF (``ekf_quad``): the true state ``x_true0`` except the attitude, which is ``WB0``.

    ``gates=False`` sets its four innovation-gate thresholds to infinity.
    '''
    cfg = setup.ekf_cfg
    x0 = np.array(x_true0, dtype=float).copy()
    x0[6:9] = np.deg2rad(dcm321euler(WB0.T))                  # only the attitude is wrong
    P0 = cfg['P0'].copy()
    P0[6:9, 6:9] = np.deg2rad(max(sig0_deg, 2.0))**2 * np.eye(3)
    e = ekf_quad({n: float(v) for n, v in zip(STATE_NAMES, x0)}, P0, cfg['Q'],
                 cfg['R_gps'], cfg['R_gyro'], cfg['R_mag'], cfg['R_acc'],
                 setup.quad, dt_ref=setup.dt, mag_mref=setup.mag_mref)
    if not gates:
        e._GATE_ACC = e._GATE_MAG = e._GATE_GYRO = e._GATE_GPS = np.inf
    return e


def iekf_filter(setup, WB0, sig0_deg):
    '''The IEKF from attitude ``WB0`` and zero bias (the gates are passed to each ``update``).'''
    return iekf(WB0=WB0, b0=np.zeros(3), P0=P0block(max(sig0_deg, 2.0), setup.sigma_b0),
                sigmaGyro=setup.ekf_cfg['gyro_std'], sigmaBias=setup.sigma_bias)


def euler_step(e, dt, rs_prev, gyro, acc, mag, z_gps):
    '''One cycle of the Euler-angle EKF: predict with the rotor speeds, then gyro, accelerometer
    and, when there is a new sample (not None), magnetometer and GPS updates.'''
    e.predict(dt, rs_prev)
    e.update_gyro(gyro)
    e.update_accelerometer(acc[0:2])
    if mag is not None:
        e.update_magnetometer(mag)
    if z_gps is not None:
        e.update_gps(z_gps)


def iekf_step(f, setup, dt, gyro, acc, mag, gates):
    '''One cycle of the IEKF: predict with the gyro, then accelerometer and, when there is a new
    sample (not None), magnetometer updates; ``gates=True`` gates them as ``ekf_quad`` does.'''
    f.predict(gyro=gyro, dt=dt)
    f.update(y=acc, ref=setup.gRef, Rmeas=setup.Racc, adaptive=True, tol=0.05,
             nominalNorm=setup.g, gate=GATE_ACC if gates else None)
    if mag is not None:
        f.update(y=mag, ref=setup.mRef, Rmeas=setup.Rmag, gate=GATE_MAG if gates else None)


def stored_euler_WB(e):
    '''Stored attitudes (n, 3, 3) of a state with Euler angles phi, theta, psi (the plant or the Euler-angle EKF).'''
    phi, theta, psi = (e.data(v)[1] for v in ('phi', 'theta', 'psi'))
    return np.array([dcm321(a, b, c).T for a, b, c in zip(phi, theta, psi)])


def geodesic_hist(WB_true, WB_est):
    '''Geodesic attitude error [deg] at each sample, for (n, 3, 3) attitude histories.'''
    return np.array([geodesic_deg(a, b) for a, b in zip(WB_true, WB_est)])


def euler_error(e, WB_true):
    '''Attitude error [deg] of the stored estimates of an Euler-angle EKF.'''
    return geodesic_hist(WB_true, stored_euler_WB(e))


def iekf_error(f, WB_true):
    '''Attitude error [deg] of the stored estimates of an IEKF.'''
    return geodesic_hist(WB_true, f.stored_WB()[1])


# =============================================================================
# The flight
# =============================================================================
def fly(config, setup, init_err_deg, init_axis, seed=7):
    '''Fly the figure-8 and run four filters on the same sensor samples.

    ``config`` holds the ``quad``, ``controller``, ``trajectory`` and ``sim``
    configurations; ``setup`` is the ``filter_setup`` of the sensors and filters.

    The flight is truth-fed: the cascade PID uses the true state, so the filters
    cannot affect it. At every step the plant advances once, the sensors are
    sampled from the new true state, and the Euler-angle EKF and the IEKF,
    each with gates off and on, run on those samples. All four start
    ``init_err_deg`` away from the true attitude, about ``init_axis`` (body frame).

    Everything is recorded with the ``c4dynamics`` state mechanism, ``store()`` /
    ``storeparams()`` during the run and ``data()`` afterwards:

    * ``run.quad``: the plant (``rigidbody``), its state and the rotor speeds ``w1``..``w4``.
    * ``run.imu``, ``run.mag``, ``run.gps``: the sensors, which store their own samples
      (``ax``..``r``; ``mx``, ``my``, ``mz``; ``x``, ``y``, ``z``), magnetometer and GPS
      only when a sample is taken.
    * ``run.filters[name]``, ``name`` in ``RUN_NAMES``: the four filters; the gates-off
      IEKF also stores its ``nees``.

    ``run.t``, ``run.WB_true`` and ``run.err[name]`` (geodesic attitude error [deg])
    are computed from the stored data after the flight.
    '''
    assert config['quad']['g'] == setup.g, "filter_setup and the vehicle must use the same g"
    traj, dt, tf = config['trajectory'], config['sim']['dt'], config['sim']['tf']
    # the Euler-angle EKF predicts with the vehicle model, at the simulation step
    setup = SimpleNamespace(**vars(setup), config=config, quad=config['quad'], dt=dt)
    t_grid = np.arange(0, tf, dt)
    init_axis = np.asarray(init_axis, dtype=float)

    # the vehicle starts at rest on the ground, at hover thrust
    quad = c4d.rigidbody()
    for key, val in setup.quad.items():
        setattr(quad, key, val)
    quad.T = quad.m * quad.g
    quad.tau_x = quad.tau_y = quad.tau_z = 0.0
    outer_ctrl, mid_ctrl, inner_ctrl, allocator = InitializeControllers(config['controller'], quad)
    Ts_outer, Ts_middle = 1.0 / 50.0, 1.0 / 100.0      # position 50 Hz, attitude 100 Hz, rate 200 Hz

    sensors = _make_sensors(setup.ekf_cfg, setup.g, setup.gyro_bias)
    next_sample = {'mag': 0.0, 'gps': 0.0}

    def measure(t):
        '''Sample and store the sensors at time t; magnetometer and GPS only when a sample is due.'''
        axm, aym, azm, pm, qm, rm = sensors.imu.measure(quad, t=t, store=True)
        mag = z_gps = None
        if t >= next_sample['mag'] - dt / 2:
            mag = np.asarray(sensors.mag.measure(quad.X, t=t, store=True))
            next_sample['mag'] += setup.mag_decim * dt
        if t >= next_sample['gps'] - dt / 2:
            z_gps = np.asarray(sensors.gps.measure(np.asarray(quad.X), t=t, store=True))
            next_sample['gps'] += setup.gps_decim * dt
        return np.array([pm, qm, rm]), np.array([axm, aym, azm]), mag, z_gps

    def store(t, rotor_speeds):
        '''Store the plant, its rotor speeds, the four filters, and the gates-off IEKF NEES.'''
        quad.store(t)
        quad.w1, quad.w2, quad.w3, quad.w4 = rotor_speeds
        quad.storeparams(['w1', 'w2', 'w3', 'w4'], t)
        euler_off.store(t)
        euler_on.store(t)
        iekf_off.store(t)
        iekf_on.store(t)
        # NEES on the TRUE error state (section 5.1): X itself is reset to zero after every update.
        f = iekf_off
        WB_true = dcm321(quad.phi, quad.theta, quad.psi).T
        xerr = np.concatenate([logSO3(f.WB.T @ WB_true), setup.gyro_bias - f.b])
        try:
            f.nees = float(xerr @ np.linalg.solve(f.P, xerr))
        except np.linalg.LinAlgError:
            f.nees = np.nan
        f.storeparams('nees', t)

    # --- t = 0: initial truth and first sensor sample ---
    np.random.seed(seed)
    rotor_speeds = np.full(4, np.sqrt(quad.T / (4 * quad.kT)))    # hover
    gyro, acc, mag, z_gps = measure(t_grid[0])
    WB_true = dcm321(quad.phi, quad.theta, quad.psi).T

    # --- all four filters start from the same wrong attitude ---
    WB0 = WB_true @ expSO3(np.deg2rad(init_err_deg) * init_axis)
    euler_off = euler_filter(setup, WB0, quad.X, init_err_deg, gates=False)
    euler_on = euler_filter(setup, WB0, quad.X, init_err_deg, gates=True)
    iekf_off = iekf_filter(setup, WB0, init_err_deg)
    iekf_on = iekf_filter(setup, WB0, init_err_deg)
    store(t_grid[0], rotor_speeds)

    psi_d = phi_d = theta_d = 0.0
    p_d = q_d = r_d = 0.0
    outer_time = middle_time = 0.0
    plant_steps = 0
    t_prev = t_grid[0]

    for t in t_grid[1:]:
        # 1. control at t_prev from the true state, then advance the plant once to t
        rs_prev = rotor_speeds      # as stored at t_prev; the Euler EKF predicts with it
        xd, yd, zd = position_reference(t_prev, traj['A'], traj['B'], traj['omega'], traj['z_ref'], t_sim=tf)
        vxd_ff, vyd_ff = velocity_reference(t_prev, traj['A'], traj['B'], traj['omega'], t_sim=tf)
        if ground_contact(quad.z, zd):
            print(f"Quadcopter hit the ground at t={t_prev:.3f} s; stopping.")
            break

        outer_time += dt
        if outer_time >= Ts_outer:
            quad.T, phi_d, theta_d, psi_d = outer_ctrl.compute(xd, yd, zd, vxd_ff, vyd_ff, psi_d, quad, Ts_outer)
            outer_time = 0.0
        middle_time += dt
        if middle_time >= Ts_middle:
            p_d, q_d, r_d = mid_ctrl.compute(phi_d, theta_d, psi_d, quad, Ts_middle)
            middle_time = 0.0
        quad.tau_x, quad.tau_y, quad.tau_z = inner_ctrl.compute(p_d, q_d, r_d, quad, dt)
        rotor_speeds = np.array(allocator.allocate(quad.T, quad.tau_x, quad.tau_y, quad.tau_z))

        sol = solve_ivp(dynamics, [t_prev, t_prev + dt], quad.X, args=(quad, rotor_speeds))
        quad.X = sol.y[:, -1]
        plant_steps += 1

        # 2. sensors sampled from the new true state
        gyro, acc, mag, z_gps = measure(t)

        # 3. all four filters, on the same samples
        euler_step(euler_off, t - t_prev, rs_prev, gyro, acc, mag, z_gps)
        euler_step(euler_on, t - t_prev, rs_prev, gyro, acc, mag, z_gps)
        iekf_step(iekf_off, setup, t - t_prev, gyro, acc, mag, gates=False)
        iekf_step(iekf_on, setup, t - t_prev, gyro, acc, mag, gates=True)

        # 4. store
        store(t, rotor_speeds)
        t_prev = t

    run = SimpleNamespace(
        setup=setup, init_err_deg=init_err_deg, init_axis=init_axis, WB0=WB0,
        quad=quad, imu=sensors.imu, mag=sensors.mag, gps=sensors.gps,
        filters={'Euler EKF, gates off': euler_off, 'IEKF, gates off': iekf_off,
                 'Euler EKF, gates on': euler_on, 'IEKF, gates on': iekf_on},
        plant_steps=plant_steps)
    # derived from the stored data
    run.t = quad.data('t')
    run.WB_true = stored_euler_WB(quad)
    run.err = {'Euler EKF, gates off': euler_error(euler_off, run.WB_true),
               'IEKF, gates off': iekf_error(iekf_off, run.WB_true),
               'Euler EKF, gates on': euler_error(euler_on, run.WB_true),
               'IEKF, gates on': iekf_error(iekf_on, run.WB_true)}

    assert plant_steps == len(run.t) - 1, "the plant must advance exactly once per step"
    print(f"Flown and estimated in one pass: {plant_steps} plant steps at {1/dt:.0f} Hz, "
          f"{len(run.mag.data('t'))} magnetometer and {len(run.gps.data('t'))} GPS samples.")
    return run


# =============================================================================
# Experiments on the stored flight
# =============================================================================
def stored_samples(run):
    '''The stored sensor samples and rotor speeds of ``run``, indexed for replay.

    Returns the gyro and accelerometer samples (n, 3), the rotor speeds (n, 4),
    and the magnetometer and GPS samples as ``{t: sample}`` (present only at sample times).
    '''
    gyro = np.column_stack([run.imu.data(v)[1] for v in ('p', 'q', 'r')])
    acc = np.column_stack([run.imu.data(v)[1] for v in ('ax', 'ay', 'az')])
    w = np.column_stack([run.quad.data(v)[1] for v in ('w1', 'w2', 'w3', 'w4')])
    mag = {t: x for t, *x in run.mag.data()}
    gps = {t: x for t, *x in run.gps.data()}
    return gyro, acc, w, mag, gps


def replay(run, axis, err_deg, gates, T=10.0):
    '''Re-run the Euler-angle EKF and the IEKF on the stored samples of ``run``, from a new initial error.

    Both filters store their estimates as they go; returns their attitude errors [deg]
    over the first ``T`` seconds, ``(euler_err, iekf_err)``.
    '''
    s, t = run.setup, run.t
    n = int(np.searchsorted(t, T, side='right'))
    gyro, acc, w, mag, gps = stored_samples(run)
    WB0 = run.WB_true[0] @ expSO3(np.deg2rad(err_deg) * np.asarray(axis, dtype=float))
    e = euler_filter(s, WB0, run.quad.data()[0, 1:], err_deg, gates)
    f = iekf_filter(s, WB0, err_deg)
    e.store(t[0])
    f.store(t[0])
    for k in range(1, n):
        dt = t[k] - t[k-1]
        z_mag = np.array(mag[t[k]]) if t[k] in mag else None
        z_gps = np.array(gps[t[k]]) if t[k] in gps else None
        euler_step(e, dt, w[k-1], gyro[k], acc[k], z_mag, z_gps)
        iekf_step(f, s, dt, gyro[k], acc[k], z_mag, gates)
        e.store(t[k])
        f.store(t[k])
    return euler_error(e, run.WB_true), iekf_error(f, run.WB_true)


def convergence_time(err, t_axis, thresh=5.0):
    '''Time after which err stays below thresh for the rest of the window; None if never.'''
    above = np.where(err >= thresh)[0]
    if len(above) == 0:
        return 0.0
    if above[-1] == len(err) - 1:
        return None
    return t_axis[above[-1] + 1] - t_axis[0]


def monte_carlo(run, sweeps, n_random_axes=5, seed=3, T=10.0):
    '''Replay ``run`` over initial-error magnitudes and axes.

    ``sweeps`` is a sequence of ``(gates, angles_deg)``. The axes are body x, y, z
    and ``n_random_axes`` random unit directions. Returns
    ``{(gates, err_deg): {'tE', 'tI', 'fE', 'fI', 'pitch0'}}``: per-axis convergence
    times, errors after ``T`` and initial Euler pitch of each filter.
    '''
    rng = np.random.default_rng(seed)
    axes = [np.array(v, float) for v in ([1, 0, 0], [0, 1, 0], [0, 0, 1])]
    axes += [v / np.linalg.norm(v) for v in rng.normal(size=(n_random_axes, 3))]
    mc = {}
    for gates, angles in sweeps:
        for err_deg in angles:
            res = {'tE': [], 'tI': [], 'fE': [], 'fI': [], 'pitch0': []}
            for ax_ in axes:
                eE, eI = replay(run, ax_, err_deg, gates, T)
                tt = run.t[:len(eE)]
                res['tE'].append(convergence_time(eE, tt)); res['tI'].append(convergence_time(eI, tt))
                res['fE'].append(eE[-1]);                  res['fI'].append(eI[-1])
                WB0 = run.WB_true[0] @ expSO3(np.deg2rad(err_deg) * ax_)
                res['pitch0'].append(dcm321euler(WB0.T)[1])
            mc[(gates, err_deg)] = res
    return mc


def gravity_only(run, seed=11):
    '''Gates-off IEKF replayed with a gravity-only accelerometer (no vehicle acceleration).

    The accelerometer reads WB_true^T g_ref g plus the same sensor noise;
    gyro and magnetometer samples are the stored ones. The filter stores its
    estimates; returns its attitude-error history [deg].
    '''
    s, t, WB_true = run.setup, run.t, run.WB_true
    gyro, _, _, mag, _ = stored_samples(run)
    rng = np.random.default_rng(seed)
    f = iekf_filter(s, run.WB0, run.init_err_deg)
    f.store(t[0])
    for k in range(1, len(t)):
        acc = WB_true[k].T @ s.gRef * s.g + rng.normal(0, s.ekf_cfg['acc_std'], 3)
        z_mag = np.array(mag[t[k]]) if t[k] in mag else None
        iekf_step(f, s, t[k] - t[k-1], gyro[k], acc, z_mag, gates=False)
        f.store(t[k])
    return iekf_error(f, WB_true)


# =============================================================================
# Tables
# =============================================================================
def convergence_table(run, T=10.0):
    '''Convergence time below 5 deg, and the error at 1 s and at T, for the four filters.'''
    t = run.t
    win = t <= T
    k1, kT = np.argmin(np.abs(t - 1.0)), np.argmin(np.abs(t - T))
    print(f"{'estimator':<22}{'converged < 5 deg':>19}{'error at 1 s':>14}{f'error at {T:.0f} s':>15}")
    for name, err in run.err.items():
        tc = convergence_time(err[win], t[win])
        print(f"{name:<22}{'never' if tc is None else f'{tc:.2f} s':>19}"
              f"{err[k1]:>11.1f} deg{err[kT]:>12.1f} deg")


def mc_stats(r, key_t, key_f, pitch_max=75.0, fail_deg=45.0):
    '''(converged, failed, counted, median convergence time, max final error) over the counted runs.

    Runs whose initial Euler pitch exceeds ``pitch_max`` in magnitude are not counted.
    A run fails if its final error is above ``fail_deg``.
    '''
    ok = [i for i, p in enumerate(r['pitch0']) if abs(p) <= pitch_max]
    conv = [r[key_t][i] for i in ok if r[key_t][i] is not None]
    n_fail = sum(r[key_f][i] > fail_deg for i in ok)
    med_t = np.median(conv) if conv else np.nan
    return len(conv), n_fail, len(ok), med_t, np.max([r[key_f][i] for i in ok])


def mc_table(mc, pitch_max=75.0, fail_deg=45.0):
    '''Print the Monte Carlo statistics of both filters, one row per (gates, initial error).'''
    fmt_t = lambda m: f"{m:>8.2f}s" if np.isfinite(m) else f"{'—':>9}"
    print(f"\n{'':12}|{'Euler EKF':^37}|{'IEKF':^37}|")
    print(f"{'gates err0':<12}|{'conv<5°':>9}{'fail':>7}{'median t':>10}{'max err 10s':>12} |"
          f"{'conv<5°':>9}{'fail':>7}{'median t':>10}{'max err 10s':>12} | excluded (pitch0)")
    for (gates, err_deg), r in mc.items():
        nE, fE, nOk, mE, xE = mc_stats(r, 'tE', 'fE', pitch_max, fail_deg)
        nI, fI, _, mI, xI = mc_stats(r, 'tI', 'fI', pitch_max, fail_deg)
        excl = [f"{p:.0f}°" for p in r['pitch0'] if abs(p) > pitch_max]
        print(f"{'on ' if gates else 'off':<6}{err_deg:>4}° |{nE:>7}/{nOk}{fE:>5}/{nOk} {fmt_t(mE)}{xE:>11.1f}° |"
              f"{nI:>7}/{nOk}{fI:>5}/{nOk} {fmt_t(mI)}{xI:>11.1f}° | {len(excl)} ({', '.join(excl) or '-'})")


# =============================================================================
# Figures
# =============================================================================
def plot_iekf_cycle():
    '''Figure 1: one IEKF cycle, nominal state (left) and error state (right).'''
    fig, ax = plt.subplots(figsize=(10, 6.2), dpi=130)
    ax.axis('off'); ax.set_xlim(0, 1); ax.set_ylim(0, 1)

    def box(x, y, w, h, title, body, fc):
        ax.add_patch(plt.Rectangle((x - w/2, y - h/2), w, h, fc=fc, ec='0.25', lw=1.1, zorder=2))
        ax.text(x, y + h/2 - 0.035, title, ha='center', va='top', fontsize=9.5, fontweight='bold', zorder=3)
        ax.text(x, y - 0.02, body, ha='center', va='center', fontsize=8.6, zorder=3)

    def arrow(x0, y0, x1, y1, label=None, dx=0.0, dy=0.0):
        ax.annotate('', xy=(x1, y1), xytext=(x0, y0),
                    arrowprops=dict(arrowstyle='->', color='0.3', lw=1.2), zorder=1)
        if label:
            ax.text((x0 + x1)/2 + dx, (y0 + y1)/2 + dy, label, fontsize=8, color='0.3', ha='center')

    nom, err = '#e7f0fd', '#fdf1e3'
    ax.text(0.25, 0.97, 'nominal state  (WB, b)', ha='center', fontsize=10.5, color=IEKF_COLOR, fontweight='bold')
    ax.text(0.75, 0.97, 'error state  X = [dth; db]  and  P', ha='center', fontsize=10.5, color='#c0620a', fontweight='bold')

    box(0.25, 0.80, 0.42, 0.15, 'Predict (gyro = input)',
        r'$\hat\omega = \omega_{meas} - \hat b$' '\n'
        r'$\hat{[W\!B]} \leftarrow \hat{[W\!B]} \cdot \exp(\hat\omega \cdot \Delta t)$,  $\hat b \leftarrow \hat b$', nom)
    box(0.75, 0.80, 0.42, 0.15, 'Predict',
        r'$F = [[\exp(-\hat\omega \cdot \Delta t),\ -I \cdot \Delta t],\ [0,\ I]]$  (no $\hat{[W\!B]}$)' '\n'
        r'$P \leftarrow F \cdot P \cdot F^T + Q$,   X stays 0', err)
    box(0.25, 0.52, 0.42, 0.17, 'Predicted measurement',
        r'$y = y_{raw}/\|y_{raw}\|$  (accel, mag)' '\n'
        r'$\hat y = \hat{[BW]} \cdot r$' '\n' r'$R_{meas}$ inflated if $\|y_{raw}\| \neq n_0$', nom)
    box(0.75, 0.52, 0.42, 0.17, 'Update',
        r'$H = [\,[\hat y]_\times\ \ 0\,]$,  $K = P \cdot H^T \cdot (H \cdot P \cdot H^T+R_{meas})^{-1}$' '\n'
        r'X = $K \cdot (y-\hat y)$  (optional NIS gate)' '\n' r'$P \leftarrow$ Joseph form', err)
    box(0.25, 0.21, 0.42, 0.15, 'Inject',
        r'$\hat{[W\!B]} \leftarrow \hat{[W\!B]} \cdot \exp(\delta\theta)$' '\n' r'$\hat b \leftarrow \hat b + \delta b$', nom)
    box(0.75, 0.21, 0.42, 0.15, 'Reset',
        r'X $\leftarrow$ 0' '\n' r'P keeps the information', err)

    arrow(0.25, 0.725, 0.25, 0.605)
    arrow(0.46, 0.80, 0.54, 0.80, r'$\hat\omega$', dy=0.02)
    arrow(0.46, 0.52, 0.54, 0.52, r'$\hat y,\ y$', dy=0.02)
    arrow(0.75, 0.725, 0.75, 0.605, 'P')
    arrow(0.54, 0.47, 0.46, 0.26, r'$\delta\theta,\ \delta b$', dx=0.03)
    arrow(0.75, 0.435, 0.75, 0.285)
    ax.annotate('', xy=(0.03, 0.80), xytext=(0.03, 0.21),
                arrowprops=dict(arrowstyle='->', color='0.55', lw=1.0, ls='--'))
    ax.plot([0.03, 0.04], [0.21, 0.21], color='0.55', lw=1.0, ls='--')
    ax.plot([0.03, 0.04], [0.80, 0.80], color='0.55', lw=1.0, ls='--')
    ax.text(0.015, 0.50, 'next sample', rotation=90, fontsize=8, color='0.45', va='center')
    ax.set_title('Figure 1. One IEKF cycle: nominal state (left) and error state (right)', fontsize=11)
    plt.tight_layout(); plt.show()


def plot_convergence(run, T=10.0):
    '''Figure 2: attitude error of the four filters over the first T seconds, gates off and on.'''
    t = run.t
    win = t <= T
    fig, axs = plt.subplots(1, 2, figsize=(12, 4.5), dpi=130, sharey=True)
    for ax, gating in zip(axs, ('off', 'on')):
        ax.semilogy(t[win], np.maximum(run.err[f'Euler EKF, gates {gating}'][win], 1e-2),
                    color=EULER_COLOR, lw=1.3, label='Euler EKF')
        ax.semilogy(t[win], np.maximum(run.err[f'IEKF, gates {gating}'][win], 1e-2),
                    color=IEKF_COLOR, lw=1.3, label='IEKF')
        ax.axhline(5, color='0.6', ls='--', lw=1)
        ax.set_xlabel('time [s]')
        ax.set_title(f'innovation gates {gating.upper()}')
    axs[0].set_ylabel('geodesic attitude error [deg] (log)')
    axs[0].legend(loc='lower left')
    fig.suptitle(f'Figure 2. Convergence from a {run.init_err_deg:.0f} deg initial attitude error')
    plt.tight_layout(); plt.show()


def plot_monte_carlo(mc, pitch_max=75.0, fail_deg=45.0):
    '''Figure 3: gates off, success rate, failure rate and median convergence time vs initial error.'''
    angles = [a for (g, a) in mc if not g]
    x = np.arange(len(angles)); w = 0.38
    fig, (a1, a2, a3) = plt.subplots(1, 3, figsize=(14, 4.2), dpi=130)
    for off, kt, kf, col, lab in ((-w/2, 'tE', 'fE', EULER_COLOR, 'Euler EKF'), (w/2, 'tI', 'fI', IEKF_COLOR, 'IEKF')):
        s = [mc_stats(mc[(False, a)], kt, kf, pitch_max, fail_deg) for a in angles]
        a1.bar(x + off, [100 * n / nok for n, _, nok, _, _ in s], w, color=col, label=lab)
        a2.bar(x + off, [100 * nf / nok for _, nf, nok, _, _ in s], w, color=col, label=lab)
        a3.bar(x + off, [np.nan_to_num(m) for _, _, _, m, _ in s], w, color=col, label=lab)
    for a_ in (a1, a2, a3):
        a_.set_xticks(x); a_.set_xticklabels([f'{a}°' for a in angles]); a_.set_xlabel('initial attitude error')
    a1.set_ylabel('converged below 5° [%]'); a1.set_ylim(0, 105); a1.legend()
    a2.set_ylabel(f'failed: error > {fail_deg:.0f}° after 10 s [%]'); a2.set_ylim(0, 105)
    a3.set_ylabel('median convergence time [s]\n(converged runs only)')
    fig.suptitle(f'Figure 3. Monte Carlo, gates off, 10 s window (runs with |initial Euler pitch| > {pitch_max:.0f}° excluded)')
    plt.tight_layout(); plt.show()


def plot_tracking(run, err_go, t_cruise=8.0):
    '''Figure 4: gates-off attitude error during the cruise, with the gravity-only IEKF replay.'''
    t = run.t
    cruise = t >= t_cruise
    eE, eI = run.err['Euler EKF, gates off'], run.err['IEKF, gates off']
    rms = lambda e: np.sqrt(np.mean(e[cruise]**2))
    fig, ax = plt.subplots(figsize=(8.5, 4.2), dpi=130)
    ax.plot(t[cruise], eE[cruise], color=EULER_COLOR, lw=1.1, label=f'Euler EKF (RMS {rms(eE):.2f} deg)')
    ax.plot(t[cruise], eI[cruise], color=IEKF_COLOR, lw=1.1, label=f'IEKF (RMS {rms(eI):.2f} deg)')
    ax.plot(t[cruise], err_go[cruise], color='0.45', lw=1.0, ls='--',
            label=f'IEKF, gravity-only accelerometer (RMS {rms(err_go):.2f} deg)')
    ax.set_xlabel('time [s]'); ax.set_ylabel('geodesic attitude error [deg]')
    ax.set_title('Figure 4. Tracking during the figure-8 cruise, after convergence')
    ax.legend(fontsize=9); plt.tight_layout(); plt.show()
    print(f"Cruise RMS attitude error — Euler EKF: {rms(eE):.3f} deg   IEKF: {rms(eI):.3f} deg   "
          f"IEKF with gravity-only accelerometer: {rms(err_go):.3f} deg")


def plot_bias(run, t_cruise=8.0):
    '''Figure 5: IEKF gyro-bias estimate against the true bias.'''
    f, b_true = run.filters['IEKF, gates off'], run.setup.gyro_bias
    t = f.data('bias_x')[0]
    b = np.array([f.data(v)[1] for v in ('bias_x', 'bias_y', 'bias_z')])
    fig, ax = plt.subplots(figsize=(8.5, 4.5), dpi=130)
    for i, (lab, col) in enumerate(zip(['b_x', 'b_y', 'b_z'], [IEKF_COLOR, EULER_COLOR, '#2e8b57'])):
        ax.plot(t, np.rad2deg(b[i]), color=col, lw=1.3, label=lab)
        ax.axhline(np.rad2deg(b_true[i]), color=col, ls='--', lw=1)
    ax.set_xlabel('time [s]'); ax.set_ylabel('gyro bias [deg/s]')
    ax.set_title('Figure 5. IEKF gyro-bias estimate (solid) and true bias (dashed)')
    ax.legend(); plt.tight_layout(); plt.show()

    bias_err = np.rad2deg(np.abs(b - b_true[:, None]))
    last5 = t >= t[-1] - 5
    print("true bias [deg/s]:               ", np.round(np.rad2deg(b_true), 3))
    print("estimate, mean of last 5 s:      ", np.round(np.rad2deg(b[:, last5].mean(axis=1)), 3))
    print(f"max |error| during the cruise:    {bias_err[:, t >= t_cruise].max():.3f} deg/s")


def plot_nees(run, t_cruise=8.0):
    '''Figure 6: NEES of the gates-off IEKF over the full flight.'''
    t, nees = run.filters['IEKF, gates off'].data('nees')
    fig, ax = plt.subplots(figsize=(8.5, 4.0), dpi=130)
    ax.semilogy(t, nees, color=IEKF_COLOR, lw=0.9)
    ax.axhline(6, color='0.4', ls='--', lw=1.2, label='ideal (n=6)')
    ax.set_xlabel('time [s]'); ax.set_ylabel('NEES (log)')
    ax.set_title('Figure 6. IEKF NEES over the full flight')
    ax.legend(); plt.tight_layout(); plt.show()
    print(f"Mean NEES during the first 2 s: {np.nanmean(nees[t <= 2.0]):.2f};  "
          f"during the cruise (t >= {t_cruise:.0f} s): {np.nanmean(nees[t >= t_cruise]):.2f}  (ideal ~ 6)")


# =============================================================================
# Checks (notebook appendix)
# =============================================================================
def check_so3_maps():
    '''exp(log(R)) == R for a generic rotation.'''
    R_test = expSO3(np.array([0.3, -0.5, 0.2]))
    print(f"exp(log(R)) round-trip error: {np.linalg.norm(expSO3(logSO3(R_test)) - R_test):.2e}  (should be ~1e-16)")


def check_reference_directions(setup):
    '''Compare WB^T r with the noise-free sensor directions at four non-zero attitudes.'''
    max_err = 0.0
    for phi, theta, psi in np.deg2rad([(30, 0, 0), (0, 25, 0), (0, 0, 40), (20, -15, 50)]):
        WB_, acc_, mag_ = _ideal_directions(setup.ekf_cfg, setup.g, phi, theta, psi)
        max_err = max(max_err, np.linalg.norm(WB_.T @ setup.gRef - acc_), np.linalg.norm(WB_.T @ setup.mRef - mag_))
    print("gRef =", np.round(setup.gRef, 4), "   mRef =", np.round(setup.mRef, 4))
    print(f"max |WB^T r - measured| over the test attitudes: {max_err:.1e}")


def check_truth_model(run):
    '''Largest roll and pitch of the flight, and the plant's WB against SO(3) integration of its body rates.'''
    q = run.quad
    max_roll = np.rad2deg(np.abs(q.data('phi')[1]).max())
    max_pitch = np.rad2deg(np.abs(q.data('theta')[1]).max())
    # integrate WB_dot = WB [w]x from the stored true body rates (trapezoidal rate over each step)
    w = np.column_stack([q.data(v)[1] for v in ('p', 'q', 'r')])
    WB_int, dev = run.WB_true[0].copy(), 0.0
    for k in range(1, len(w)):
        WB_int = WB_int @ expSO3(0.5 * (w[k-1] + w[k]) * run.setup.dt)
        dev = max(dev, geodesic_deg(run.WB_true[k], WB_int))
    print(f"max |roll| = {max_roll:.2f} deg,  max |pitch| = {max_pitch:.2f} deg")
    print(f"max angle between the plant's WB (from its Euler angles) and WB integrated on SO(3): "
          f"{dev:.4f} deg")


def check_replay(run, T=2.0):
    '''The replay of the stored samples must reproduce the main loop (gates off).'''
    eE, eI = replay(run, run.init_axis, run.init_err_deg, False, T)
    assert np.allclose(eE, run.err['Euler EKF, gates off'][:len(eE)])
    assert np.allclose(eI, run.err['IEKF, gates off'][:len(eI)])
    print(f"replay reproduces the main loop over the first {T:.0f} s: OK")
