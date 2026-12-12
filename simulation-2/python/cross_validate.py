"""Independent NumPy/SciPy replay of dynamics, 15-state sensor fusion and flight modes.

Uses exported initial state and primitive Gaussian noise, not MATLAB commands
or state histories as inputs. Exits nonzero if any numerical comparison fails.
"""
import argparse
import json
import os
from pathlib import Path
from types import SimpleNamespace
# Small 3..15 dimensional solves: avoid BLAS thread oversubscription.
os.environ['OPENBLAS_NUM_THREADS'] = '1'
os.environ['MKL_NUM_THREADS'] = '1'
import numpy as np
from scipy.linalg import expm
from mission import capture_metrics, mission_init, mission_step, limit_command


def rotation(q):
    q = q / np.linalg.norm(q)
    s, v = q[0], q[1:]
    x, y, z = v
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return (s*s-v@v)*np.eye(3)+2*np.outer(v, v)+2*s*skew


def product(a, b):
    return np.r_[a[0]*b[0]-a[1:]@b[1:], a[0]*b[1:]+b[0]*a[1:]+np.cross(a[1:], b[1:])]


def model(c):
    a = np.zeros((6, 6)); a[:3, 3:] = np.eye(3)
    a[3, 0] = 3*c.n**2; a[3, 4] = 2*c.n
    a[4, 3] = -2*c.n; a[5, 2] = -c.n**2
    m = np.zeros((9, 9)); m[:6, :6] = a; m[3:6, 6:] = np.eye(3)
    e = expm(m*c.dt); f, g = e[:6, :6], e[:6, 6:]
    return a, f, g, c.filterAccelNoise**2*(g@g.T)


def measurement(x, q, kind, c):
    r = rotation(q); p = -r.T@(x[:3]-c.targetPort); d = np.linalg.norm(p)
    rho = max(np.hypot(p[0], p[1]), 1e-10); d2 = max(d*d, 1e-20)
    angle = np.arccos(np.clip(p[1]/max(d, 1e-10), -1, 1))
    if kind == 'camera':
        h = np.array([np.arctan2(p[0], p[1]), np.arctan2(p[2], rho)])
        jac = np.array([[p[1]/rho**2, -p[0]/rho**2, 0],
                        [-p[2]*p[0]/(d2*rho), -p[2]*p[1]/(d2*rho), rho/d2]])
        H = np.hstack((-jac@r.T, np.zeros((2, 3))))
        visible = c.cameraRange[0] <= d <= c.cameraRange[1] and angle < c.cameraFov/2
    else:
        h = np.array([d]); H = np.r_[(x[:3]-c.targetPort)/max(d, 1e-10), np.zeros(3)][None, :]
        visible = c.lidarRange[0] <= d <= c.lidarRange[1] and angle < c.lidarFov/2
    return h, H, visible


def skew(v):
    x, y, z = v
    return np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])


def rotvec(v):
    angle = np.linalg.norm(v)
    return np.r_[1., 0., 0., 0.] if angle < 1e-14 else np.r_[np.cos(angle/2), np.sin(angle/2)*v/angle]


def conj(q):
    return q*np.array([1., -1., -1., -1.])


def qlog(q):
    q = q/np.linalg.norm(q)
    if q[0] < 0: q = -q
    mag = np.linalg.norm(q[1:])
    return 2*q[1:] if mag < 1e-12 else 2*np.arctan2(mag, q[0])*q[1:]/mag


def update(nav, z, kind, c):
    H = np.zeros((len(z), 15))
    if kind == 'gnss':
        H[:, :6] = np.eye(6); residual = z-nav.x
        V = np.diag(np.r_[np.full(3, c.gnssPositionSigma**2), np.full(3, c.gnssVelocitySigma**2)])
        gate = c.gnssGate
    elif kind == 'star':
        residual = qlog(product(conj(nav.q), z)); H = np.zeros((3, 15)); H[:, 6:9] = np.eye(3)
        V = c.starSigma**2*np.eye(3); gate = c.starGate
    else:
        h, Hx, _ = measurement(nav.x, nav.q, kind, c); H[:, :6] = Hx; residual = z-h
        if kind == 'camera':
            residual = np.arctan2(np.sin(residual), np.cos(residual))
            R = rotation(nav.q); pp = -R.T@(nav.x[:3]-c.targetPort)
            H[:, 6:9] = (-Hx[:, :3]@R)@skew(pp)
            V = c.cameraSigma**2*np.eye(2); gate = c.cameraGate
        else:
            V = np.array([[c.lidarSigma**2]]); gate = c.lidarGate
    S = H@nav.P@H.T+V; nis = residual@np.linalg.solve(S, residual); accepted = nis <= gate
    if accepted:
        K = np.linalg.solve(S, H@nav.P).T; d = K@residual
        L = np.eye(15)-K@H; P = L@nav.P@L.T+K@V@K.T
        nav.x = nav.x+d[:6]; nav.q = product(nav.q, rotvec(d[6:9])); nav.q /= np.linalg.norm(nav.q)
        nav.bg = nav.bg+d[9:12]; nav.ba = nav.ba+d[12:15]
        T = np.eye(15); T[6:9, 6:9] = np.eye(3)-0.5*skew(d[6:9])
        nav.P = T@P@T.T; nav.P = (nav.P+nav.P.T)/2
    return accepted, nis


def predict(nav, gyro, accel, u, imu, c, F, G):
    R = rotation(nav.q); w = gyro-nav.bg
    if imu:
        f = accel-nav.ba; a = R@f; acc_sigma = c.accelerometerSigma
        gyro_sigma = np.hypot(c.gyroSigma, c.gyroHoldSigma)
    else:
        a = u; f = R.T@u; acc_sigma = c.imuFallbackAccelSigma; gyro_sigma = c.imuFallbackGyroSigma
    Phi = np.eye(15); Phi[:6, :6] = F
    if imu:
        Phi[:6, 6:9] = -G@R@skew(f); Phi[:6, 12:15] = -G@R
    Phi[6:9, 6:9] = rotation(rotvec(-w*c.dt)); Phi[6:9, 9:12] = -c.dt*np.eye(3)
    Q = np.zeros((15, 15)); Q[:6, :6] = acc_sigma**2*(G@G.T)
    Q[6:9, 6:9] = (gyro_sigma*c.dt)**2*np.eye(3)
    Q[9:12, 9:12] = c.gyroBiasWalk**2*c.dt*np.eye(3)
    Q[12:15, 12:15] = c.accelBiasWalk**2*c.dt*np.eye(3)
    nav.x = F@nav.x+G@a
    nav.q = product(product(rotvec(np.array([0, 0, -c.n*c.dt])), nav.q), rotvec(w*c.dt))
    nav.q /= np.linalg.norm(nav.q); nav.P = Phi@nav.P@Phi.T+Q; nav.P = (nav.P+nav.P.T)/2


def attitude(q, w, disturbance, c, q_est, w_est, held_torque=None):
    wr = rotation(q_est).T@np.array([0, 0, c.n]); rel = w_est-wr
    qe = q_est if q_est[0] >= 0 else -q_est
    alpha = -c.attitudeKp*qe[1:]-c.attitudeKd*rel-np.cross(rel, wr)
    tau = np.clip(c.J@alpha+np.cross(w_est, c.J@w_est), -c.maxTorque, c.maxTorque)

    if held_torque is not None: tau = held_torque.copy()

    def rhs(y):
        qq, ww = y[:4], y[4:]
        relative = ww-rotation(qq).T@np.array([0, 0, c.n])
        return np.r_[0.5*product(qq, np.r_[0, relative]),
                     np.linalg.solve(c.J, tau+disturbance-np.cross(ww, c.J@ww))]

    h = c.dt/c.attitudeSubsteps; y = np.r_[q, w]
    for _ in range(c.attitudeSubsteps):
        k1 = rhs(y); k2 = rhs(y+h*k1/2); k3 = rhs(y+h*k2/2); k4 = rhs(y+h*k3)
        y += h*(k1+2*k2+2*k3+k4)/6; y[:4] /= np.linalg.norm(y[:4])
    return y[:4], y[4:], tau


def replay(c, folder, scenario):
    failure=scenario=='failure'; final_failure=scenario=='final_failure'
    cam_fail=c.finalCameraFailTime if final_failure else c.cameraFailTime
    lidar_fail=c.finalLidarFailTime if final_failure else c.lidarFailTime
    init = np.loadtxt(folder/'initial.csv', delimiter=','); noise = np.loadtxt(folder/'noise.csv', delimiter=',')
    x, q, w = init[:6].copy(), init[12:16].copy(), init[16:19].copy()
    nav = SimpleNamespace(x=init[6:12].copy(), q=init[19:23].copy(), bg=np.zeros(3), ba=np.zeros(3))
    bg, ba = init[23:26].copy(), init[26:29].copy()
    sig0 = np.r_[c.initialEstimateSigma, np.full(3, c.initialAttitudeSigma), np.full(3, c.gyroBiasSigma), np.full(3, c.accelBiasSigma)]
    nav.P = np.diag(sig0**2); A, F, G, _ = model(c)
    m=mission_init(); used=0.; last_cam = last_lidar = last_gnss = last_imu = 0
    held_gyro = rotation(nav.q).T@np.array([0, 0, c.n]); out = []
    for k, ns in enumerate(noise):
        if k and k % 35000 == 0:
            print(f'{scenario}: replay {k}/{len(noise)} samples', flush=True)
        t = k*c.dt
        imu = c.imuEnabled and not (failure and t >= c.imuFailTime)
        gnss = c.gnssEnabled and k % round(c.gnssPeriod/c.dt) == 0 and not (failure and t >= c.gnssFailTime)
        star = c.starEnabled and k % round(c.starPeriod/c.dt) == 0 and not (failure and (t >= c.starFailTime or c.starOutage[0] <= t < c.starOutage[1]))
        ag = ast = False; ng = nst = np.nan; zg = np.full(6, np.nan); zs = np.full(4, np.nan)
        if imu:
            gyro = w+bg+c.gyroSigma*ns[18:21]; held_gyro = gyro.copy(); last_imu = t
        else: gyro = held_gyro.copy()
        if star:
            zs = product(q, rotvec(c.starSigma*ns[15:18])); ast, nst = update(nav, zs, 'star', c)
        if gnss:
            zg = x+np.r_[np.full(3, c.gnssPositionSigma), np.full(3, c.gnssVelocitySigma)]*ns[9:15]
            ag, ng = update(nav, zg, 'gnss', c)
            if ag: last_gnss = t
        cam = lidar = ac = al = False; nc = nl = np.nan
        if k % round(c.cameraPeriod/c.dt) == 0:
            z, _, vis = measurement(x, q, 'camera', c)
            cam = vis and not ((failure or final_failure) and t >= cam_fail)
            if cam:
                ac, nc = update(nav, z+c.cameraSigma*ns[3:5], 'camera', c)
                if ac: last_cam = t
        if k % round(c.lidarPeriod/c.dt) == 0:
            z, _, vis = measurement(x, q, 'lidar', c)
            lidar = vis and not ((failure or final_failure) and t >= lidar_fail)
            if lidar:
                al, nl = update(nav, z+c.lidarSigma*ns[5], 'lidar', c)
                if al: last_lidar = t
        sig = np.sqrt(np.maximum(0, np.diag(nav.P))); xh = nav.x
        age=np.array([t-max(last_cam,last_lidar,last_gnss),t-max(last_cam,last_lidar),t-last_imu])
        control_tick = k % round(c.controlPeriod/c.dt) == 0
        if control_tick:
            r,v,a,cap_est,pass_est=mission_step(m,t,xh,nav.q,gyro-nav.bg,sig,age,used,c)
            if m.mode==3: u=-c.velocityGain*xh[3:]-A[3:]@xh
            else: u=a-c.positionGain*(xh[:3]-r)-c.velocityGain*(xh[3:]-v)-A[3:]@xh
        u,force=limit_command(u,used,c)
        cap_est,pass_est=capture_metrics(xh,nav.q,gyro-nav.bg,c)
        cap_true,pass_true=capture_metrics(x,q,w,c)
        budget=np.array([used,c.otherMissionDV+used,c.missionDV-c.otherMissionDV-used,c.missionDV-c.otherMissionDV-used-c.reserveDV])
        R = rotation(q); Rh = rotation(nav.q); actual = R@Rh.T@u+c.accelNoise*ns[:3]
        accel = R.T@actual+ba+c.accelerometerSigma*ns[21:24] if imu else np.full(3, np.nan)
        qn, wn, tau = attitude(q, w, c.torqueNoise*ns[6:9], c, nav.q, gyro-nav.bg, None if control_tick else tau)
        e = x-xh; nees = e@np.linalg.solve(nav.P[:6, :6], e)
        att_error = np.linalg.norm(qlog(product(conj(nav.q), q)))
        gyro_log = gyro if imu else np.full(3, np.nan)
        out.append(np.r_[t, x, xh, q, w, u, tau, sig[:6], r, cam, lidar, ac, al, nc, nl, m.mode, m.reason, nees,
                         nav.q, bg, ba, nav.bg, nav.ba, sig[6:], zg, zs, gyro_log, accel, gnss, star, imu, ag, ast, ng, nst, actual, att_error, cap_true, cap_est, pass_true, pass_est, budget, force, m.retries])
        if k+1 < len(noise):
            used+=np.linalg.norm(u)*c.dt
            x = F@x+G@actual; predict(nav, gyro, accel, u, imu, c, F, G)
            bg = bg+c.gyroBiasWalk*np.sqrt(c.dt)*ns[24:27]; ba = ba+c.accelBiasWalk*np.sqrt(c.dt)*ns[27:30]
            q, w = qn, wn
    return np.array(out)


def main():
    parser = argparse.ArgumentParser(); parser.add_argument('--results', type=Path, required=True)
    parser.add_argument('--scenario', choices=['nominal','failure','final_failure'])
    args = parser.parse_args(); data = json.loads((args.results/'config.json').read_text())
    for key, value in data.items():
        if isinstance(value, list) and key != 'scenarios': data[key] = np.asarray(value, dtype=float)
        elif value is None and key.endswith('FailTime'): data[key] = np.inf
    c = SimpleNamespace(**data); report = {'passed': True, 'tolerance': c.crossTolerance, 'scenarios': {}}
    for name in ([args.scenario] if args.scenario else c.scenarios):
        folder = args.results/name
        expected = np.genfromtxt(folder/'replay_100hz.csv', delimiter=',', names=True)
        ref = np.column_stack([expected[key] for key in expected.dtype.names])
        actual = replay(c, folder, name)
        same_nan = np.array_equal(np.isnan(ref), np.isnan(actual))
        finite = np.isfinite(ref) & np.isfinite(actual)
        errors = np.max(np.where(finite, np.abs(ref-actual), 0), axis=0)
        same_nan = same_nan and np.array_equal(np.isfinite(ref), np.isfinite(actual))
        passed = same_nan and np.all(np.isfinite(errors)) and np.all(errors <= c.crossTolerance)
        detail = {key: float(value) for key, value in zip(expected.dtype.names, errors)}
        report['scenarios'][name] = {'passed': bool(passed), 'max_absolute_error': float(max(errors)), 'by_column': detail}
        report['passed'] = report['passed'] and bool(passed)
        np.savetxt(folder/'python_replay_100hz.csv', actual, delimiter=',', header=','.join(expected.dtype.names), comments='')
        np.savetxt(folder/'python_trajectory.csv', actual[::round(c.outputPeriod/c.dt)], delimiter=',', header=','.join(expected.dtype.names), comments='')
        print(f'{name}: max absolute error {max(errors):.3e}; passed={passed}')
    report_name = f'cross_validation_{args.scenario}.json' if args.scenario else 'cross_validation.json'
    (args.results/report_name).write_text(json.dumps(report, indent=2))
    if not report['passed']: raise SystemExit(1)
    if not args.scenario:
        from build_report import build
        build(args.results)


if __name__ == '__main__':
    main()
