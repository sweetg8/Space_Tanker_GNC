"""Independent NumPy/SciPy replay of MATLAB dynamics, EKF and flight modes.

Uses exported initial state and primitive Gaussian noise, not MATLAB commands
or state histories as inputs. Exits nonzero if any numerical comparison fails.
"""
import argparse
import json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from scipy.linalg import expm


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
    r = rotation(q); p = -r.T@x[:3]; d = np.linalg.norm(p)
    rho = max(np.hypot(p[0], p[1]), 1e-10); d2 = max(d*d, 1e-20)
    angle = np.arccos(np.clip(p[1]/max(d, 1e-10), -1, 1))
    if kind == 'camera':
        h = np.array([np.arctan2(p[0], p[1]), np.arctan2(p[2], rho)])
        jac = np.array([[p[1]/rho**2, -p[0]/rho**2, 0],
                        [-p[2]*p[0]/(d2*rho), -p[2]*p[1]/(d2*rho), rho/d2]])
        H = np.hstack((-jac@r.T, np.zeros((2, 3))))
        visible = c.cameraRange[0] <= d <= c.cameraRange[1] and angle < c.cameraFov/2
    else:
        h = np.array([d]); H = np.r_[x[:3]/max(d, 1e-10), np.zeros(3)][None, :]
        visible = c.lidarRange[0] <= d <= c.lidarRange[1] and angle < c.lidarFov/2
    return h, H, visible


def update(x, p, z, q, kind, c):
    h, H, _ = measurement(x, q, kind, c)
    innovation = z-h
    if kind == 'camera':
        v = c.cameraSigma**2*np.eye(2); gate = c.cameraGate
        innovation = np.arctan2(np.sin(innovation), np.cos(innovation))
    else:
        v = np.array([[c.lidarSigma**2]]); gate = c.lidarGate
    S = H@p@H.T+v; nis = innovation@np.linalg.solve(S, innovation)
    accepted = nis <= gate
    if accepted:
        K = np.linalg.solve(S, H@p).T; x = x+K@innovation
        L = np.eye(6)-K@H; p = L@p@L.T+K@v@K.T; p = (p+p.T)/2
    return x, p, accepted, nis


def attitude(q, w, disturbance, c):
    wr = rotation(q).T@np.array([0, 0, c.n]); rel = w-wr
    qe = q if q[0] >= 0 else -q
    alpha = -c.attitudeKp*qe[1:]-c.attitudeKd*rel-np.cross(rel, wr)
    tau = np.clip(c.J@alpha+np.cross(w, c.J@w), -c.maxTorque, c.maxTorque)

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


def replay(c, folder, failure):
    init = np.loadtxt(folder/'initial.csv', delimiter=',')
    noise = np.loadtxt(folder/'noise.csv', delimiter=',')
    x, xh, q, w = init[:6].copy(), init[6:12].copy(), init[12:16].copy(), init[16:].copy()
    P = np.diag(c.initialEstimateSigma**2); A, F, G, Q = model(c)
    mode = 1; reason = 0; abort = np.inf; last_cam = last_lidar = 0
    out = []
    for k, ns in enumerate(noise):
        t = k*c.dt; cam = lidar = ac = al = False; nc = nl = np.nan
        if k % round(c.cameraPeriod/c.dt) == 0:
            z, _, vis = measurement(x, q, 'camera', c)
            cam = vis and not (failure and t >= c.cameraFailTime)
            if cam:
                xh, P, ac, nc = update(xh, P, z+c.cameraSigma*ns[3:5], q, 'camera', c)
                if ac: last_cam = t
        if k % round(c.lidarPeriod/c.dt) == 0:
            z, _, vis = measurement(x, q, 'lidar', c)
            lidar = vis and not (failure and t >= c.lidarFailTime)
            if lidar:
                xh, P, al, nl = update(xh, P, z+c.lidarSigma*ns[5], q, 'lidar', c)
                if al: last_lidar = t
        sig = np.sqrt(np.maximum(0, np.diag(P)))
        if mode < 3:
            if t-max(last_cam, last_lidar) >= c.sensorTimeout: reason = 1
            elif max(sig[:3]) > c.maxPositionSigma: reason = 2
            elif np.linalg.norm(xh[:3]) < c.keepOutRadius: reason = 3
            if reason: mode = 3; abort = t
        if mode == 3 and t-abort >= c.abortBrakeTime: mode = 4
        if mode < 3:
            s = np.clip(t/c.approachTime, 0, 1); delta = c.goal-c.initialState[:3]
            r = c.initialState[:3]+(10*s**3-15*s**4+6*s**5)*delta
            v = (30*s**2-60*s**3+30*s**4)/c.approachTime*delta
            a = (60*s-180*s**2+120*s**3)/c.approachTime**2*delta
            if t >= c.approachTime: mode = 2
            u = a-c.positionGain*(xh[:3]-r)-c.velocityGain*(xh[3:]-v)-A[3:]@xh
        elif mode == 3:
            r = xh[:3].copy(); u = -c.velocityGain*xh[3:]-A[3:]@xh
        else:
            r = c.retreatPoint; u = -c.positionGain*(xh[:3]-r)-c.velocityGain*xh[3:]-A[3:]@xh
        mag = np.linalg.norm(u)
        if mag > c.maxAccel: u *= c.maxAccel/mag
        qn, wn, tau = attitude(q, w, c.torqueNoise*ns[6:9], c)
        e = x-xh; nees = e@np.linalg.solve(P, e)
        out.append(np.r_[t, x, xh, q, w, u, tau, sig, r, cam, lidar, ac, al, nc, nl, mode, reason, nees])
        x = F@x+G@(u+c.accelNoise*ns[:3]); xh = F@xh+G@u
        P = F@P@F.T+Q; P = (P+P.T)/2; q, w = qn, wn
    return np.array(out)


def main():
    parser = argparse.ArgumentParser(); parser.add_argument('--results', type=Path, required=True)
    args = parser.parse_args(); data = json.loads((args.results/'config.json').read_text())
    for key, value in data.items():
        if isinstance(value, list): data[key] = np.asarray(value, dtype=float)
    c = SimpleNamespace(**data); report = {'passed': True, 'tolerance': c.crossTolerance, 'scenarios': {}}
    for name in ('nominal', 'failure'):
        folder = args.results/name
        expected = np.genfromtxt(folder/'trajectory.csv', delimiter=',', names=True)
        ref = np.column_stack([expected[key] for key in expected.dtype.names])
        actual = replay(c, folder, name == 'failure')
        same_nan = np.array_equal(np.isnan(ref), np.isnan(actual))
        errors = np.nanmax(np.abs(ref-actual), axis=0)
        passed = same_nan and np.all(np.isfinite(errors)) and np.all(errors <= c.crossTolerance)
        detail = {key: float(value) for key, value in zip(expected.dtype.names, errors)}
        report['scenarios'][name] = {'passed': bool(passed), 'max_absolute_error': float(max(errors)), 'by_column': detail}
        report['passed'] = report['passed'] and bool(passed)
        np.savetxt(folder/'python_trajectory.csv', actual, delimiter=',', header=','.join(expected.dtype.names), comments='')
        print(f'{name}: max absolute error {max(errors):.3e}; passed={passed}')
    (args.results/'cross_validation.json').write_text(json.dumps(report, indent=2))
    if not report['passed']: raise SystemExit(1)


if __name__ == '__main__':
    main()
