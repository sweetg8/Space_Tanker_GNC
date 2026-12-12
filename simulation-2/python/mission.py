"""Independent port kinematics, mission state machine and delta-v limiter."""
from types import SimpleNamespace
import numpy as np


def rotation(q):
    q=q/np.linalg.norm(q); s=q[0]; v=q[1:]; x,y,z=v
    S=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
    return (s*s-v@v)*np.eye(3)+2*np.outer(v,v)+2*s*S


def capture_metrics(x,q,w,c):
    R=rotation(q); wr=w-R.T@np.array([0,0,c.n])
    port=x[:3]+R@c.chaserPort; velocity=x[3:]+R@np.cross(wr,c.chaserPort)
    delta=c.targetPort-port; qq=q/np.linalg.norm(q)
    if qq[0]<0: qq=-qq
    mag=np.linalg.norm(qq[1:]); angle=2*mag if mag<1e-12 else 2*np.arctan2(mag,qq[0])
    metrics=np.array([delta[1],np.linalg.norm(delta[[0,2]]),angle,abs(velocity[1]),np.linalg.norm(velocity[[0,2]]),np.linalg.norm(wr)])
    passed=abs(metrics[0]-c.captureGap)<=c.captureGapTolerance and np.all(metrics[1:]<=c.captureLimits)
    return metrics,passed


def mission_init():
    return SimpleNamespace(mode=1,reason=0,entered=0,abortTime=np.inf,finalStart=np.inf,captureTime=np.inf,stableSince=np.nan,retries=0)


def enter(m,mode,t):
    m.mode=mode; m.entered=t; m.stableSince=np.nan


def stable(m,t,condition):
    if not condition: m.stableSince=np.nan
    elif np.isnan(m.stableSince): m.stableSince=t


def abort(m,t,reason):
    enter(m,3,t); m.abortTime=t; m.reason=reason


def mission_step(m,t,x,q,w,sigma,age,used,c):
    metrics,passed=capture_metrics(x,q,w,c); eps=c.dt*1e-6
    corridor=m.mode in (6,7,8) and metrics[0]>=c.captureGap/2 and metrics[1]<=c.corridorRadius and metrics[2]<=c.corridorAngle
    if m.mode not in (3,4):
        reason=0
        if age[0]>=c.sensorTimeout: reason=1
        elif max(sigma[:3])>c.maxPositionSigma: reason=2
        elif np.linalg.norm(x[:3])<c.hardBodySeparation or (np.linalg.norm(x[:3])<c.keepOutRadius and not corridor): reason=3
        elif c.requireOpticalNearTarget and np.linalg.norm(x[:3])<c.opticalRequiredRange and age[1]>=c.sensorTimeout: reason=4
        elif age[2]>=c.imuTimeout: reason=5
        elif max(sigma[6:9])>c.maxAttitudeSigma: reason=6
        elif c.missionDV-c.otherMissionDV-used<=c.reserveDV+c.retreatAllowanceDV: reason=7
        elif m.mode in (6,7,8) and (not corridor or metrics[3]>c.captureLimits[2]): reason=8
        if reason: abort(m,t,reason)
    if m.mode==1:
        if t>=c.approachTime: enter(m,2,t)
    elif m.mode==2:
        settled=np.linalg.norm(x[:3]-c.goal)<=c.holdPositionTol and np.linalg.norm(x[3:])<=c.holdSpeedTol
        stable(m,t,settled)
        if settled and t-m.stableSince>=c.holdDuration-eps: enter(m,5,t)
    elif m.mode==5:
        aligned=np.linalg.norm(x[:3]-c.goal)<=c.holdPositionTol and metrics[1]<=c.alignmentLateral and metrics[2]<=c.alignmentAngle and metrics[4]<=c.captureLimits[3] and metrics[5]<=c.captureLimits[4]
        stable(m,t,aligned)
        if aligned and t-m.stableSince>=c.alignmentDwell-eps:
            enter(m,6,t); m.finalStart=t
        elif t-m.entered>=c.alignmentTimeout-eps:
            m.retries+=1
            if m.retries<=c.maxAlignmentRetries: enter(m,2,t)
            else: abort(m,t,9)
    elif m.mode==6:
        if t-m.finalStart>=c.finalDuration-eps: enter(m,7,t)
    elif m.mode==7:
        stable(m,t,passed)
        if passed and t-m.stableSince>=c.captureDwell-eps:
            enter(m,8,t)
            if np.isinf(m.captureTime): m.captureTime=t
        elif t-m.entered>=c.captureCheckTimeout-eps: abort(m,t,10)
    elif m.mode==8:
        if not passed: enter(m,7,t)
    elif m.mode==3:
        if t-m.abortTime>=c.abortBrakeTime-eps: enter(m,4,t)
    v=np.zeros(3); a=np.zeros(3)
    if m.mode==1:
        ss=np.clip(t/c.approachTime,0,1); d=c.goal-c.initialState[:3]; duration=c.approachTime; start=c.initialState[:3]
    elif m.mode in (6,7,8):
        endpoint=c.targetPort-c.chaserPort-np.array([0,c.captureGap,0])
        ss=np.clip((t-m.finalStart)/c.finalDuration,0,1); d=endpoint-c.goal; duration=c.finalDuration; start=c.goal
    elif m.mode in (2,5): r=c.goal.copy()
    elif m.mode==3: r=x[:3].copy()
    else: r=c.retreatPoint.copy()
    if m.mode in (1,6,7,8):
        r=start+(10*ss**3-15*ss**4+6*ss**5)*d
        v=(30*ss**2-60*ss**3+30*ss**4)/duration*d
        a=(60*ss-180*ss**2+120*ss**3)/duration**2*d
    return r,v,a,metrics,passed


def limit_command(u,used,c):
    cap=min(c.maxAccel,c.maxThrust/c.wetMass,max(0,(c.missionDV-c.otherMissionDV-used)/c.dt))
    mag=np.linalg.norm(u)
    if mag>cap: u=u*cap/mag
    return u,c.wetMass*u
