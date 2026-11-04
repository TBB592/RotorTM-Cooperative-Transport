import math

def circle_ramp_duration(period_s,angular_acceleration,profile='quintic',jerk_limit=.12):
    if not math.isfinite(period_s) or period_s<=0 or not math.isfinite(angular_acceleration) or angular_acceleration<=0:
        raise ValueError('Positive finite period and acceleration required')
    omega=2*math.pi/period_s
    if profile=='quintic':return omega/angular_acceleration
    if profile!='compact_scurve':raise ValueError('Unknown circular speed profile')
    if not math.isfinite(jerk_limit) or jerk_limit<=0:raise ValueError('Angular jerk limit must be positive')
    return max(omega/(.8*1.875*angular_acceleration),math.sqrt(1.5*omega/(.2*.8*jerk_limit)))


def closed_circle_timing(period_s,turns=1,angular_acceleration=math.pi/40,profile='quintic',jerk_limit=.12):
    if isinstance(turns,bool) or not isinstance(turns,int) or turns<1:raise ValueError("Turns must be a positive integer")
    period_s=float(period_s)
    if not math.isfinite(period_s) or period_s<=0:raise ValueError('Period must be positive')
    omega=2*math.pi/period_s
    angular_acceleration=float(angular_acceleration)
    if not math.isfinite(angular_acceleration) or angular_acceleration<=0:raise ValueError('Angular acceleration must be positive')
    ramp=circle_ramp_duration(period_s,angular_acceleration,profile,jerk_limit)
    cruise=turns*period_s-ramp
    if cruise<0:raise ValueError('Period is too short for a single turn with existing acceleration limits')
    return {'period_s':period_s,'turns':turns,'ramp_duration_s':ramp,'cruise_duration_s':cruise,'total_duration_s':2*ramp+cruise}


def compact_speed_shape(u,beta=.2):
    """Return integral, speed, first and second derivatives in unit ramp time."""
    u=max(0.,min(1.,float(u)))
    def terms(x):
        if x<=0:return 0.,0.,0.,0.
        if x>=1:return 1.,0.,x-.5,.5*x*x-.5*x+.15
        return 3*x*x-2*x**3,6*x-6*x*x,x**3-.5*x**4,x**4/4-x**5/10
    a=terms(u/beta);b=terms((u-(1-beta))/beta)
    return (beta**2*(a[3]-b[3])/(1-beta),beta*(a[2]-b[2])/(1-beta),
            (a[0]-b[0])/(1-beta),(a[1]-b[1])/(beta*(1-beta)))
