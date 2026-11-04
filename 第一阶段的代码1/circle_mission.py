import math


def closed_circle_timing(period_s,turns=1,angular_acceleration=math.pi/40):
    if isinstance(turns,bool) or not isinstance(turns,int) or turns<1:raise ValueError("Turns must be a positive integer")
    period_s=float(period_s)
    if not math.isfinite(period_s) or period_s<=0:raise ValueError('Period must be positive')
    omega=2*math.pi/period_s
    angular_acceleration=float(angular_acceleration)
    if not math.isfinite(angular_acceleration) or angular_acceleration<=0:raise ValueError('Angular acceleration must be positive')
    ramp=omega/angular_acceleration
    cruise=turns*period_s-ramp
    if cruise<0:raise ValueError('Period is too short for a single turn with existing acceleration limits')
    return {'period_s':period_s,'turns':turns,'ramp_duration_s':ramp,'cruise_duration_s':cruise,'total_duration_s':2*ramp+cruise}
