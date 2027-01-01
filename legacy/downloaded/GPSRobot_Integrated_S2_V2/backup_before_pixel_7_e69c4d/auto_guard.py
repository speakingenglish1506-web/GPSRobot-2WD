import math

def auto_limits(v,w):
    return all(type(x) in (float,int) and math.isfinite(x) for x in (v,w)) and 0 <= v <= .15 and abs(w)<=.35 and max(abs(v-.1945*w),abs(v+.1945*w))<=.25

def candidate(d,age):
    if not isinstance(d,dict) or not 0<=age<.45 or d.get('reason')!='LOCAL_RPP_PREVIEW' or d.get('metric_calibrated') is not True:return None
    v,w=d.get('v'),d.get('w')
    return (float(v),float(w)) if auto_limits(v,w) and v>0 else None

# Default AUTO stays inhibited. No manufactured verification values.
def authorization(config):
    return isinstance(config,dict) and config.get('camera_on_vehicle_verified') is True and config.get('absolute_heading_verified') is True and config.get('physical_stop_verified') is True and config.get('closed_course_verified') is True and config.get('corridor_verified') is True
