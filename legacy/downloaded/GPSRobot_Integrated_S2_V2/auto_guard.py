import math

def auto_limits(v,w):
    return all(type(x) in (float,int) and math.isfinite(x) for x in (v,w)) and 0 <= v <= .15 and abs(w)<=.35 and max(abs(v-.1945*w),abs(v+.1945*w))<=.25

def candidate(d,age):
    if not isinstance(d,dict) or not 0<=age<.45:return None
    metric=d.get('reason')=='LOCAL_RPP_PREVIEW' and d.get('metric_calibrated') is True
    pixel=d.get('reason')=='LOCAL_PIXEL_PREVIEW' and d.get('metric_calibrated') is False and d.get('image_space_only') is True
    if not (metric or pixel):return None
    v,w=d.get('v'),d.get('w')
    if not auto_limits(v,w) or v<=0:return None
    if pixel and (v>.10 or abs(w)>.15):return None
    return float(v),float(w)

# Default AUTO stays inhibited. No manufactured verification values.
def authorization(config):
    return isinstance(config,dict) and config.get('camera_on_vehicle_verified') is True and config.get('absolute_heading_verified') is True and config.get('physical_stop_verified') is True and config.get('closed_course_verified') is True and config.get('corridor_verified') is True
