"""Local 2-D WGS84 metric approximation for the existing ENU simulation origin.
First-order tangent-plane scales; not a global geodetic projection.
"""
import math
LAT0, LON0 = 18.758828, 105.693563
A = 6378137.0
F = 1 / 298.257223563
E2 = F * (2 - F)
PHI0 = math.radians(LAT0)
D = 1 - E2 * math.sin(PHI0)**2
EAST = A / math.sqrt(D) * math.cos(PHI0)
NORTH = A * (1 - E2) / D**1.5

def gps_xy(lat, lon):
    return math.radians(lon-LON0)*EAST, math.radians(lat-LAT0)*NORTH

def xy_to_gps(x, y):
    return LAT0 + math.degrees(y/NORTH), LON0 + math.degrees(x/EAST)
