"""Offline check of ZoneCorridor on the measured parked-car layout (straight road, lane-relative X).
Car starts in lane 1 (X=-2), drives at the corridor cap; the lane controller is modelled as a first-order lag
on the commanded offset (tau) - the real car lagged ~3 m behind fast swings."""
import sys, math
sys.path.insert(0, '.')
from hanyang_autonomy.fast.zone_corridor import ZoneCorridor, CorridorConfig

class Fit:
    def __init__(self, a): self.a = a
    def x_at(self, z): return self.a           # straight centre line, car-frame x of the line
CARS = [(30, 34.5, 1.5, 3.4), (48, 52.5, -3.4, -1.45), (72, 76.5, 1.3, 3.1)]   # Z0,Z1,Xmin,Xmax (lane rel.)

def run(cfg, tau=0.6, base=-2.0, v0=22.0, lidar=35.0, verbose=False):
    zc = ZoneCorridor(cfg); s = 0.0; X = base; v = v0; dt = 0.1; worst = 9; t = 0; vmin = 99
    while s < 95:
        fit = Fit(-X)                           # car at X -> centre line at x = -X in car frame
        clusters = []
        for z0, z1, x0, x1 in CARS:
            pts = []
            for k in range(13):
                zz = z0 + (z1 - z0) * k / 12
                for xx in (x0, x1):
                    pts.append((xx - X, zz - s))
            for k in range(7):
                pts.append((x0 + (x1 - x0) * k / 6 - X, z0 - s))
            pts = [p for p in pts if -1.0 <= p[1] <= lidar]
            if pts: clusters.append(pts)
        aim, cap = zc.update(clusters, fit, v, dt, base)
        target_X = base + aim
        X += (target_X - X) * min(1.0, dt / tau)
        v = min(cap, v + 5 * dt) if cap >= v else max(cap, v - 15 * dt)
        s += v * dt; t += dt; vmin = min(vmin, v)
        for z0, z1, x0, x1 in CARS:
            if z0 - 1.0 <= s <= z1 + 3.5:                   # car body overlaps the parked car in Z
                gap = min(abs(X - 0.9 - x1) if X > x1 else 9, abs(x0 - (X + 0.9)) if X < x0 else 9)
                if x0 - 0.9 < X < x1 + 0.9: gap = -1
                worst = min(worst, gap)
        if verbose and round(t*10) % 5 == 0:
            print(f't={t:4.1f} s={s:5.1f} X={X:+.2f} aim={aim:+.2f} cap={cap:4.1f} v={v:4.1f} {zc.reason}')
    return t, worst, vmin

if __name__ == '__main__':
    for speed in (15.0, 18.0, 20.0, 22.2):
        for start in (float('nan'), 0.0, 0.2):
            for tau in (0.4, 0.8):
                cfg = CorridorConfig(speed_mps=speed, start_x_m=start, margin_m=0.35, lateral_per_m=0.15)
                t, worst, vmin = run(cfg, tau=tau, v0=min(speed, 22.0))
                print(f'speed {speed:4.1f} start {start:+.1f} tau {tau}: 95 m in {t:4.1f} s, min side gap {worst:+.2f} m, vmin {vmin:4.1f}')
