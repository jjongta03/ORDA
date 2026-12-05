"""Measured-path speed envelope and velocity-scaled pursuit (no ROS or map)."""
from dataclasses import dataclass
import math
from .protocol import SIM_FORWARD_SPEED_MPS


@dataclass(frozen=True)
class ConeSpeedPlan:
    speed_limit_mps: float
    lookahead_m: float
    path_length_m: float
    max_curvature_per_m: float
    reason: str


def simulator_speed_plan(measurement, config, speed_mps, obstacle_m):
    """No application acceleration, lateral-acceleration or braking model."""
    _, stations = path_stations(measurement.centers)
    lookahead = min(config.cone_lookahead_max_m, stations[-1],
                    config.cone_lookahead_m + config.cone_lookahead_gain_sec*max(0.,speed_mps))
    blocked = obstacle_m <= config.cone_test_stop_distance_m
    curvature = abs(pursuit_curvature(pursuit_target(measurement.centers,lookahead)))
    return ConeSpeedPlan(0.0 if blocked else SIM_FORWARD_SPEED_MPS,lookahead,
                         stations[-1],curvature,
                         'path_obstacle_stop' if blocked else 'simulator_dynamics')


def path_stations(centers):
    points = ((0.0, 0.0),) + tuple(centers)
    stations = [0.0]
    for a, b in zip(points, points[1:]):
        stations.append(stations[-1] + math.dist(a, b))
    return points, stations


def pursuit_target(centers, lookahead_m):
    """Interpolate by observed polyline length, never beyond the last gate."""
    points, stations = path_stations(centers)
    for a, b, start, end in zip(points, points[1:], stations, stations[1:]):
        if end >= lookahead_m:
            t = (lookahead_m - start) / max(end - start, 1e-9)
            return a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])
    return points[-1]


def pursuit_curvature(target):
    x, y = target
    return 2.0 * y / max(x*x + y*y, 1e-9)


def braking_speed(distance_m, end_speed_mps, braking_mps2, reaction_sec):
    """Solve v*t + (v²-u²)/(2*b) <= observed distance, with v >= u."""
    if distance_m <= 0.0:
        return 0.0
    bt = braking_mps2 * reaction_sec
    return max(0.0, math.sqrt(bt*bt + end_speed_mps**2
                              + 2.0*braking_mps2*distance_m) - bt)


def corridor_obstacle_distance(scan, centers, half_width_m, transform):
    """First raw LiDAR return inside the observed centre-path swept corridor.

    This is an additional stop bound, not a free-space or object classifier.
    No detections beyond the observed path are treated as known free space.
    """
    if scan is None:
        return 0.0
    forward, left, sign = transform
    points, stations = path_stations(centers)
    closest = math.inf
    for i, r in enumerate(scan.ranges):
        if not math.isfinite(r) or not scan.range_min <= r <= scan.range_max:
            continue
        angle = scan.angle_min + i * scan.angle_increment
        point = (r*math.cos(angle) + forward, sign*r*math.sin(angle) + left)
        if point[0] <= 0.0:
            continue
        for a, b, start in zip(points, points[1:], stations):
            dx, dy = b[0]-a[0], b[1]-a[1]
            length2 = dx*dx + dy*dy
            if length2 < 1e-8:
                continue
            t = ((point[0]-a[0])*dx + (point[1]-a[1])*dy) / length2
            if not 0.0 <= t <= 1.0:
                continue
            lateral = math.hypot(point[0]-a[0]-t*dx, point[1]-a[1]-t*dy)
            if lateral <= half_width_m:
                closest = min(closest, start+t*math.sqrt(length2))
    return closest


def plan_speed(measurement, config, speed_mps, age_sec=0.0, obstacle_m=math.inf):
    points, stations = path_stations(measurement.centers)
    cruise = min(config.cone_speed_mps, config.max_speed_mps, 80.0/3.6)
    lookahead = min(config.cone_lookahead_max_m,
                    config.cone_lookahead_m + config.cone_lookahead_gain_sec*max(0.0, speed_mps))
    target = pursuit_target(measurement.centers, lookahead)
    k_steer = abs(pursuit_curvature(target))
    max_curvature = k_steer
    limits = [(cruise, 'cruise')]
    age_distance = max(0.0, speed_mps)*max(0.0, age_sec)
    reserve = config.cone_horizon_margin_m + age_distance
    b, reaction = config.cone_braking_mps2, config.cone_reaction_time_sec
    limits.append((braking_speed(stations[-1]-reserve, config.cone_handoff_speed_mps,
                                 b, reaction), 'observed_horizon'))
    if math.isfinite(obstacle_m):
        limits.append((braking_speed(obstacle_m-reserve, 0.0, b, reaction), 'path_obstacle'))
    if k_steer > 1e-6:
        limits.append((math.sqrt(config.cone_lateral_accel_mps2/k_steer), 'steering_curvature'))
    # Circumcircle curvature of supported gate triples. Brake before a future
    # bend instead of waiting for a large current steering command.
    # Gates ~1.5 m apart turn small centre errors into circumcircle curvatures of 0.4-1.1 /m
    # (run 024610), sharper than the car can steer; cap at the full-lock curvature.
    k_max = math.tan(config.cone_max_wheel_angle_rad)/config.cone_wheelbase_m
    for i in range(1, len(points)-1):
        a, p, z = points[i-1:i+2]
        denominator = math.dist(a,p)*math.dist(p,z)*math.dist(a,z)
        if denominator < 1e-6:
            continue
        cross = (p[0]-a[0])*(z[1]-a[1])-(p[1]-a[1])*(z[0]-a[0])
        curvature = min(k_max, abs(2.0*cross/denominator))
        max_curvature = max(max_curvature, curvature)
        if curvature > 1e-6:
            local = math.sqrt(config.cone_lateral_accel_mps2/curvature)
            distance = max(0.0, stations[i-1]-reserve)
            # The current turn has no braking runway; preserve its lateral bound.
            limit = local if distance == 0.0 else braking_speed(distance, local, b, reaction)
            limits.append((limit, 'upcoming_curvature'))
    if measurement.gate_widths:
        room = min(measurement.gate_widths)/2 - config.cone_vehicle_half_width_m - config.cone_boundary_margin_m
        limits.append((cruise*max(0.0, min(1.0, room)), 'corridor_width'))
    quality = max(0.0, min(1.0, (measurement.confidence-config.min_confidence)
                          / (config.cone_full_speed_confidence-config.min_confidence)))
    limits.append((cruise*(0.25+0.75*quality), 'observation_confidence'))
    speed, reason = min(limits, key=lambda item: item[0])
    return ConeSpeedPlan(max(0.0, speed), min(lookahead, stations[-1]),
                         stations[-1], max_curvature, reason)
