"""Car yaw between camera frames from the commanded steering (for the centre-line Kalman prediction).

lane.lane_fit.LaneFitter.step assumes the car follows the lane (yaw = 2c * distance) when no yaw is given.
During a parked-car bypass the car swings ~4 m sideways at heavy steering, so that assumption lags and the
fitted line bends (centre@10 m -5 .. -8 m in runs 1213_032138 / 032024; the worse ones ended in lane_invalid
and RESPAWN). Here the yaw comes from the steering the simulator was last told (bicycle model scaled by the
measured simulator yaw gain 0.5, fast/entry_tune.py). Right turn = positive steering = positive yaw.
"""
import math


def steering_yaw(steering, distance_m, wheelbase_m=2.5, max_wheel_angle_rad=0.55, yaw_gain=0.5):
    """Yaw [rad, right +] after driving distance_m with the given steering command (-100 left .. +100 right)."""
    s = max(-100.0, min(100.0, float(steering)))
    return max(0.0, distance_m) * math.tan(s / 100.0 * max_wheel_angle_rad) / wheelbase_m * yaw_gain


def yaw_guard(slope, limit_rad, gain_per_rad):
    """Steering correction that keeps the car's heading against the lane within +-limit_rad during a bypass.

    slope = fitted centre-line dX/dZ at the car (fit.b): the car yawed right shows the line running left, so
    slope < 0. Failed bypasses (1213_032138, 032658, 035737) reached slope -0.50 .. -0.55 and the line left the
    image (line at 6 m ahead ~6 m to the left, lane_invalid -> RESPAWN); clean ones peaked at -0.41 .. -0.43.
    Returns the steering units to add (+ right): turns back towards the lane by gain * excess heading.
    """
    if limit_rad <= 0.0:
        return 0.0
    yaw = -float(slope)                      # car heading right of the lane = positive
    if yaw > limit_rad:
        return -gain_per_rad * (yaw - limit_rad)
    if yaw < -limit_rad:
        return -gain_per_rad * (yaw + limit_rad)
    return 0.0
