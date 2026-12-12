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
