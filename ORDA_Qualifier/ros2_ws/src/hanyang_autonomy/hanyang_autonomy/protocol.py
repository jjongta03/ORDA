from dataclasses import asdict, dataclass
import json
import math

LANE_TOPIC = '/autonomy/lane/result'
CONE_TOPIC = '/autonomy/cone/result'
PERCEPTION_TOPIC = '/autonomy/perception/result'
STATUS_TOPIC = '/autonomy/main/status'
# Published simulator interface range, not a separately tuned driving limit.
SIM_FORWARD_SPEED_MPS = 80.0 / 3.6


def next_command_sequence(previous, sensor_stamp_ns):
    """Continue across ROS restarts within a still-running simulator session.

    Unity sensor time survives participant restarts. Fresh acquisitions advance
    by millions of nanoseconds; repeated commands on one acquisition still get
    distinct increasing sequence numbers. No wall clock or private state.
    """
    if any(type(v) is not int or v < 0 for v in (previous,sensor_stamp_ns)):
        raise ValueError('Sequence and sensor stamp must be nonnegative integers')
    value=max(previous+1,sensor_stamp_ns)
    if value>=2**64:raise ValueError('Command sequence exceeds uint64')
    return value


@dataclass(frozen=True)
class DrivingResult:
    stamp_ns: int
    valid: bool
    steering_command: float
    confidence: float
    speed_limit_mps: float | None = None
    completed: bool = False
    active: bool = False


@dataclass(frozen=True)
class PerceptionResult:
    stamp_ns: int
    valid: bool
    start_allowed: bool
    stop_required: bool
    traffic_signal: str
    speed_limit_mps: float | None = None
    barrier_state: str = 'none'
    barrier_in_path: bool = False
    finish_confirmed: bool = False


def _number(value, name, low, high=math.inf):
    if (type(value) not in (int, float) or not math.isfinite(value)
            or not low <= value <= high):
        raise ValueError(f'{name}: expected finite number in [{low}, {high}]')
    return float(value)


def _boolean(data, name, default=None):
    value = data.get(name, default)
    if type(value) is not bool:
        raise ValueError(f'{name}: expected boolean')
    return value


def _load(payload):
    if len(payload) > 4096:
        raise ValueError('Result exceeds 4096 characters')
    try:
        data = json.loads(payload)
    except RecursionError:
        raise ValueError('Result JSON is nested too deeply') from None
    if not isinstance(data, dict):
        raise ValueError('Result must be a JSON object')
    if type(data.get('schema_version')) is not int or data['schema_version'] != 1:
        raise ValueError('schema_version must be 1')
    stamp = data.get('stamp')
    if not isinstance(stamp, dict):
        raise ValueError('stamp must contain sec and nanosec from a sensor header')
    sec, nanosec = stamp.get('sec'), stamp.get('nanosec')
    if (type(sec) is not int or not 0 <= sec <= 2147483647
            or type(nanosec) is not int or not 0 <= nanosec < 1_000_000_000):
        raise ValueError('Invalid sensor stamp')
    limit = data.get('speed_limit_mps')
    if limit is not None:
        limit = _number(limit, 'speed_limit_mps', 0.0)
    return data, sec * 1_000_000_000 + nanosec, limit


def decode_driving_result(payload):
    data, stamp_ns, limit = _load(payload)
    return DrivingResult(
        stamp_ns=stamp_ns,
        valid=_boolean(data, 'valid'),
        steering_command=_number(data.get('steering_command'), 'steering_command', -100, 100),
        confidence=_number(data.get('confidence'), 'confidence', 0, 1),
        speed_limit_mps=limit,
        completed=_boolean(data, 'completed', False),
        active=_boolean(data, 'active', False),
    )


def decode_perception_result(payload):
    data, stamp_ns, limit = _load(payload)
    signal = data.get('traffic_signal')
    if not isinstance(signal, str) or signal not in ('none', 'unknown', 'red', 'yellow', 'green'):
        raise ValueError('Invalid traffic_signal')
    barrier = data.get('barrier_state', 'none')
    if not isinstance(barrier, str) or barrier not in ('none', 'unknown', 'closed', 'open'):
        raise ValueError('Invalid barrier_state')
    return PerceptionResult(
        stamp_ns=stamp_ns,
        valid=_boolean(data, 'valid'),
        start_allowed=_boolean(data, 'start_allowed'),
        stop_required=_boolean(data, 'stop_required'),
        traffic_signal=signal,
        speed_limit_mps=limit,
        barrier_state=barrier,
        barrier_in_path=_boolean(data, 'barrier_in_path', False),
        finish_confirmed=_boolean(data, 'finish_confirmed', False),
    )


def encode_result(result):

    if type(result) not in (DrivingResult, PerceptionResult):
        raise ValueError('Expected DrivingResult or PerceptionResult')
    data = asdict(result)
    stamp_ns = data.pop('stamp_ns')
    if type(stamp_ns) is not int or stamp_ns < 0:
        raise ValueError('stamp_ns must be a nonnegative integer')
    data['schema_version'] = 1
    data['stamp'] = {'sec': stamp_ns // 1_000_000_000, 'nanosec': stamp_ns % 1_000_000_000}
    payload = json.dumps(data, allow_nan=False, separators=(',', ':'))
    decoder = decode_driving_result if type(result) is DrivingResult else decode_perception_result
    decoder(payload)
    return payload
