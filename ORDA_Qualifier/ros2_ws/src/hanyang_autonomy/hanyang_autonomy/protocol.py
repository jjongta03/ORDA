from dataclasses import asdict, dataclass
import json
import math

LANE_TOPIC = '/autonomy/lane/result'
CONE_TOPIC = '/autonomy/cone/result'
PERCEPTION_TOPIC = '/autonomy/perception/result'
STATUS_TOPIC = '/autonomy/main/status'
DETECTIONS_TOPIC = '/autonomy/perception/detections'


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


@dataclass(frozen=True)
class DetectedObject:
    label: str
    confidence: float
    xyxy: tuple[float, float, float, float]
    signal_color: str | None = None


@dataclass(frozen=True)
class DetectionFrame:
    stamp_ns: int
    valid: bool
    image_width: int
    image_height: int
    objects: tuple[DetectedObject, ...]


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


def _load(payload, max_length=4096):
    if len(payload) > max_length:
        raise ValueError(f'Result exceeds {max_length} characters')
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


def decode_detection_frame(payload):
    data, stamp_ns, _ = _load(payload, max_length=65536)
    width, height = data.get('image_width'), data.get('image_height')
    if type(width) is not int or type(height) is not int or width <= 0 or height <= 0:
        raise ValueError('image_width and image_height must be positive integers')
    objects = data.get('objects')
    if not isinstance(objects, list) or len(objects) > 256:
        raise ValueError('objects must be a list with at most 256 entries')
    decoded = []
    for obj in objects:
        if not isinstance(obj, dict) or not isinstance(obj.get('label'), str):
            raise ValueError('Invalid detected object')
        box = obj.get('xyxy')
        if not isinstance(box, list) or len(box) != 4:
            raise ValueError('xyxy must contain four coordinates')
        box = tuple(_number(value, 'xyxy', 0, width if i % 2 == 0 else height)
                    for i, value in enumerate(box))
        if box[0] >= box[2] or box[1] >= box[3]:
            raise ValueError('xyxy must have positive width and height')
        color = obj.get('signal_color')
        if color is not None and color not in ('none', 'unknown', 'red', 'yellow', 'green'):
            raise ValueError('Invalid signal_color')
        decoded.append(DetectedObject(
            obj['label'], _number(obj.get('confidence'), 'confidence', 0, 1), box, color,
        ))
    return DetectionFrame(stamp_ns, _boolean(data, 'valid'), width, height, tuple(decoded))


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
