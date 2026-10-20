"""Judge whether a clean actually happened, and say why not in plain words.

The robot ends every clean with a `clean_end_status` message such as

    {"status": false, "percentage": 24, "response_codes": [2106], ...}

A robot that refused to clean because its clean-water tank was empty has been
seen to answer the next attempt with
`{"status": true, "percentage": 0, "response_codes": []}`. So the reported
coverage is always passed on, and whoever dispatched the clean judges it. A
fleet can also set a minimum share here, below which a "successful" clean
counts as failed.

Response codes come from LionsBot's error code table
(https://developer.lionsbot.cloud/api/docs/errorcode). The full code there
looks like `HC-06-2106-4-1`. The websocket sends only the four-digit number in
the middle (2106), and the touchscreen shows the name
(CLEAN_TANK_EMPTY_REJECT). The codes below are the ones that can stop a clean.
Most of them need a person at the robot, such as filling a tank, lowering the
handlebar or localising the robot. Sending the same clean again cannot clear
them, so the clean fails at once instead of spending its retries.
"""

from dataclasses import dataclass
import re


@dataclass(frozen=True)
class ResponseCode:
    number: int
    name: str
    sentence: str
    retryable: bool = False


_KNOWN_CODES = (
    # Water
    ResponseCode(2106, 'CLEAN_TANK_EMPTY_REJECT',
                 'Clean-water tank is empty'),
    ResponseCode(2108, 'CLEAN_TANK_EMPTY_TERMINATE',
                 'Clean-water tank ran empty during the clean'),
    ResponseCode(2107, 'RECOVERY_TANK_FULL_REJECT',
                 'Dirty-water tank is full'),
    ResponseCode(2109, 'RECOVERY_TANK_FULL_TERMINATE',
                 'Dirty-water tank filled up during the clean'),
    # Robot handled or stopped by a person
    ResponseCode(3072, 'HANDLEBAR_HALL_REJECT', 'Handlebar is up'),
    ResponseCode(3130, 'HANDLEBAR_NOT_STOWED', 'Handlebar is up'),
    ResponseCode(3003, 'ESTOP_TRIGGERED_REJECT',
                 'Emergency stop is pressed'),
    ResponseCode(3007, 'BATTERY_CHARGING_REJECT',
                 'A manual charger is plugged into the robot'),
    ResponseCode(2241, 'CLEAN_STOP_APP',
                 'Clean was stopped from the LionsBot mobile app'),
    # Localisation and where the robot is standing
    ResponseCode(2304, 'LOCALISATION_NOT_DONE', 'Robot is not localised'),
    ResponseCode(3040, 'BAD_LOCALIZATION_DETECTED',
                 'Robot is badly localised'),
    ResponseCode(3136, 'LOST_LOCALIZATION_ERROR',
                 'Robot lost its localisation'),
    ResponseCode(3030, 'UNKNOWN_AREA',
                 'Robot is in an area its map does not know'),
    ResponseCode(3023, 'RZONE_REJECT', 'Robot is inside a restricted zone'),
    ResponseCode(3014, 'INSIDE_RZONE_TERMINATE',
                 'Robot entered a restricted zone'),
    ResponseCode(3021, 'EXTREME_TILT_REJECT', 'Robot is on too steep a slope'),
    ResponseCode(3022, 'EXTREME_TILT_TERMINATE',
                 'Robot reached too steep a slope'),
    ResponseCode(3024, 'NEGATIVE_OBSTACLE_REJECT',
                 'Robot is too close to steps, bright light or a reflective '
                 'surface'),
    ResponseCode(3004, 'BUMPER_TRIGGERED_REJECT',
                 'Bumper is pressed against an obstacle'),
    ResponseCode(3011, 'BUMPER_TRIGGERED_TERMINATE',
                 'Bumper hit an obstacle'),
    # Battery
    ResponseCode(3006, 'BATTERY_VOLTAGE_LOW_REJECT',
                 'Battery is critically low'),
    ResponseCode(3005, 'BATTERY_LEVEL_LOW_REJECT',
                 'Battery is too low to clean'),
    # Cleaning tools
    ResponseCode(3248, 'FLOORTOOL_MISSING_REJECT', 'Floor tool is not attached'),
    ResponseCode(3242, 'DUST_BAG_MISSING_REJECT', 'Dust bag is missing'),
    ResponseCode(3243, 'DUST_BAG_MISSING_TERMINATE', 'Dust bag is missing'),
    ResponseCode(3244, 'PRESSURE_SENSOR_LOW_REJECT',
                 'Vacuum pressure is too low'),
    ResponseCode(3246, 'PRESSURE_SENSOR_HIGH_REJECT',
                 'Vacuum pressure is too high'),
    ResponseCode(3241, 'CLEANING_TOOLS_ERROR_REJECT',
                 'Cleaning tools reported a fault'),
    ResponseCode(3252, 'MULTIPLE_REAR_FLOORTOOL_REJECT',
                 'More than one rear floor tool is attached'),
    ResponseCode(3253, 'MULTIPLE_REAR_FLOORTOOL_TERMINATE',
                 'More than one rear floor tool is attached'),
    ResponseCode(3258, 'UNKNOWN_REAR_FLOORTOOL_REJECT',
                 'Rear floor tool is not one this robot supports'),
    ResponseCode(3254, 'RFID_BOARD_MISSING_REJECT',
                 'Rear floor tool RFID is not detected'),
    ResponseCode(3256, 'RFID_MODULE_MISSING_REJECT',
                 'Rear floor tool RFID module is not detected'),
    ResponseCode(3257, 'RFID_MODULE_MISSING_TERMINATE',
                 'Rear floor tool RFID module is not detected'),
    # Faults that need a restart or a technician
    ResponseCode(3019, 'MOTOR_ERROR_REJECT', 'Drive motor reported a fault'),
    ResponseCode(3132, 'MOTORS_TOO_HOT', 'Motors are too hot'),
    ResponseCode(3074, 'PERCEPTION_DIAGNOSTICS_REJECT',
                 'LiDARs or cameras are blocked'),
    ResponseCode(3078, 'SONAR_DIAGNOSTICS_REJECT', 'Sonar reported a fault'),
    ResponseCode(3082, 'IR_SENSOR_ERROR_REJECT',
                 'Camera IR sensor reported a fault'),
    ResponseCode(3083, 'IR_SENSOR_ERROR_TERMINATE',
                 'Camera IR sensor reported a fault'),
    ResponseCode(3080, 'IMU_ERROR_REJECT', 'IMU reported a fault'),
    ResponseCode(3076, 'BALL_VALVE_OPEN_REJECT', 'Ball valve is open'),
    ResponseCode(3008, 'HEARTBEAT_REJECT',
                 'Robot reported an internal hardware fault'),
    ResponseCode(3026, 'IPS_ERROR_REJECT', 'Robot reported a power fault'),
    ResponseCode(3028, 'SYSTEM_STATUS_ERROR_REJECT',
                 'Robot reported a system fault'),
    ResponseCode(3260, 'RINSE_BOARD_MISSING_REJECT',
                 'Rinse board is not detected'),
    ResponseCode(3262, 'ECU_MISSING_REJECT', 'ECU is not detected'),
    ResponseCode(100, 'HARDWARE_FAULT_ENCOUNTERED',
                 'Robot reported an internal hardware fault'),
    ResponseCode(6201, 'ROBOT_UNACTIVATION_TIMEOUT',
                 'Robot has reached its cleaning limit and needs activating'),
    # Conditions that can clear by themselves, so a retry may succeed
    ResponseCode(3220, 'CLEANING_START_BLOCKED',
                 'Start point of the clean is blocked', retryable=True),
    ResponseCode(3009, 'FLOORTOOL_LOWERED_REJECT',
                 'Cleaning tools were still being lowered', retryable=True),
)

CODES_BY_NUMBER = {code.number: code for code in _KNOWN_CODES}
CODES_BY_NAME = {code.name: code for code in _KNOWN_CODES}

# `HC-06-2106-4-1`: the number the websocket sends is the third field.
_FULL_CODE = re.compile(r'^[A-Z]{2}-\d{2}-(\d{4})-\d-\d$')


def lookup(value) -> ResponseCode | None:
    """The known code for a websocket number, full code, or name, if any."""
    if isinstance(value, dict):
        value = value.get('code', value.get('name'))
    if isinstance(value, bool) or value is None:
        return None
    if isinstance(value, int):
        return CODES_BY_NUMBER.get(value)
    text = str(value).strip()
    if text.isdigit():
        return CODES_BY_NUMBER.get(int(text))
    match = _FULL_CODE.match(text)
    if match:
        return CODES_BY_NUMBER.get(int(match.group(1)))
    return CODES_BY_NAME.get(text.upper())


def _label(value) -> str:
    if isinstance(value, dict):
        value = value.get('code', value.get('name'))
    return str(value)


def describe(value) -> tuple[str, bool]:
    """A plain sentence for one code, and whether retrying might help.

    A code missing from the table is still named so an operator can look it
    up. It counts as not retryable when its name says the robot refused or
    ended the clean (`*_REJECT`, `*_TERMINATE`), and as retryable otherwise,
    which keeps the adapter's old retry behaviour for codes it cannot read.
    """
    code = lookup(value)
    if code is not None:
        return f'{code.sentence} (code {code.number})', code.retryable
    label = _label(value)
    retryable = not label.upper().endswith(('_REJECT', '_TERMINATE'))
    return f'Robot reported code {label}', retryable


@dataclass(frozen=True)
class CleanVerdict:
    cleaned: bool
    reason: str | None = None
    retryable: bool = True
    percentage: float | None = None


def _percentage(content: dict) -> float | None:
    try:
        return float(content.get('percentage'))
    except (TypeError, ValueError):
        return None


def judge_clean_end_status(
        content: dict | None,
        min_coverage_percent: float = 0.0,
        alert_codes=()) -> CleanVerdict:
    """Decide from a `clean_end_status` content whether the zone was cleaned.

    `alert_codes` are the codes on the robot's touchscreen status at the time,
    used to explain a failure whose end status carried no codes of its own.
    """
    content = content or {}
    percentage = _percentage(content)
    codes = list(content.get('response_codes') or [])
    if not codes:
        # Only codes the table knows, since the touchscreen also carries
        # informational ones such as "Robot is on the way".
        codes = [code for code in (alert_codes or ()) if lookup(code)]

    status = content.get('status')
    covered_enough = (
        min_coverage_percent <= 0 or
        (percentage is not None and percentage >= min_coverage_percent))
    if status is True and covered_enough:
        return CleanVerdict(cleaned=True, percentage=percentage)

    if codes:
        described = [describe(code) for code in codes]
        reason = '; '.join(sentence for sentence, _ in described)
        retryable = all(retryable for _, retryable in described)
    elif status is True:
        shown = 'an unknown share' if percentage is None else \
            f'only {percentage:g}%'
        reason = (
            f'the robot reported the clean finished but covered {shown} of '
            f'the zone (minimum {min_coverage_percent:g}%)')
        retryable = True
    else:
        shown = '' if percentage is None else \
            f' after covering {percentage:g}% of the zone'
        reason = f'the robot reported the clean failed{shown} without a reason'
        retryable = True

    return CleanVerdict(
        cleaned=False,
        reason=reason,
        retryable=retryable,
        percentage=percentage)
