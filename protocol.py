import json


def build_sensor_payload(data, robot_id, timestamp_ms, position):
    """Validate and enrich one Arduino sensor object for MQTT publishing."""
    if not isinstance(data, dict):
        raise ValueError("센서 payload 최상위 값은 JSON 객체여야 합니다.")
    if not isinstance(position, dict):
        raise ValueError("position은 객체여야 합니다.")

    sensor_data = dict(data)
    # Keep the physical DHT sample age separate from this frame's Pi receipt
    # timestamp. Never turn an absent legacy age into a new zero-age sample.
    for key in ("dht11", "environment"):
        environment = sensor_data.get(key)
        if not isinstance(environment, dict):
            continue
        environment = dict(environment)
        sensor_data[key] = environment
        if "sampleAgeMs" not in environment:
            continue
        age = environment["sampleAgeMs"]
        if age is None:
            continue  # Legacy/unknown age stays unknown for downstream scoring.
        valid_age = isinstance(age, int) and not isinstance(age, bool) and 0 <= age <= 5000
        values = ((environment.get("temperature"), -50, 100),
                  (environment.get("humidity"), 0, 100))
        valid_pair = all(isinstance(value, (int, float)) and not isinstance(value, bool)
                         and minimum <= value <= maximum
                         for value, minimum, maximum in values)
        if not valid_age or not valid_pair:
            environment.update(temperature=None, humidity=None, sampleAgeMs=None)
    sensor_data["robotId"] = robot_id
    sensor_data["timestamp"] = timestamp_ms
    sensor_data["position"] = {
        "posX": position.get("posX"),
        "posY": position.get("posY"),
        "heading": position.get("heading"),
    }
    raw_gyro = sensor_data.get("gyro")
    gyro = dict(raw_gyro) if isinstance(raw_gyro, dict) else {}
    gyro["speed"] = position.get("speed")
    sensor_data["gyro"] = gyro
    return sensor_data


def should_attempt_person_alert(now, last_success, last_attempt, cooldown, retry_interval):
    """Return True only when success cooldown and failure retry delay both elapsed."""
    return (now - last_success >= cooldown
            and now - last_attempt >= retry_interval)


def extract_command(payload):
    """Return (command, issued_at) only for timestamped JSON commands."""
    envelope = extract_command_envelope(payload)
    return envelope["command"], envelope["issuedAt"]


def extract_command_envelope(payload):
    """Return validated command correlation fields without normalizing the gait."""
    try:
        data = json.loads(payload)
    except (json.JSONDecodeError, TypeError):
        return {"command": None, "issuedAt": None, "commandId": None}

    if not isinstance(data, dict):
        return {"command": None, "issuedAt": None, "commandId": None}
    issued_at = data.get("issuedAt")
    if not isinstance(issued_at, int) or isinstance(issued_at, bool):
        return {"command": None, "issuedAt": None, "commandId": None}
    command_id = data.get("commandId")
    if command_id is not None and (not isinstance(command_id, str)
                                   or not 1 <= len(command_id) <= 128):
        return {"command": None, "issuedAt": None, "commandId": None}
    for key in ("gait", "command", "action", "direction"):
        if key in data:
            return {
                "command": data[key],
                "issuedAt": issued_at,
                "commandId": command_id,
            }
    return {"command": None, "issuedAt": issued_at, "commandId": command_id}
