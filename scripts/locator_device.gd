extends Node
class_name LocatorDevice

const BleTransportScript = preload("res://scripts/ble_transport.gd")
const CONFIG_SERVICE := "00000001-0000-1000-8000-00805f9b34fb"
const CONFIG_CHARACTERISTIC := "00000012-0000-1000-8000-00805f9b34fb"
const POSITION_SERVICE := "00000002-0000-1000-8000-00805f9b34fb"
const POSITION_CHARACTERISTIC := "00000011-0000-1000-8000-00805f9b34fb"

signal status_changed(message: String)
signal device_discovered(info: Dictionary)
signal scan_stopped
signal connected
signal disconnected
signal connection_failed(message: String)
signal stations_loaded(positions: Array[Vector3])
signal stations_verified(positions: Array[Vector3])
signal position_received(position: Vector3, raw_position: Vector3)
signal operation_failed(operation: String, message: String)

@export var filter_enabled := true

const KALMAN_MEASUREMENT_VARIANCE := 0.01
const KALMAN_ACCELERATION_VARIANCE := 4.0
const KALMAN_MIN_DELTA_SECONDS := 0.01
const KALMAN_MAX_DELTA_SECONDS := 0.50

var kalman_initialized := false
var kalman_last_update_usec := 0
var kalman_position := Vector3.ZERO
var kalman_velocity := Vector3.ZERO
var kalman_position_variance := Vector3.ONE
var kalman_position_velocity_covariance := Vector3.ZERO
var kalman_velocity_variance := Vector3.ONE

var _transport: Node
var _device: Object
var _connected := false
var _pending_action := ""
var _expected_positions: Array[Vector3] = []
var _write_station_index := 0

func _ready() -> void:
	_transport = BleTransportScript.new()
	_transport.status_changed.connect(func(message: String): status_changed.emit(message))
	_transport.device_discovered.connect(func(info: Dictionary): device_discovered.emit(info))
	_transport.scan_stopped.connect(func(): scan_stopped.emit())
	_transport.connection_started.connect(_on_connection_started)
	_transport.device_connected.connect(_on_connected)
	_transport.device_disconnected.connect(_on_disconnected)
	_transport.connection_failed.connect(_on_connection_failed)
	_transport.services_discovered.connect(_on_services_discovered)
	_transport.characteristic_notified.connect(_on_characteristic_notified)
	_transport.operation_failed.connect(_on_operation_failed)
	_transport.ble_error.connect(func(message: String): operation_failed.emit("bluetooth", message))
	add_child(_transport)

func scan() -> void:
	_transport.scan()

func connect_to_device(info: Dictionary) -> void:
	_transport.connect_to_device(info)

func disconnect_device() -> void:
	if _device != null:
		_device.call("disconnect")

func is_device_connected() -> bool:
	return _connected

func is_busy() -> bool:
	return not _pending_action.is_empty()

func read_stations() -> void:
	if not _require_idle("read_stations"):
		return
	_pending_action = "initial_read"
	_device.read_characteristic(CONFIG_SERVICE, CONFIG_CHARACTERISTIC)

func configure_stations(positions: Array[Vector3]) -> void:
	if not _require_idle("configure_stations"):
		return
	if positions.size() != 3:
		operation_failed.emit("configure_stations", "Exactly three stations are required.")
		return
	for position in positions:
		if not position.is_finite() or maxf(absf(position.x), maxf(absf(position.y), absf(position.z))) > 10000.0:
			operation_failed.emit("configure_stations", "Station coordinates must be finite and within 10000 meters.")
			return
	var station_2_relative := positions[1] - positions[0]
	var station_3_relative := positions[2] - positions[0]
	if absf(station_2_relative.x * station_3_relative.z - station_2_relative.z * station_3_relative.x) < 0.0001:
		operation_failed.emit("configure_stations", "Stations must form a non-collinear layout in the XZ plane.")
		return
	_expected_positions = positions.duplicate()
	_write_station_index = 0
	_write_next_station()

func start_position_updates() -> void:
	if not _require_idle("subscribe"):
		return
	_reset_position_filter()
	status_changed.emit("Subscribing to tag positions...")
	_device.subscribe_characteristic(POSITION_SERVICE, POSITION_CHARACTERISTIC)

func _require_idle(operation: String) -> bool:
	if not _connected or _device == null:
		operation_failed.emit(operation, "No connected locator device.")
		return false
	if is_busy():
		operation_failed.emit(operation, "Another station operation is in progress.")
		return false
	return true

func _on_connection_started(device: Object) -> void:
	_device = device
	_device.characteristic_read.connect(_on_characteristic_read)
	_device.characteristic_written.connect(_on_characteristic_written)

func _on_connected() -> void:
	_connected = true
	_reset_position_filter()
	status_changed.emit("Connected. Discovering tag services...")
	connected.emit()
	_device.discover_services()

func _on_connection_failed(message: String) -> void:
	_connected = false
	_device = null
	_pending_action = ""
	_reset_position_filter()
	connection_failed.emit(message)

func _on_disconnected() -> void:
	_connected = false
	_device = null
	_pending_action = ""
	_expected_positions.clear()
	_reset_position_filter()
	disconnected.emit()

func _on_services_discovered(services: Array) -> void:
	if not _has_characteristic(services, CONFIG_SERVICE, CONFIG_CHARACTERISTIC) or not _has_characteristic(services, POSITION_SERVICE, POSITION_CHARACTERISTIC):
		operation_failed.emit("services", "The device does not expose the required locator characteristics.")
		return
	read_stations()

func _has_characteristic(services: Array, service_uuid: String, characteristic_uuid: String) -> bool:
	for service in services:
		if str(service.get("uuid", "")).to_lower() != service_uuid:
			continue
		for characteristic in service.get("characteristics", []):
			if str(characteristic.get("uuid", "")).to_lower() == characteristic_uuid:
				return true
	return false

func _on_characteristic_read(characteristic_uuid: String, data: PackedByteArray) -> void:
	if characteristic_uuid.to_lower() != CONFIG_CHARACTERISTIC:
		return
	var parsed := _parse_station_data(data)
	if _pending_action == "initial_read":
		_pending_action = ""
		if parsed.is_empty():
			operation_failed.emit("initial_read", "Could not read all station coordinates.")
		else:
			stations_loaded.emit(parsed)
	elif _pending_action == "verify_read":
		_pending_action = ""
		if parsed.is_empty() or parsed[_write_station_index].distance_to(_expected_positions[_write_station_index]) > 0.00001:
			operation_failed.emit("verify_read", "Read-back mismatch for Station %d." % (_write_station_index + 1))
			return
		_write_station_index += 1
		_write_next_station()

func _write_next_station() -> void:
	if _write_station_index >= _expected_positions.size():
		_pending_action = ""
		stations_verified.emit(_expected_positions.duplicate())
		return
	var station := _expected_positions[_write_station_index]
	var payload := "%d,%s,%s,%s" % [_write_station_index + 1, String.num(station.x, 6), String.num(station.y, 6), String.num(station.z, 6)]
	_pending_action = "write"
	status_changed.emit("Writing Station %d..." % (_write_station_index + 1))
	_device.write_characteristic(CONFIG_SERVICE, CONFIG_CHARACTERISTIC, payload.to_utf8_buffer(), true)

func _on_characteristic_written(characteristic_uuid: String) -> void:
	if characteristic_uuid.to_lower() != CONFIG_CHARACTERISTIC or _pending_action != "write":
		return
	_pending_action = "verify_read"
	status_changed.emit("Reading Station %d back..." % (_write_station_index + 1))
	_device.read_characteristic(CONFIG_SERVICE, CONFIG_CHARACTERISTIC)

func _on_operation_failed(operation: String, message: String) -> void:
	var failed_action := _pending_action if is_busy() else operation
	_pending_action = ""
	operation_failed.emit(failed_action, message)

func _on_characteristic_notified(characteristic_uuid: String, data: PackedByteArray) -> void:
	if characteristic_uuid.to_lower() != POSITION_CHARACTERISTIC:
		return
	var values := data.get_string_from_utf8().strip_edges().split(",")
	if values.size() != 3:
		operation_failed.emit("position_parse", "Expected x,y,z position data.")
		return
	for value in values:
		if not value.is_valid_float():
			operation_failed.emit("position_parse", "Invalid position coordinate.")
			return
	var raw_position := Vector3(values[0].to_float(), values[1].to_float(), values[2].to_float())
	if not raw_position.is_finite():
		operation_failed.emit("position_parse", "Position contains non-finite coordinates.")
		return
	var position := _filter_uwb_position(raw_position)
	position_received.emit(position if filter_enabled else raw_position, raw_position)

func _parse_station_data(data: PackedByteArray) -> Array[Vector3]:
	var text := data.get_string_from_utf8().strip_edges()
	var parsed: Array[Vector3] = []
	var found: Dictionary = {}
	for line in text.split("\n", false):
		var fields := line.strip_edges().split(",")
		if fields.size() != 4 or not fields[0].is_valid_int():
			return []
		var station_id := fields[0].to_int()
		if station_id < 1 or station_id > 3:
			return []
		var coordinates := Vector3.ZERO
		for field_index in range(1, 4):
			if not fields[field_index].is_valid_float():
				return []
			var coordinate := fields[field_index].to_float()
			if not is_finite(coordinate):
				return []
			coordinates[field_index - 1] = coordinate
		found[station_id] = coordinates
	if found.size() != 3:
		return []
	for station_id in range(1, 4):
		if not found.has(station_id):
			return []
		parsed.append(found[station_id])
	return parsed

func _filter_uwb_position(measured_position: Vector3) -> Vector3:
	var now_usec := Time.get_ticks_usec()
	if not kalman_initialized:
		kalman_initialized = true
		kalman_last_update_usec = now_usec
		kalman_position = measured_position
		kalman_velocity = Vector3.ZERO
		kalman_position_variance = Vector3(KALMAN_MEASUREMENT_VARIANCE, KALMAN_MEASUREMENT_VARIANCE, KALMAN_MEASUREMENT_VARIANCE)
		kalman_position_velocity_covariance = Vector3.ZERO
		kalman_velocity_variance = Vector3(9.0, 9.0, 9.0)
		return kalman_position
	var delta_seconds := clampf(float(now_usec - kalman_last_update_usec) / 1000000.0, KALMAN_MIN_DELTA_SECONDS, KALMAN_MAX_DELTA_SECONDS)
	kalman_last_update_usec = now_usec
	var delta_squared := delta_seconds * delta_seconds
	var delta_cubed := delta_squared * delta_seconds
	var delta_fourth := delta_squared * delta_squared
	for axis in 3:
		var predicted_position := kalman_position[axis] + kalman_velocity[axis] * delta_seconds
		var predicted_position_variance := kalman_position_variance[axis] + 2.0 * delta_seconds * kalman_position_velocity_covariance[axis] + delta_squared * kalman_velocity_variance[axis]
		var predicted_position_velocity_covariance := kalman_position_velocity_covariance[axis] + delta_seconds * kalman_velocity_variance[axis]
		var predicted_velocity_variance := kalman_velocity_variance[axis]
		predicted_position_variance += 0.25 * delta_fourth * KALMAN_ACCELERATION_VARIANCE
		predicted_position_velocity_covariance += 0.5 * delta_cubed * KALMAN_ACCELERATION_VARIANCE
		predicted_velocity_variance += delta_squared * KALMAN_ACCELERATION_VARIANCE
		var innovation_variance := maxf(predicted_position_variance + KALMAN_MEASUREMENT_VARIANCE, 0.000001)
		var position_gain := predicted_position_variance / innovation_variance
		var velocity_gain := predicted_position_velocity_covariance / innovation_variance
		var innovation := measured_position[axis] - predicted_position
		kalman_position[axis] = predicted_position + position_gain * innovation
		kalman_velocity[axis] = kalman_velocity[axis] + velocity_gain * innovation
		kalman_position_variance[axis] = maxf((1.0 - position_gain) * predicted_position_variance, 0.000001)
		kalman_position_velocity_covariance[axis] = (1.0 - position_gain) * predicted_position_velocity_covariance
		kalman_velocity_variance[axis] = maxf(predicted_velocity_variance - velocity_gain * predicted_position_velocity_covariance, 0.000001)
	return kalman_position

func _reset_position_filter() -> void:
	kalman_initialized = false
	kalman_last_update_usec = 0
	kalman_position = Vector3.ZERO
	kalman_velocity = Vector3.ZERO
	kalman_position_variance = Vector3.ONE
	kalman_position_velocity_covariance = Vector3.ZERO
	kalman_velocity_variance = Vector3.ONE