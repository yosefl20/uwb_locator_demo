extends Node
class_name BleTransport

signal status_changed(text: String)
signal device_discovered(device_info: Dictionary)
signal scan_stopped
signal connection_started(device)
signal device_connected
signal device_disconnected
signal connection_failed(error: String)
signal services_discovered(services: Array)
signal characteristic_notified(char_uuid: String, data: PackedByteArray)
signal operation_failed(operation: String, error: String)
signal ble_event(event: Dictionary)
signal ble_error(message: String)

@export var device_name_prefix: String = "SCMotion_"
@export var services_uuid: Array[String] = [
	"00000001-0000-1000-8000-00805f9b34fb",
	"00000002-0000-1000-8000-00805f9b34fb"
]

@export var manager_class: StringName = &"BluetoothManager"
var manager = null
var device = null
var initializing = false
var scanning = false
var connecting = false
var scan_failed = false
var requesting_permissions = false
var matching_addresses: Array = []

func scan() -> void:
	if initializing or scanning or connecting:
		return
	if device != null and device.is_connected():
		return
	initializing = true
	status_changed.emit("正在检查蓝牙权限…")
	if manager == null:
		manager = _create_manager()
		if manager == null:
			initializing = false
			status_changed.emit("蓝牙不可用：扩展未加载")
			return
		manager.adapter_initialized.connect(_on_adapter_initialized)
		manager.device_discovered.connect(_on_device_discovered)
		manager.device_updated.connect(_on_device_discovered)
		manager.scan_stopped.connect(_on_scan_stopped)
		manager.error_occurred.connect(_on_ble_error)
		manager.ble_event.connect(_on_manager_ble_event)
		add_child(manager)
	status_changed.emit("正在读取蓝牙授权状态…")
	if not _has_permissions():
		if not get_tree().on_request_permissions_result.is_connected(_on_permission_result):
			get_tree().on_request_permissions_result.connect(_on_permission_result)
		requesting_permissions = true
		initializing = false
		status_changed.emit("等待蓝牙权限授权，请完成授权后重试连接")
		var already_granted := OS.request_permissions()
		print("BLE permissions: request already_granted=", already_granted)
		if already_granted:
			_finish_permission_request.call_deferred()
		return
	requesting_permissions = false
	if manager.is_initialized():
		initializing = false
		_start_scan()
	else:
		status_changed.emit("正在初始化蓝牙…")
		manager.initialize()

func connect_to_device(info: Dictionary) -> void:
	if connecting or (device != null and device.is_connected()):
		return
	device = manager.connect_device(info.get("address"))
	if device == null:
		status_changed.emit("连接失败：无法创建设备句柄")
		push_error("无法创建设备句柄: " + str(info.get("address")))
		return
	device.connected.connect(_on_device_connected)
	device.disconnected.connect(_on_device_disconnected)
	device.connection_failed.connect(_on_connection_failed)
	device.services_discovered.connect(_on_services_discovered)
	device.characteristic_notified.connect(_on_characteristic_notified)
	device.operation_failed.connect(_on_device_operation_failed)
	device.ble_event.connect(_on_device_ble_event)
	connecting = true
	status_changed.emit("正在连接设备…")
	connection_started.emit(device)
	device.connect_async()

func _create_manager():
	if not ClassDB.class_exists(manager_class):
		push_error("未找到 %s，请检查所选 BLE 扩展是否已加载" % manager_class)
		return null
	var instance = ClassDB.instantiate(manager_class)
	if not instance is Node:
		push_error("BLE 管理器必须是支持 GDBLE API 的 Node: " + str(manager_class))
		return null
	return instance

func _on_device_discovered(info: Dictionary) -> void:
	device_discovered.emit(info)
	var device_name = info.get("name", "Unknown")
	var address = info.get("address")
	var advertised_services: Array = []
	for uuid in info.get("services", []):
		advertised_services.append(str(uuid).to_lower())
	var configured_services: Array[String] = []
	for uuid in services_uuid:
		configured_services.append(uuid.to_lower())
	if (device_name and device_name.find(device_name_prefix) == 0) or (configured_services.size() >= 2 and configured_services[0] in advertised_services and configured_services[1] in advertised_services):
		if not matching_addresses.has(address):
			matching_addresses.append(address)

func _on_scan_stopped() -> void:
	scanning = false
	scan_stopped.emit()

func _on_device_connected() -> void:
	connecting = false
	device_connected.emit()

func _on_device_disconnected() -> void:
	connecting = false
	device_disconnected.emit()

func _on_connection_failed(error: String) -> void:
	connecting = false
	connection_failed.emit(error)

func _on_services_discovered(services: Array) -> void:
	services_discovered.emit(services)

func _on_characteristic_notified(char_uuid: String, data: PackedByteArray) -> void:
	characteristic_notified.emit(char_uuid, data)

func _on_device_operation_failed(operation: String, error: String) -> void:
	operation_failed.emit(operation, error)

func _on_device_ble_event(event: Dictionary) -> void:
	ble_event.emit(event)

func _on_adapter_initialized(success: bool, error: String) -> void:
	initializing = false
	if success:
		_start_scan()
	else:
		status_changed.emit("蓝牙初始化失败：" + error)
		push_error("蓝牙初始化失败: " + error)

func _start_scan() -> void:
	matching_addresses.clear()
	scan_failed = false
	scanning = true
	status_changed.emit("正在扫描设备…")
	manager.start_scan(4.0)

func _on_manager_ble_event(event: Dictionary) -> void:
	if event.get("operation") == &"scan" and event.get("terminal", false) and event.get("phase") != &"succeeded":
		scan_failed = true
		scanning = false
		status_changed.emit("扫描失败")

func _on_ble_error(message: String) -> void:
	ble_error.emit(message)

func _has_permissions() -> bool:
	if OS.get_name() != "Android":
		return true
	var android_version = JavaClassWrapper.wrap("android.os.Build$VERSION")
	if android_version == null:
		return false
	var api_level: int = android_version.SDK_INT
	var required := PackedStringArray()
	if api_level >= 31:
		required = PackedStringArray(["BLUETOOTH_SCAN", "BLUETOOTH_CONNECT"])
	elif api_level >= 23:
		required = PackedStringArray(["ACCESS_FINE_LOCATION"])
	var granted = OS.get_granted_permissions()
	print("BLE permissions: SDK=", api_level, " required=", required, " granted=", granted)
	for permission in required:
		if not granted.has(permission) and not granted.has("android.permission." + permission):
			print("BLE permissions: missing=", permission)
			return false
	return true

func _on_permission_result(permission: String, granted: bool) -> void:
	print("BLE permissions: result permission=", permission, " granted=", granted)
	if requesting_permissions:
		_finish_permission_request.call_deferred()

func _finish_permission_request() -> void:
	if not requesting_permissions:
		return
	if _has_permissions():
		requesting_permissions = false
		scan()
	else:
		status_changed.emit("蓝牙权限未授予，请授权后重试")
