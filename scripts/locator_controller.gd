extends Node3D

# BLE 传输层脚本引用
const BleTransportScript = preload("res://scripts/ble_transport.gd")
# 基站配置服务与特征 UUID（16-bit 标准扩展格式）
const CONFIG_SERVICE := "00000001-0000-1000-8000-00805f9b34fb"
const CONFIG_CHARACTERISTIC := "00000012-0000-1000-8000-00805f9b34fb"
# 标签实时位置服务与特征 UUID
const POSITION_SERVICE := "00000002-0000-1000-8000-00805f9b34fb"
const POSITION_CHARACTERISTIC := "00000011-0000-1000-8000-00805f9b34fb"
# 3 个基站的默认坐标（单位：米），基站 1 默认在原点
const DEFAULT_STATIONS: Array[Vector3] = [Vector3.ZERO, Vector3(1, 0, 0), Vector3(0, 0, 1)]
# 基站坐标系相对 Godot 世界坐标系的偏航角（绕 Y 轴旋转）
const INITIAL_STATION_YAW := 0.0
const STATION_YAW_SMOOTHING := 0.20
const ALIGNMENT_MAX_SAMPLES := 60
const ALIGNMENT_MIN_SAMPLES := 6
const ALIGNMENT_SAMPLE_DISTANCE := 0.15
const ALIGNMENT_MIN_SPREAD := 0.35
const ALIGNMENT_MAX_ERROR := 0.25
const REMEMBERED_DEVICES_PATH := "user://locator_devices.cfg"
const REMEMBERED_DEVICES_SECTION := "ble"
const REMEMBERED_DEVICES_KEY := "addresses"
# 基站整体平移对齐时的线性插值平滑系数（0~1，越小越平滑）
const STATION_TRANSLATION_SMOOTHING := 0.20
# UWB 标签位置卡尔曼滤波参数；测量噪声越大越平滑，加速度噪声越大越跟手
const KALMAN_MEASUREMENT_VARIANCE := 0.01
const KALMAN_ACCELERATION_VARIANCE := 4.0
const KALMAN_MIN_DELTA_SECONDS := 0.01
const KALMAN_MAX_DELTA_SECONDS := 0.50

# --- UI 面板与控件引用 ---
@onready var scan_panel: Control = $UI/Root/ScanPanel
@onready var setup_panel: Control = $UI/Root/SetupPanel
@onready var connected_panel: Control = $UI/Root/ConnectedPanel
@onready var device_list: ItemList = $UI/Root/ScanPanel/Margin/Content/DeviceList
@onready var scan_status: Label = $UI/Root/ScanPanel/Margin/Content/Status
@onready var scan_button: Button = $UI/Root/ScanPanel/Margin/Content/Actions/ScanButton
@onready var connect_button: Button = $UI/Root/ScanPanel/Margin/Content/Actions/ConnectButton
@onready var setup_status: Label = $UI/Root/SetupPanel/Margin/Content/Status
@onready var setup_device_name: Label = $UI/Root/SetupPanel/Margin/Content/DeviceName
@onready var position_label: Label = $UI/Root/ConnectedPanel/Margin/Content/Position
@onready var connection_status: Label = $UI/Root/ConnectedPanel/Margin/Content/ConnectionStatus

# --- XR 与世界空间 UI 节点引用 ---
@onready var xr_camera: XRCamera3D = $XROrigin3D/XRCamera3D
@onready var xr_origin: XROrigin3D = $XROrigin3D
@onready var right_hand: XRController3D = $XROrigin3D/RightHand
@onready var xr_pointer: ColorRect = $UI/Root/XRPointer # XR 手柄射线落点指示光标
@onready var ui_viewport: SubViewport = $UI # 承载 2D UI 的离屏视口
@onready var ui_plane: MeshInstance3D = $UIPlane # XR 模式下显示 UI 的 3D 平面
@onready var ui_root: Control = $UI/Root # UI 根节点

# --- 运行时状态变量 ---
var ble_transport: Node # BLE 管理器节点实例
var ble_device: Object # 当前连接中的 BLE 设备对象
var devices_by_address: Dictionary = {} # 已扫描到的设备字典（key: MAC/地址, value: 设备信息）
var device_addresses: Array[String] = [] # 与列表项一一对应的设备地址数组
var remembered_device_addresses: Array[String] = [] # 曾经成功连接过的设备地址，按最近使用顺序排列
var auto_connect_started := false
var pending_device_address := ""
var station_positions: Array[Vector3] = DEFAULT_STATIONS.duplicate() # 当前生效或正在编辑的基站坐标
var expected_positions: Array[Vector3] = [] # 点击应用后准备写入并回读校验的目标基站坐标
var pending_action := "" # 当前正在进行的异步 BLE 操作（"initial_read" / "write" / "verify_read"）
var write_station_index := 0 # 当前正在写入/校验的基站索引（0~2）
var scanning := false # 是否正在扫描 BLE 设备
var trigger_down := false # 右手扳机键上一帧是否按下
var latest_uwb_position_text := "waiting" # 最新收到的 UWB 标签坐标文本
var kalman_initialized := false
var kalman_last_update_usec := 0
var kalman_position := Vector3.ZERO
var kalman_velocity := Vector3.ZERO
var kalman_position_variance := Vector3.ONE
var kalman_position_velocity_covariance := Vector3.ZERO
var kalman_velocity_variance := Vector3.ONE
var station_translation := Vector3.ZERO # 基站标记组在 Godot 世界中的平移量
var has_station_translation := false # 是否已经完成过首次基站平移对齐
var station_yaw := INITIAL_STATION_YAW
var alignment_tag_samples: Array[Vector2] = []
var alignment_head_samples: Array[Vector2] = []
var alignment_status := "collecting"
var passthrough_status := "MR unavailable"
var coordinate_editor: ColorRect
var coordinate_field: LineEdit
var coordinate_value: Label
var coordinate_replace := true


# 场景初始化：绑定视口贴图、启用 OpenXR、连接 UI 信号并启动首次 BLE 扫描
func _ready() -> void:
	_load_remembered_devices()
	# 将 SubViewport 渲染画面绑定到 3D UI 平面的材质上
	var ui_material := ui_plane.mesh.material as StandardMaterial3D
	ui_material.albedo_texture = ui_viewport.get_texture()

	# 检测并初始化 OpenXR；若成功启用 XR，关闭垂直同步并切换视口到 XR 模式
	var xr_interface := XRServer.find_interface("OpenXR")
	if xr_interface and xr_interface.is_initialized():
		DisplayServer.window_set_vsync_mode(DisplayServer.VSYNC_DISABLED)
		get_viewport().use_xr = true
		_configure_passthrough(xr_interface)

	# 连接各界面按钮及手柄、设备列表信号
	$UI/Root/ScanPanel/Margin/Content/Actions/ScanButton.pressed.connect(_on_scan_pressed)
	$UI/Root/ScanPanel/Margin/Content/Actions/ConnectButton.pressed.connect(_on_connect_pressed)
	$UI/Root/SetupPanel/Margin/Content/Actions/ApplyButton.pressed.connect(_on_apply_pressed)
	$UI/Root/SetupPanel/Margin/Content/Actions/CancelButton.pressed.connect(_on_cancel_setup_pressed)
	$UI/Root/ConnectedPanel/Margin/Content/DisconnectButton.pressed.connect(_on_disconnect_pressed)
	$UI/Root/DeviceSettingsButton.pressed.connect(_open_device_settings)
	$UI/Root/CloseButton.pressed.connect(_close_device_ui)
	right_hand.button_pressed.connect(_on_controller_button_pressed)
	device_list.item_selected.connect(_on_device_selected)

	# 确保 XR 指针位于 UI 最上层；非 XR 模式则切换为普通 2D 屏幕 UI
	xr_pointer.move_to_front()
	if not get_viewport().use_xr:
		_configure_screen_ui()
	elif OS.get_name() == "Android":
		for station_index in range(3):
			for axis in ["X", "Y", "Z"]:
				var field: LineEdit = ui_root.get_node("SetupPanel/Margin/Content/Station%dRow/%s" % [station_index + 1, axis])
				field.virtual_keyboard_enabled = false
				field.focus_entered.connect(_edit_station_coordinate.bind(field, station_index + 1, axis), CONNECT_DEFERRED)

	print("Locator environment: os=", OS.get_name(), " xr=", get_viewport().use_xr, " pixel_ble=", OS.has_feature("ble_mobile"))

	# 创建并挂载 BLE 传输节点，订阅所有扫描、连接、服务与特征事件
	ble_transport = BleTransportScript.new()
	ble_transport.status_changed.connect(_on_ble_status_changed)
	ble_transport.device_discovered.connect(_on_device_discovered)
	ble_transport.scan_stopped.connect(_on_scan_stopped)
	ble_transport.connection_started.connect(_on_connection_started)
	ble_transport.device_connected.connect(_on_device_connected)
	ble_transport.device_disconnected.connect(_on_device_disconnected)
	ble_transport.connection_failed.connect(_on_connection_failed)
	ble_transport.services_discovered.connect(_on_services_discovered)
	ble_transport.characteristic_notified.connect(_on_characteristic_notified)
	ble_transport.operation_failed.connect(_on_device_operation_failed)
	ble_transport.ble_error.connect(_on_bluetooth_error)
	add_child(ble_transport)

	# 进入场景后自动开始扫描设备
	ble_transport.scan()


func _configure_passthrough(xr_interface: XRInterface) -> void:
	var blend_modes := xr_interface.get_supported_environment_blend_modes()
	print("Locator OpenXR blend modes: ", blend_modes)
	if XRInterface.XR_ENV_BLEND_MODE_ALPHA_BLEND in blend_modes:
		if xr_interface.set_environment_blend_mode(XRInterface.XR_ENV_BLEND_MODE_ALPHA_BLEND):
			get_viewport().transparent_bg = true
			$Floor.hide()
			passthrough_status = "MR passthrough"
			print("Locator MR passthrough enabled")
			return
	$UI/Root/ScanPanel/Margin/Content/Title.text = "MR unavailable"
	push_warning("Locator MR passthrough unavailable; OpenXR runtime does not support or could not enable alpha blending.")


# 转发 BLE 底层状态提示到扫描状态栏
func _on_ble_status_changed(message: String) -> void:
	_set_scan_status(message)


# 非 XR 模式下配置 2D 屏幕 UI：隐藏 3D 面板与关闭按钮，并将 UI 移入 CanvasLayer
func _configure_screen_ui() -> void:
	ui_plane.hide()
	$UI/Root/CloseButton.hide()
	$UI/Root/ScanPanel/Margin/Content/Title.text = "Locator BLE"

	var screen_layer := CanvasLayer.new()
	add_child(screen_layer)
	ui_root.reparent(screen_layer)

	get_window().content_scale_size = Vector2i(1200, 800)
	get_window().content_scale_mode = Window.CONTENT_SCALE_MODE_CANVAS_ITEMS
	get_window().content_scale_aspect = Window.CONTENT_SCALE_ASPECT_KEEP
	Input.emulate_mouse_from_touch = true

	if OS.get_name() == "Android":
		DisplayServer.screen_set_orientation(DisplayServer.SCREEN_LANDSCAPE)


# 每帧更新（仅 XR 模式）：刷新坐标调试信息、跟随头部调整 UI 位置，并处理右手射线交互
func _process(_delta: float) -> void:
	if not xr_camera.get_viewport().use_xr:
		return

	_update_coordinate_debug()
	_position_device_ui()

	# UI 隐藏或右手无追踪数据时释放指针并退出
	if not ui_plane.visible or not right_hand.get_has_tracking_data():
		_release_pointer()
		return

	# 计算右手射线方向（-Z 为前方）与 UI 平面的交点
	var direction := -right_hand.global_basis.z.normalized()
	var plane_normal := ui_plane.global_basis.z.normalized()
	var plane_position := ui_plane.global_position
	var denominator := direction.dot(plane_normal)
	if absf(denominator) < 0.0001: # 射线与平面近乎平行，无有效交点
		_release_pointer()
		return

	var distance := (plane_position - right_hand.global_position).dot(plane_normal) / denominator
	if distance <= 0.0: # 交点位于手柄后方
		_release_pointer()
		return

	# 将世界空间交点转换为 UI 平面局部坐标，再映射到 SubViewport 像素坐标
	var world_hit := right_hand.global_position + direction * distance
	var local_hit := ui_plane.to_local(world_hit)
	var screen_position := Vector2((local_hit.x / 1.5 + 0.5) * 1200.0, (0.5 - local_hit.y) * 800.0)
	var viewport_rect := Rect2(Vector2.ZERO, Vector2(ui_viewport.size))
	if not viewport_rect.has_point(screen_position):
		_release_pointer()
		return

	# 更新指针位置并向 SubViewport 派发鼠标移动事件
	xr_pointer.position = screen_position - xr_pointer.custom_minimum_size * 0.5
	xr_pointer.show()
	var motion := InputEventMouseMotion.new()
	motion.position = screen_position
	motion.global_position = screen_position
	ui_viewport.push_input(motion)

	# 检测右手扳机键按下/抬起边沿，模拟鼠标左键点击
	var pressed := right_hand.is_button_pressed(&"trigger_click")
	if pressed != trigger_down:
		_send_pointer_button(pressed, screen_position)
		trigger_down = pressed


# 向 UI SubViewport 发送鼠标左键按下或释放事件
func _send_pointer_button(pressed: bool, position: Vector2) -> void:
	var event := InputEventMouseButton.new()
	event.button_index = MOUSE_BUTTON_LEFT
	event.pressed = pressed
	event.position = position
	event.global_position = position
	ui_viewport.push_input(event)


# 释放当前按下的虚拟鼠标按键并隐藏 XR 指针
func _release_pointer() -> void:
	if trigger_down:
		_send_pointer_button(false, xr_pointer.position + xr_pointer.custom_minimum_size * 0.5)
	trigger_down = false
	xr_pointer.hide()


# 将 3D UI 平面放置在 XR 相机前方固定距离处并对齐朝向
func _position_device_ui() -> void:
	ui_plane.global_transform = xr_camera.global_transform
	ui_plane.global_position -= xr_camera.global_basis.z * 1.5


# 手柄按键回调：按下 A/X 键时呼出并定位 3D UI 面板
func _on_controller_button_pressed(button: String) -> void:
	if button == "ax_button":
		ui_plane.show()
		_position_device_ui()


# 关闭 3D UI 面板并释放指针状态
func _close_device_ui() -> void:
	_release_pointer()
	ui_plane.hide()


# 打开设备设置：若已连接且处于已连接面板，则重新读取基站配置；否则回到扫描面板
func _open_device_settings() -> void:
	if not pending_action.is_empty() or setup_panel.visible:
		return
	if ble_device != null and connected_panel.visible:
		pending_action = "initial_read"
		ble_device.read_characteristic(CONFIG_SERVICE, CONFIG_CHARACTERISTIC)
	else:
		connected_panel.hide()
		setup_panel.hide()
		scan_panel.show()


# 点击“扫描”按钮：清空旧设备列表并重新启动 BLE 扫描
func _on_scan_pressed() -> void:
	if ble_transport == null:
		return
	devices_by_address.clear()
	device_addresses.clear()
	device_list.clear()
	auto_connect_started = false
	connect_button.disabled = true
	scanning = true
	scan_button.text = "Scanning..."
	ble_transport.scan()


# BLE 扫描停止回调：恢复按钮状态并更新提示文案
func _on_scan_stopped() -> void:
	scanning = false
	scan_button.text = "Rescan"
	if auto_connect_started:
		return
	if devices_by_address.is_empty():
		_set_scan_status("No supported tags found. Check power and try again.")
	else:
		_set_scan_status("Select a tag from the list to connect.")


# 发现 BLE 设备回调：记录设备信息并刷新可选列表
func _on_device_discovered(info: Dictionary) -> void:
	var name := str(info.get("name", ""))
	print(name)
	# 如需按设备名称过滤标签，可取消下方注释
	#if name != "RYUW_LOCATOR_01" and name != "RYUW_LOCATOR_02":
		#return
	var address := str(info.get("address", ""))
	if address.is_empty():
		return
	devices_by_address[address] = info
	_refresh_device_list()
	_try_auto_connect(info)
	if not auto_connect_started:
		_set_scan_status("Found %d supported tag(s). Select one to connect." % devices_by_address.size())


func _try_auto_connect(info: Dictionary) -> void:
	if auto_connect_started or not pending_device_address.is_empty():
		return
	var address := str(info.get("address", ""))
	if address.is_empty() or not remembered_device_addresses.has(address):
		return
	auto_connect_started = true
	pending_device_address = address
	_setup_and_connect(info, true)


func _setup_and_connect(info: Dictionary, automatic: bool) -> void:
	var address := str(info.get("address", ""))
	if address.is_empty() or ble_transport == null:
		return
	pending_device_address = address
	setup_device_name.text = "%s    %s\nPairing passkey: 123456 if requested" % [str(info.get("name", "Tag")), address]
	ble_transport.connect_to_device(info)
	_set_scan_status(("Reconnecting to %s..." if automatic else "Connecting to %s...") % str(info.get("name", "tag")))
	connect_button.disabled = true


func _load_remembered_devices() -> void:
	var config := ConfigFile.new()
	if config.load(REMEMBERED_DEVICES_PATH) != OK:
		return
	for address in config.get_value(REMEMBERED_DEVICES_SECTION, REMEMBERED_DEVICES_KEY, []):
		var normalized_address := str(address)
		if not normalized_address.is_empty() and not remembered_device_addresses.has(normalized_address):
			remembered_device_addresses.append(normalized_address)


func _remember_device(address: String) -> void:
	if address.is_empty():
		return
	remembered_device_addresses.erase(address)
	remembered_device_addresses.push_front(address)
	var config := ConfigFile.new()
	config.set_value(REMEMBERED_DEVICES_SECTION, REMEMBERED_DEVICES_KEY, remembered_device_addresses)
	config.save(REMEMBERED_DEVICES_PATH)


# 根据 devices_by_address 重新渲染设备列表并保留原有选中项
func _refresh_device_list() -> void:
	var selected_address := ""
	var selected_items := device_list.get_selected_items()
	if not selected_items.is_empty():
		selected_address = str(device_list.get_item_metadata(selected_items[0]))

	device_list.clear()
	device_addresses.clear()
	for address in devices_by_address:
		var info: Dictionary = devices_by_address[address]
		var name := str(info.get("name", "Unknown tag"))
		var rssi = info.get("rssi")
		var signal_text := "RSSI unavailable" if rssi == null else "%d dBm" % int(rssi)
		var index := device_list.add_item("%s    %s\n%s" % [name, signal_text, address])
		device_list.set_item_metadata(index, address)
		device_addresses.append(address)
		if address == selected_address:
			device_list.select(index)


# 设备列表选择变更回调：根据是否有选中项启用或禁用“连接”按钮
func _on_device_selected(_index: int) -> void:
	connect_button.disabled = device_list.get_selected_items().is_empty()


# 点击“连接”按钮：发起与选中 BLE 标签的连接
func _on_connect_pressed() -> void:
	var selected_items := device_list.get_selected_items()
	if selected_items.is_empty() or ble_transport == null:
		return
	var address := str(device_list.get_item_metadata(selected_items[0]))
	var info: Dictionary = devices_by_address.get(address, {})
	_setup_and_connect(info, false)


# 连接流程开始回调：保存设备句柄并监听特征读/写完成信号
func _on_connection_started(device: Object) -> void:
	ble_device = device
	ble_device.characteristic_read.connect(_on_characteristic_read)
	ble_device.characteristic_written.connect(_on_characteristic_written)


# 设备连接成功回调：开始发现 GATT 服务
func _on_device_connected() -> void:
	_remember_device(pending_device_address)
	pending_device_address = ""
	_reset_position_filter()
	_set_scan_status("Connected. Discovering tag services...")
	ble_device.discover_services()


# 连接失败回调：清理设备引用并允许重新选择连接
func _on_connection_failed(error: String) -> void:
	_set_scan_status("Connection failed: " + error)
	ble_device = null
	pending_device_address = ""
	auto_connect_started = false
	connect_button.disabled = device_list.get_selected_items().is_empty()


# 服务发现完成回调：校验必需的配置与位置特征后读取现有基站坐标
func _on_services_discovered(services: Array) -> void:
	if not _has_characteristic(services, CONFIG_SERVICE, CONFIG_CHARACTERISTIC):
		_set_scan_status("The selected device does not expose the station configuration characteristic.")
		return
	if not _has_characteristic(services, POSITION_SERVICE, POSITION_CHARACTERISTIC):
		_set_scan_status("The selected device does not expose the tag position characteristic.")
		return
	pending_action = "initial_read"
	ble_device.read_characteristic(CONFIG_SERVICE, CONFIG_CHARACTERISTIC)
	_set_scan_status("Reading base station coordinates...")


# 检查服务列表中是否包含指定的服务 UUID 和特征 UUID
func _has_characteristic(services: Array, service_uuid: String, characteristic_uuid: String) -> bool:
	for service in services:
		if str(service.get("uuid", "")).to_lower() != service_uuid:
			continue
		for characteristic in service.get("characteristics", []):
			if str(characteristic.get("uuid", "")).to_lower() == characteristic_uuid:
				return true
	return false


# 特征读取完成回调：处理首次加载基站坐标，或写入后的回读校验
func _on_characteristic_read(characteristic_uuid: String, data: PackedByteArray) -> void:
	if characteristic_uuid.to_lower() != CONFIG_CHARACTERISTIC:
		return
	var parsed := _parse_station_data(data)

	if pending_action == "initial_read":
		pending_action = ""
		if parsed.is_empty():
			station_positions = DEFAULT_STATIONS.duplicate()
			_show_setup("Could not read all station coordinates. Showing firmware defaults; verify after writing.")
		else:
			station_positions = parsed
			var note := "Coordinates loaded from the tag."
			if station_positions[0].length() > 0.00001:
				note = "Tag origin is not zero; Station 1 will be corrected to (0, 0, 0)."
			_show_setup(note)
	elif pending_action == "verify_read":
		pending_action = ""
		# 验证回读坐标与预期写入坐标是否一致，一致则继续写下一个基站
		if parsed.is_empty() or not _positions_match(parsed[write_station_index], expected_positions[write_station_index]):
			setup_status.text = "Read-back mismatch for Station %d. Configuration is not confirmed." % (write_station_index + 1)
			return
		write_station_index += 1
		_write_next_station()


# 切换到基站设置面板并填充当前坐标值
func _show_setup(message: String) -> void:
	if get_viewport().use_xr:
		ui_plane.show()
		_position_device_ui()
	_set_scan_status("")
	scan_panel.hide()
	connected_panel.hide()
	setup_panel.show()
	_set_station_fields(0, station_positions[0])
	_set_station_fields(1, station_positions[1])
	_set_station_fields(2, station_positions[2])
	setup_status.text = message


# 将单个基站的 Vector3 坐标填入对应的 X/Y/Z 输入框
func _set_station_fields(station_index: int, position: Vector3) -> void:
	var row := "Station%dRow" % (station_index + 1)
	var content_path := "SetupPanel/Margin/Content/" + row
	ui_root.get_node(content_path + "/X").text = String.num(position.x, 6)
	ui_root.get_node(content_path + "/Y").text = String.num(position.y, 6)
	ui_root.get_node(content_path + "/Z").text = String.num(position.z, 6)


func _edit_station_coordinate(field: LineEdit, station_number: int, axis: String) -> void:
	field.release_focus()
	if is_instance_valid(coordinate_editor) or not setup_panel.visible:
		return
	coordinate_field = field
	coordinate_replace = true
	coordinate_editor = ColorRect.new()
	coordinate_editor.color = Color(0, 0, 0, 0.9)
	ui_root.add_child(coordinate_editor)
	coordinate_editor.set_anchors_and_offsets_preset(Control.PRESET_FULL_RECT)
	var layout := VBoxContainer.new()
	coordinate_editor.add_child(layout)
	layout.set_anchors_and_offsets_preset(Control.PRESET_CENTER)
	layout.offset_left = -240
	layout.offset_right = 240
	layout.offset_top = -310
	layout.offset_bottom = 310
	layout.add_theme_constant_override("separation", 12)
	var title := Label.new()
	title.text = "Station %d %s (m)" % [station_number, axis]
	title.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
	title.add_theme_font_size_override("font_size", 28)
	layout.add_child(title)
	coordinate_value = Label.new()
	coordinate_value.text = field.text
	coordinate_value.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
	coordinate_value.custom_minimum_size.y = 60
	coordinate_value.add_theme_font_size_override("font_size", 32)
	layout.add_child(coordinate_value)
	var keys := GridContainer.new()
	keys.columns = 3
	layout.add_child(keys)
	for key in ["1", "2", "3", "4", "5", "6", "7", "8", "9", "-", "0", ".", "Clear", "Delete", "Cancel"]:
		var button := Button.new()
		button.text = key
		button.custom_minimum_size = Vector2(152, 72)
		button.size_flags_horizontal = Control.SIZE_EXPAND_FILL
		button.focus_mode = Control.FOCUS_NONE
		button.pressed.connect(_on_coordinate_key.bind(key))
		keys.add_child(button)
	var confirm := Button.new()
	confirm.text = "OK"
	confirm.custom_minimum_size.y = 72
	confirm.focus_mode = Control.FOCUS_NONE
	confirm.pressed.connect(_on_coordinate_key.bind("OK"))
	layout.add_child(confirm)
	xr_pointer.move_to_front()


func _on_coordinate_key(key: String) -> void:
	if key == "Cancel":
		coordinate_editor.queue_free()
		return
	if key == "OK":
		var value := coordinate_value.text
		if not value.is_valid_float() or not is_finite(value.to_float()) or absf(value.to_float()) > 10000:
			return
		if is_instance_valid(coordinate_field) and setup_panel.visible:
			coordinate_field.text = value
		coordinate_editor.queue_free()
		return
	if key == "Clear":
		coordinate_value.text = ""
	elif key == "Delete":
		coordinate_value.text = coordinate_value.text.left(-1)
	else:
		if coordinate_replace:
			coordinate_value.text = ""
		if key == "-":
			coordinate_value.text = coordinate_value.text.trim_prefix("-") if coordinate_value.text.begins_with("-") else "-" + coordinate_value.text
		elif key == ".":
			if not coordinate_value.text.contains("."):
				coordinate_value.text += "."
		elif coordinate_value.text.length() < 14:
			coordinate_value.text += key
	coordinate_replace = false


# 从界面输入框读取单个基站的 X/Y/Z 浮点坐标
func _read_station_fields(station_index: int) -> Vector3:
	var row := "SetupPanel/Margin/Content/Station%dRow" % (station_index + 1)
	return Vector3(
		ui_root.get_node(row + "/X").text.to_float(),
		ui_root.get_node(row + "/Y").text.to_float(),
		ui_root.get_node(row + "/Z").text.to_float()
	)


# 点击“应用”按钮：校验输入合法性与 XZ 平面非共线性后，开始逐个写入基站坐标
func _on_apply_pressed() -> void:
	var position_1 := _read_station_fields(0)
	var position_2 := _read_station_fields(1)
	var position_3 := _read_station_fields(2)
	if not _station_row_is_valid(0) or not _station_row_is_valid(1) or not _station_row_is_valid(2):
		setup_status.text = "Enter finite decimal coordinates between -10000 and 10000 meters."
		return
	# 用基站 1 作为原点参考，检查三个基站在 XZ 平面上是否共线
	var station_2_relative := position_2 - position_1
	var station_3_relative := position_3 - position_1
	if absf(station_2_relative.x * station_3_relative.z - station_2_relative.z * station_3_relative.x) < 0.0001:
		setup_status.text = "Stations 1, 2 and 3 must form a non-collinear layout in the XZ plane."
		return

	expected_positions = [position_1, position_2, position_3]
	station_positions = expected_positions.duplicate()
	write_station_index = 0
	setup_status.text = "Writing coordinates and verifying each station..."
	_write_next_station()


# 校验指定基站行的 X/Y/Z 输入是否为 [-10000, 10000] 内的有限浮点数
func _station_row_is_valid(station_index: int) -> bool:
	var row := "SetupPanel/Margin/Content/Station%dRow" % (station_index + 1)
	for axis in ["X", "Y", "Z"]:
		var field: LineEdit = ui_root.get_node(row + "/" + axis)
		if not field.text.is_valid_float():
			return false
		var coordinate := field.text.to_float()
		if not is_finite(coordinate) or absf(coordinate) > 10000.0:
			return false
	return true


# 按顺序写入基站配置；全部写入并校验完成后更新标记并订阅实时位置通知
func _write_next_station() -> void:
	if write_station_index >= expected_positions.size():
		pending_action = ""
		_apply_station_markers()
		setup_panel.hide()
		connected_panel.show()
		connection_status.text = "All three station coordinates were read back and verified."
		position_label.text = "Waiting for the next tag position..."
		latest_uwb_position_text = "waiting"
		ble_device.subscribe_characteristic(POSITION_SERVICE, POSITION_CHARACTERISTIC)
		return

	var station := expected_positions[write_station_index]
	var payload := "%d,%s,%s,%s" % [
		write_station_index + 1,
		String.num(station.x, 6),
		String.num(station.y, 6),
		String.num(station.z, 6)
	]
	pending_action = "write"
	setup_status.text = "Writing Station %d..." % (write_station_index + 1)
	ble_device.write_characteristic(CONFIG_SERVICE, CONFIG_CHARACTERISTIC, payload.to_utf8_buffer(), true)


# 特征写入完成回调：写入成功后发起回读以确认固件已保存
func _on_characteristic_written(characteristic_uuid: String) -> void:
	if characteristic_uuid.to_lower() != CONFIG_CHARACTERISTIC or pending_action != "write":
		return
	pending_action = "verify_read"
	setup_status.text = "Reading Station %d back..." % (write_station_index + 1)
	ble_device.read_characteristic(CONFIG_SERVICE, CONFIG_CHARACTERISTIC)


# 解析基站配置字节数据（期望每行 "id,x,y,z"，共 1~3 号基站）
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


# 判断两个三维坐标在容差范围内是否一致
func _positions_match(actual: Vector3, expected: Vector3) -> bool:
	return actual.distance_to(expected) <= 0.00001


# 在 3D 场景中更新基站标记组的旋转、平移及各基站标记的位置与可见性
func _apply_station_markers() -> void:
	var station_markers: Node3D = $StationMarkers
	station_markers.rotation.y = station_yaw
	station_markers.position = station_translation
	for station_index in range(3):
		var marker: MeshInstance3D = station_markers.get_child(station_index)
		var station := station_positions[station_index]
		marker.position = Vector3(station.x, station.y, station.z)
		marker.visible = true


# 位置特征通知回调：解析 "x,y,z" 标签坐标，滤波后对齐基站标记并刷新调试显示
func _on_characteristic_notified(characteristic_uuid: String, data: PackedByteArray) -> void:
	if characteristic_uuid.to_lower() != POSITION_CHARACTERISTIC:
		return
	var values := data.get_string_from_utf8().strip_edges().split(",")
	if values.size() != 3:
		return
	for value in values:
		if not value.is_valid_float():
			return
	var measured_position := Vector3(values[0].to_float(), values[1].to_float(), values[2].to_float())
	if not is_finite(measured_position.x) or not is_finite(measured_position.y) or not is_finite(measured_position.z):
		return
	var tag_position := _filter_uwb_position(measured_position)

	_update_station_alignment(tag_position)
	latest_uwb_position_text = "(%.3f, %.3f, %.3f)" % [tag_position.x, tag_position.y, tag_position.z]
	_update_coordinate_debug()


# 对三个坐标轴分别运行恒速度模型的离散卡尔曼滤波器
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

	var delta_seconds := clampf(
		float(now_usec - kalman_last_update_usec) / 1000000.0,
		KALMAN_MIN_DELTA_SECONDS,
		KALMAN_MAX_DELTA_SECONDS
	)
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


# 根据标签和头显的水平轨迹拟合偏航角，并平滑更新水平平移
func _update_station_alignment(tag_position: Vector3) -> void:
	if not get_viewport().use_xr:
		alignment_status = "XR off"
		return
	var camera_position := xr_camera.global_position
	var tag_horizontal := Vector2(tag_position.x, tag_position.z)
	var head_horizontal := Vector2(camera_position.x, camera_position.z)
	if alignment_head_samples.is_empty() or (
		head_horizontal.distance_to(alignment_head_samples[-1]) >= ALIGNMENT_SAMPLE_DISTANCE
	):
		alignment_tag_samples.append(tag_horizontal)
		alignment_head_samples.append(head_horizontal)
		if alignment_tag_samples.size() > ALIGNMENT_MAX_SAMPLES:
			alignment_tag_samples.pop_front()
			alignment_head_samples.pop_front()
	var target_yaw := _estimate_station_yaw()
	if not is_finite(target_yaw):
		if alignment_tag_samples.size() < ALIGNMENT_MIN_SAMPLES:
			alignment_status = "collecting %d/%d" % [alignment_tag_samples.size(), ALIGNMENT_MIN_SAMPLES]
		else:
			alignment_status = "fit rejected"
		if has_station_translation:
			return
	var target_translation := head_horizontal - tag_horizontal.rotated(-station_yaw)
	if is_finite(target_yaw):
		alignment_status = "updated"
		var tag_center := Vector2.ZERO
		var head_center := Vector2.ZERO
		for sample_index in range(alignment_tag_samples.size()):
			tag_center += alignment_tag_samples[sample_index]
			head_center += alignment_head_samples[sample_index]
		tag_center /= alignment_tag_samples.size()
		head_center /= alignment_head_samples.size()
		var previous_center := tag_center.rotated(-station_yaw)
		station_yaw = lerp_angle(station_yaw, target_yaw, STATION_YAW_SMOOTHING)
		var center_compensation := previous_center - tag_center.rotated(-station_yaw)
		station_translation += Vector3(center_compensation.x, 0.0, center_compensation.y)
		target_translation = head_center - tag_center.rotated(-station_yaw)
	var horizontal_translation := Vector3(target_translation.x, 0.0, target_translation.y)
	if has_station_translation:
		station_translation = station_translation.lerp(horizontal_translation, STATION_TRANSLATION_SMOOTHING)
	else:
		station_translation = horizontal_translation
		has_station_translation = true
	station_translation.y = 0.0
	$StationMarkers.rotation.y = station_yaw
	$StationMarkers.position = station_translation


func _estimate_station_yaw() -> float:
	var sample_count := alignment_tag_samples.size()
	if sample_count < ALIGNMENT_MIN_SAMPLES:
		return NAN
	var tag_center := Vector2.ZERO
	var head_center := Vector2.ZERO
	for sample_index in range(sample_count):
		tag_center += alignment_tag_samples[sample_index]
		head_center += alignment_head_samples[sample_index]
	tag_center /= sample_count
	head_center /= sample_count
	var dot_sum := 0.0
	var cross_sum := 0.0
	var tag_spread := 0.0
	var head_spread := 0.0
	for sample_index in range(sample_count):
		var tag_delta := alignment_tag_samples[sample_index] - tag_center
		var head_delta := alignment_head_samples[sample_index] - head_center
		dot_sum += tag_delta.dot(head_delta)
		cross_sum += tag_delta.y * head_delta.x - tag_delta.x * head_delta.y
		tag_spread += tag_delta.length_squared()
		head_spread += head_delta.length_squared()
	var min_spread_squared := sample_count * ALIGNMENT_MIN_SPREAD * ALIGNMENT_MIN_SPREAD
	if tag_spread < min_spread_squared or head_spread < min_spread_squared:
		return NAN
	var fitted_yaw := atan2(cross_sum, dot_sum)
	var squared_error := 0.0
	for sample_index in range(sample_count):
		var tag_delta := alignment_tag_samples[sample_index] - tag_center
		var head_delta := alignment_head_samples[sample_index] - head_center
		squared_error += tag_delta.rotated(-fitted_yaw).distance_squared_to(head_delta)
	if sqrt(squared_error / sample_count) > ALIGNMENT_MAX_ERROR:
		return NAN
	return fitted_yaw


# 在 XR 模式下刷新已连接面板中的 UWB 标签坐标、头显坐标与偏航角信息
func _update_coordinate_debug() -> void:
	if not is_instance_valid(position_label) or not get_viewport().use_xr:
		return
	var head_position := xr_camera.global_position
	position_label.text = "%s\nTag XYZ: %s m\nGodot XYZ: (%.3f, %.3f, %.3f) m\nYaw: %.1f deg (%s, %d)" % [
		passthrough_status,
		latest_uwb_position_text,
		head_position.x, head_position.y, head_position.z,
		rad_to_deg(station_yaw), alignment_status, alignment_tag_samples.size()
	]


# BLE 设备操作失败回调：根据当前所处阶段更新对应面板的错误提示
func _on_device_operation_failed(operation: String, error: String) -> void:
	if pending_action == "initial_read":
		pending_action = ""
		station_positions = DEFAULT_STATIONS.duplicate()
		_show_setup("Station read failed (%s). Showing firmware defaults; verify after writing." % error)
	elif pending_action == "write" or pending_action == "verify_read":
		pending_action = ""
		setup_status.text = "%s failed: %s. Configuration is not confirmed." % [operation, error]
	else:
		connection_status.text = "BLE operation failed: " + error


# 在设置界面点击“取消”：断开当前连接并返回扫描界面
func _on_cancel_setup_pressed() -> void:
	if ble_device != null:
		ble_device.call("disconnect")
	setup_panel.hide()
	scan_panel.show()


# 在已连接界面点击“断开连接”
func _on_disconnect_pressed() -> void:
	if ble_device != null:
		ble_device.call("disconnect")


# 设备断开连接回调：重置状态、回到扫描界面并自动重新扫描
func _on_device_disconnected() -> void:
	ble_device = null
	pending_device_address = ""
	auto_connect_started = false
	pending_action = ""
	_reset_position_filter()
	alignment_tag_samples.clear()
	alignment_head_samples.clear()
	has_station_translation = false
	latest_uwb_position_text = "waiting"
	connected_panel.hide()
	setup_panel.hide()
	scan_panel.show()
	_on_scan_pressed()


# 蓝牙底层错误回调：未连接设备时在扫描状态栏显示错误
func _on_bluetooth_error(error: String) -> void:
	if ble_device == null:
		_set_scan_status("Bluetooth error: " + error)


# 安全更新扫描状态标签文本
func _set_scan_status(message: String) -> void:
	if is_instance_valid(scan_status):
		scan_status.text = message
