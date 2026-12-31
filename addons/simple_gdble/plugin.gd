@tool
extends EditorPlugin

var export_plugin: EditorExportPlugin


func _enter_tree() -> void:
	export_plugin = AndroidExportPlugin.new()
	export_plugin.addon_path = get_script().resource_path.get_base_dir()
	add_export_plugin(export_plugin)


func _exit_tree() -> void:
	remove_export_plugin(export_plugin)
	export_plugin = null


class AndroidExportPlugin extends EditorExportPlugin:
	var addon_path: String

	func _get_name() -> String:
		return "GDSimpleBLE"

	func _supports_platform(platform: EditorExportPlatform) -> bool:
		return platform is EditorExportPlatformAndroid

	func _get_android_libraries(_platform: EditorExportPlatform, debug: bool) -> PackedStringArray:
		var variant := "debug" if debug else "release"
		var archive := addon_path.path_join("android/gdsimpleble-%s.aar" % variant)
		if not FileAccess.file_exists(archive):
			push_error("Missing GDSimpleBLE Android AAR: %s. Build the %s AAR before exporting." % [archive, variant])
		return PackedStringArray([archive])
