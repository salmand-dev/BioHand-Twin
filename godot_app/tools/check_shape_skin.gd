## Headless check of scripts/shape_skin.gd against the Python reference (tests/test_n2_fit_pipeline.py).
## Usage: godot --headless --path godot_app --script res://tools/check_shape_skin.gd -- <asset.json> <frame.json> <out.json>
extends SceneTree


func _initialize() -> void:
	var args := OS.get_cmdline_user_args()
	var skin: RefCounted = load("res://scripts/shape_skin.gd").new()
	var ok: bool = skin.load_asset(args[0])
	var frame: Dictionary = JSON.parse_string(FileAccess.get_file_as_string(args[1]))
	var mesh := ArrayMesh.new()
	var n: int = skin.build(mesh, frame, {})
	var out := {"loaded": ok, "vertices": [], "normals": []}
	if n > 0:
		var arr := mesh.surface_get_arrays(0)
		for v in arr[Mesh.ARRAY_VERTEX]:
			out["vertices"].append([v.x, v.y, v.z])
		for v in arr[Mesh.ARRAY_NORMAL]:
			out["normals"].append([v.x, v.y, v.z])
	var f := FileAccess.open(args[2], FileAccess.WRITE)
	f.store_string(JSON.stringify(out))
	f.close()
	print("SHAPE_CHECK_DONE ", n)
	quit(0)
