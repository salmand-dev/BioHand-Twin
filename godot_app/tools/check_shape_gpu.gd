## Renders an illustrative layer twice, once placed by its vertex shader (update_gpu) and once by its GDScript
## reference (build), in the same view and colours, and compares the two images (needs a GPU; not headless).
## Usage: godot --path godot_app --script res://tools/check_shape_gpu.gd -- <run_id> <frame> <view> [muscles|nerves]
##        [out_prefix]
## Prints SHAPE_GPU_JSON {...}:
##   share_differing          share of the layer's pixels that differ by more than 0.1 in any channel
##   control_share_differing  the same for the reference built CONTROL_FRAMES frames away: what a small placement error
##                            looks like. The comparison says something only while this is well above share_differing.
## The layer's pixels are those of the 3D view that change when the layer is hidden (the interface is not counted).
extends SceneTree

const CONTROL_FRAMES := 2
const LIMIT := 0.1


func _capture() -> Image:
	for i in 8:
		await process_frame
	return root.get_viewport().get_texture().get_image()


static func _differs(a: Color, b: Color, limit: float) -> bool:
	return maxf(maxf(absf(a.r - b.r), absf(a.g - b.g)), absf(a.b - b.b)) > limit


static func _share(a: Image, b: Image, empty: Image, view: Rect2i) -> Array:
	## [pixels of the layer in a or b, how many of them differ between a and b]
	var covered := 0
	var differ := 0
	for y in range(view.position.y, view.end.y, 2):
		for x in range(view.position.x, view.end.x, 2):
			var p := a.get_pixel(x, y)
			var q := b.get_pixel(x, y)
			var e := empty.get_pixel(x, y)
			if _differs(p, e, 0.02) or _differs(q, e, 0.02):
				covered += 1
				if _differs(p, q, LIMIT):
					differ += 1
	return [covered, differ]


func _initialize() -> void:
	var args := OS.get_cmdline_user_args()
	var layer := args[3] if args.size() > 3 else "muscles"
	DisplayServer.window_set_size(Vector2i(1600, 900))
	var main: Node3D = load("res://scenes/main.tscn").instantiate()
	root.add_child(main)
	for i in 4:
		await process_frame
	if not (main.shapes_available if layer == "muscles" else main.nerves_available):
		print("SHAPES_NOT_AVAILABLE")
		quit(1)
		return
	main.load_run(args[0])
	main.layer_bones.button_pressed = false
	main.layer_shapes.button_pressed = true
	main.layer_nerves.button_pressed = true
	var index := int(args[1])
	main.apply_frame(index)
	main.set_view(args[2])
	main.muscle_instance.visible = layer == "muscles"
	main.nerve_instance.visible = layer == "nerves"
	var f: Dictionary = main.frames[index]
	var control: Dictionary = main.frames[index - CONTROL_FRAMES]
	var skin: RefCounted = main.shape_skin if layer == "muscles" else main.nerve_skin
	var node: MeshInstance3D = main.muscle_instance if layer == "muscles" else main.nerve_instance
	var grey := Color(0.8, 0.8, 0.8)
	var colors: Variant = {}
	if layer == "muscles":
		for sh in skin.shapes:
			for a in sh["actuators"]:
				colors[a] = grey
	else:
		colors = []
		for o in skin.objects:
			colors.append(grey)
	skin.gpu_material.set_shader_parameter("plain", true)
	skin.update_gpu(f, colors)
	node.mesh = skin.gpu_mesh
	node.material_override = skin.gpu_material
	var gpu: Image = await _capture()
	var mat := StandardMaterial3D.new()
	mat.vertex_color_use_as_albedo = true
	mat.roughness = 0.55 if layer == "muscles" else 0.5
	node.material_override = mat
	var reference := ArrayMesh.new()
	var n: int = skin.build(reference, f, colors)
	node.mesh = reference
	var cpu: Image = await _capture()
	var shifted := ArrayMesh.new()
	skin.build(shifted, control, colors)
	node.mesh = shifted
	var other: Image = await _capture()
	node.visible = false
	var empty: Image = await _capture()
	var view := Rect2i(302, 90, 896, 562)            # the 3D view at 1600 x 900, below its buttons
	var got := _share(gpu, cpu, empty, view)
	var moved := _share(other, cpu, empty, view)
	if args.size() > 4:
		gpu.save_png(args[4] + "_gpu.png")
		cpu.save_png(args[4] + "_cpu.png")
	print("SHAPE_GPU_JSON ", JSON.stringify({"layer": layer, "run": args[0], "frame": index, "view": args[2], "vertices": n,
		"layer_pixels_sampled": got[0], "pixels_differing": got[1],
		"share_differing": float(got[1]) / maxf(1.0, got[0]), "control_frames": CONTROL_FRAMES,
		"control_share_differing": float(moved[1]) / maxf(1.0, moved[0])}))
	quit(0)
