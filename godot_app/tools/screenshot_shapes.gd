## Render the anatomical layers (N2) for a recorded run and save a screenshot (needs a GPU; not headless).
## Usage: godot --path godot_app --script res://tools/screenshot_shapes.gd -- <run_id> <frame> <view> <out.png>
##        [with_bones|no_bones] [layers] [closer]
## [layers] is a comma list of "shapes", "nerves", "tubes", "forearm" (frame the forearm too), "activation" (activation
## colours) and "select:<nerve id>" (default "shapes"). [closer] divides the camera distance (default 1).
extends SceneTree


func _initialize() -> void:
	var args := OS.get_cmdline_user_args()
	DisplayServer.window_set_size(Vector2i(1600, 900))
	var main: Node3D = load("res://scenes/main.tscn").instantiate()
	root.add_child(main)
	for i in 4:
		await process_frame
	var layers: PackedStringArray = (args[5] if args.size() > 5 else "shapes").split(",")
	if ("shapes" in layers and not main.shapes_available) or ("nerves" in layers and not main.nerves_available):
		print("SHAPES_NOT_AVAILABLE")
		quit(1)
		return
	main.load_run(args[0])
	main.layer_shapes.button_pressed = "shapes" in layers
	main.layer_tubes.button_pressed = "tubes" in layers
	main.layer_nerves.button_pressed = "nerves" in layers
	main.layer_muscles.button_pressed = "shapes" in layers or "tubes" in layers
	main.layer_bones.button_pressed = args.size() < 5 or args[4] != "no_bones"
	for l in layers:
		if l.begins_with("select:"):
			main.workspaces.select_nerve(l.trim_prefix("select:"))
	main.layer_natural.button_pressed = not ("activation" in layers)
	main.whole_button.button_pressed = "forearm" in layers
	main.apply_frame(int(args[1]))
	main.set_view(args[2])
	if args.size() > 6:
		main.camera.focus(main.camera.target, main.camera.distance / float(args[6]))
	for i in 20:
		await process_frame
	var img := root.get_viewport().get_texture().get_image()
	img.save_png(args[3])
	print("SCREENSHOT_SAVED ", args[3], " vertices ", main.shape_vertices, " nerve_vertices ", main.nerve_vertices)
	quit(0)
