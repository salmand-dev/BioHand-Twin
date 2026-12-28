## Playback speed of each muscle display style, measured in turn within one process and repeated, so that changes of the
## machine's own state (heat, background work) fall on every style alike. Needs a GPU; not headless.
## Usage: godot --path godot_app --script res://tools/perf_layers.gd -- <run_id>
## Prints PERF_LAYERS_JSON {...}: frames per second per style, one value per repeat (the display caps it at its own rate).
extends SceneTree

const STYLES := ["tubes", "shapes", "shapes_nerves"]
const REPEATS := 4
const FRAMES := 90


func _fps(n: int) -> float:
	for i in 12:
		await process_frame
	var t := Time.get_ticks_usec()
	for i in n:
		await process_frame
	return n / ((Time.get_ticks_usec() - t) / 1000000.0)


func _initialize() -> void:
	var args := OS.get_cmdline_user_args()
	DisplayServer.window_set_size(Vector2i(1600, 900))
	var main: Node3D = load("res://scenes/main.tscn").instantiate()
	root.add_child(main)
	for i in 5:
		await process_frame
	if not (main.shapes_available and main.nerves_available):
		print("SHAPES_NOT_AVAILABLE")
		quit(1)
		return
	main.load_run(args[0])
	main.playing = true
	main.play_speed = 0.5
	await _fps(60)
	var fps := {}
	for style: String in STYLES:
		fps[style] = []
	for i in REPEATS:
		for style: String in STYLES:
			main.layer_tubes.button_pressed = style == "tubes"
			main.layer_shapes.button_pressed = style != "tubes"
			main.layer_nerves.button_pressed = style == "shapes_nerves"
			fps[style].append(snappedf(await _fps(FRAMES), 0.1))
	print("PERF_LAYERS_JSON ", JSON.stringify({"run": args[0], "frames_per_repeat": FRAMES, "rendered_fps": fps,
		"video_adapter": RenderingServer.get_video_adapter_name()}))
	quit(0)
