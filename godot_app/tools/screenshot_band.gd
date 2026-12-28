## Screenshot of the joint plot with its uncertainty band (N3; needs a GPU, not headless).
## Usage: godot --path godot_app --script res://tools/screenshot_band.gd -- <run_id> <joint> <frame> <out.png> [hover_x]
extends SceneTree
func _initialize() -> void:
	var args := OS.get_cmdline_user_args()
	DisplayServer.window_set_size(Vector2i(1600, 900))
	var main: Node3D = load("res://scenes/main.tscn").instantiate()
	root.add_child(main)
	for i in 4:
		await process_frame
	main.load_run(args[0])
	main._plot_joint(args[1])
	main._refresh_plot()
	main.apply_frame(int(args[2]))
	main.plot.hover_x = float(args[4]) if args.size() > 4 else -1.0
	main.plot._overlay.queue_redraw()
	for i in 12:
		await process_frame
	root.get_viewport().get_texture().get_image().save_png(args[3])
	print("SAVED ", main.plot.band_note, " ", main.plot.band_lo.size())
	quit(0)
