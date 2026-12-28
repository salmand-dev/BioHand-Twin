## Render the viewer connected to the live link and save a screenshot of one workspace (needs a GPU).
## Usage: godot --path godot_app --script res://tools/screenshot_live.gd -- <port> <Anatomy|Muscles|Neural|Lesion> <out.png>
extends SceneTree


func _initialize() -> void:
	var args := OS.get_cmdline_user_args()
	var port := int(args[0])
	var tab: String = args[1]
	DisplayServer.window_set_size(Vector2i(1600, 900))
	var main: Node3D = load("res://scenes/main.tscn").instantiate()
	root.add_child(main)
	for i in 4:
		await process_frame
	main.start_live("ws://127.0.0.1:%d" % port)
	var t0 := Time.get_ticks_msec()
	while main.live_history.size() < 5 and Time.get_ticks_msec() - t0 < 30000:
		await process_frame
	var tabs: TabContainer = main.workspaces.tabs
	for i in tabs.get_tab_count():
		if tabs.get_tab_title(i) == (tab if tab != "Lesion" else "Anatomy"):
			tabs.current_tab = i
	await process_frame
	if tab == "Anatomy":
		main.workspaces.select_nerve("ulnar")
	elif tab == "Muscles":
		main.workspaces.set_group("finger_flexors", 0.5)
		main.select_muscle("FDP3_r")
	elif tab == "Lesion":
		main.workspaces.set_group("wrist_extensors", 0.6)
		main.workspaces.set_group("finger_extensors", 0.6)
		main.workspaces.set_lesion("radial", "keep")
	elif tab == "Neural":
		main.workspaces.set_neural({"delay_steps": 60, "target_flexion_rad": 0.5})
	main.set_view("palmar" if tab == "Anatomy" else ("dorsal" if tab == "Lesion" else "radial"))
	t0 = Time.get_ticks_msec()
	while Time.get_ticks_msec() - t0 < 3000:
		await process_frame
	var img := root.get_viewport().get_texture().get_image()
	img.save_png(args[2])
	print("SCREENSHOT_SAVED ", args[2])
	main.stop_live()
	quit(0)
