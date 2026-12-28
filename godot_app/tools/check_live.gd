## Headless check of the M6 live mode against a running server. Prints one line: CHECK_JSON {...}
## Usage: godot --headless --path godot_app --script res://tools/check_live.gd -- --port=8765
extends SceneTree

var main: Node3D


func _wait(cond: Callable, seconds: float) -> bool:
	var t0 := Time.get_ticks_msec()
	while Time.get_ticks_msec() - t0 < seconds * 1000.0:
		if cond.call():
			return true
		await process_frame
	return false


func _tab(title: String) -> void:
	var tabs: TabContainer = main.workspaces.tabs
	for i in tabs.get_tab_count():
		if tabs.get_tab_title(i) == title:
			tabs.current_tab = i


func _initialize() -> void:
	var port := 8765
	for a in OS.get_cmdline_user_args():
		if a.begins_with("--port="):
			port = int(a.trim_prefix("--port="))
	main = load("res://scenes/main.tscn").instantiate()
	root.add_child(main)
	if not ("frames" in main):            # main.gd failed to load (e.g. a parse error): stop now, do not hang
		print("CHECK_FAIL main.gd did not load")
		quit(1)
		return
	await process_frame
	await process_frame
	var out := {}
	var ws: RefCounted = main.workspaces
	# anatomy explorer: works without the live link
	out["tabs"] = []
	for i in ws.tabs.get_tab_count():
		out["tabs"].append(ws.tabs.get_tab_title(i))
	var ulnar: Array = ws.select_nerve("ulnar")
	ulnar.sort()
	out["ulnar_highlight"] = ulnar
	out["ulnar_info_mentions_schematic"] = main.info_label.text.contains("schematic")
	out["ulnar_info_mentions_shared"] = main.info_label.text.contains("no split by digit")
	var median: Array = ws.select_nerve("median")
	median.sort()
	out["median_highlight"] = median
	var fdp: Array = ws.select_catalog_muscle("flexor_digitorum_profundus")
	fdp.sort()
	out["fdp_highlight"] = fdp
	out["fdp_info_has_page"] = main.info_label.text.contains("p. ")
	main.set_highlight([], "")
	# only loopback URLs are accepted
	out["refuses_remote_url"] = not main.live_client.connect_to("ws://example.com:80")
	# live: connect, receive hello and frames
	main.start_live("ws://127.0.0.1:%d" % port)
	out["hello"] = await _wait(func() -> bool: return not main.live_client.hello.is_empty(), 30.0)
	out["frames"] = await _wait(func() -> bool: return main.live_history.size() >= 5, 30.0)
	out["recorded_playback_stopped"] = not main.playing
	# muscle studio: a group command reaches MuJoCo's control input
	_tab("Muscles")
	await _wait(func() -> bool: return str(main.live_msg.get("mode", "")) == "muscle", 10.0)
	ws.set_group("wrist_flexors", 0.8)
	out["group_reaches_ctrl"] = await _wait(func() -> bool:
		return not main.live_msg.is_empty() and absf(float(main.live_msg["frame"]["muscles"]["FCR_r"]["control"]) - 0.8) < 1e-6, 10.0)
	main.select_muscle("FCR_r")
	await _wait(func() -> bool: return ws.force_plot.times.size() > 3, 10.0)
	out["force_plot_points"] = ws.force_plot.times.size()
	# neural studio: mode switch and a configuration change
	_tab("Neural")
	out["neural_mode"] = await _wait(func() -> bool: return main.live_msg.get("neural") is Dictionary, 10.0)
	ws.set_neural({"delay_steps": 40})
	out["delay_applied"] = await _wait(func() -> bool:
		return main.live_msg.get("neural") is Dictionary and absf(float(main.live_msg["neural"]["delay_s"]) - 0.02) < 1e-9, 10.0)
	out["delay_slider_shows"] = ws.delay_slider.value
	out["readout_has_sources"] = ws.readout.text.contains("Controller:")
	# a rejected command is reported, not applied
	main.live_client.send({"type": "set_neural", "target_flexion_rad": 9.0})
	out["rejection_shown"] = await _wait(func() -> bool: return main.live_status.text.begins_with("Rejected"), 10.0)
	out["realtime_factor"] = float(main.live_msg.get("realtime_factor", 0.0))
	# pause: frames keep coming with the same time; the history must not grow and nothing may crash
	main.live_pause.button_pressed = true
	await _wait(func() -> bool: return main.live_msg.get("paused", false), 10.0)
	var n_paused: int = main.live_history.size()
	var t_paused: float = main.live_msg["frame"]["time_s"]
	var seen0: int = main.live_client.frames_received
	await _wait(func() -> bool: return main.live_client.frames_received >= seen0 + 15, 10.0)
	main._refresh_plot()
	out["paused_history_constant"] = main.live_history.size() == n_paused and main.live_msg["frame"]["time_s"] == t_paused
	main.live_pause.button_pressed = false
	# reset: simulated time restarts, so the history restarts
	main.live_reset.emit_signal("pressed")
	out["reset_restarts_history"] = await _wait(func() -> bool:
		return main.live_history.size() >= 1 and main.live_history.size() < 20 and float(main.live_history[0]["time_s"]) < 0.2, 10.0)
	main._refresh_plot()
	# nerve lesion (N1): removed muscles drawn grey, capacity text, and removal of the lesion
	out["lesion_targets_listed"] = ws.lesion_target.item_count
	ws.set_lesion("radial", "keep")
	out["lesion_applied"] = await _wait(func() -> bool: return main.lesioned.has("ECRB_r") and ws.lesion_readout.text != "", 10.0)
	out["lesion_text_has_extension"] = ws.lesion_readout.text.contains("extension")
	out["lesion_text_mentions_not_represented"] = ws.lesion_readout.text.contains("supinator")
	out["lesion_dropdown_synced"] = str(ws.lesion_target.get_item_metadata(ws.lesion_target.selected)) == "radial"
	out["lesion_text_no_negative_zero"] = not ws.lesion_readout.text.contains("-0 %")
	ws.set_lesion("none")
	out["lesion_removed"] = await _wait(func() -> bool: return main.lesioned.is_empty() and ws.lesion_readout.text == "", 10.0)
	# back to recorded runs
	main.stop_live()
	out["recorded_again"] = not main.live_mode and main.frames.size() > 10 and not main.run_select.disabled
	print("CHECK_JSON ", JSON.stringify(out))
	main.queue_free()
	await process_frame
	quit(0)
