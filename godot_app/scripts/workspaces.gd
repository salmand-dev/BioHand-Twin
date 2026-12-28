## The M6 workspaces (docs/LIVE_LINK.md): Anatomy explorer, Muscle control studio, Neural control studio.
## They show values from the live frames or from the catalog in the inventory, never computed here, and send
## commands to the Python server through main.live_client. No physics and no AI in Godot.
extends RefCounted

var main            # main.gd (untyped: its members are read dynamically)
var tabs: TabContainer

# anatomy
var nerve_list: ItemList
var catalog_list: ItemList
var anatomy_note: Label
# muscle studio
var muscle_status: Label
var group_sliders: Dictionary = {}
var selected_label: Label
var selected_slider: HSlider
var force_plot: Control
var shown_muscle := ""
var excitation: Dictionary = {}
# neural studio
var neural_status: Label
var target_slider: HSlider
var target_value: Label
var feedback_check: CheckBox
var delay_slider: HSlider
var delay_value: Label
var reflex_check: CheckBox
var gain_slider: HSlider
var gain_value: Label
var pool_check: CheckBox
var readout: RichTextLabel
# nerve-lesion lesson (N1)
var lesion_target: OptionButton
var lesion_shared: OptionButton
var lesion_readout: RichTextLabel
var lesion_frames := 0
var _quiet := false          # true while controls are set from server state (no command is sent)


func build(owner_main: Variant, container: TabContainer) -> void:
	main = owner_main
	tabs = container
	_build_anatomy(_tab("Anatomy"))
	_build_muscles(_tab("Muscles"))
	_build_neural(_tab("Neural"))
	tabs.tab_changed.connect(_on_tab_changed)


func _tab(title: String) -> VBoxContainer:
	var scroll := ScrollContainer.new()
	scroll.name = title
	scroll.horizontal_scroll_mode = ScrollContainer.SCROLL_MODE_DISABLED
	tabs.add_child(scroll)
	var v := VBoxContainer.new()
	v.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	v.add_theme_constant_override("separation", 6)
	scroll.add_child(v)
	return v


func _label(parent: Control, text: String, variation: String = "") -> Label:
	var l := Label.new()
	l.text = text
	if parent is VBoxContainer:           # labels inside a row must not wrap (one letter per line)
		l.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	if variation != "":
		l.theme_type_variation = variation
	parent.add_child(l)
	return l


func _slider(parent: Control, lo: float, hi: float, step: float, value: float, cb: Callable) -> HSlider:
	var s := HSlider.new()
	s.min_value = lo
	s.max_value = hi
	s.step = step
	s.value = value
	s.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	s.custom_minimum_size = Vector2(90, 0)
	# send on release of a drag, or at once for keyboard/clicks (avoids rebuilding the loop at every pixel)
	s.drag_ended.connect(func(changed: bool) -> void:
		if changed:
			cb.call(s.value))
	s.value_changed.connect(func(v: float) -> void:
		if not s.has_meta("dragging") and not _quiet:
			cb.call(v))
	s.drag_started.connect(func() -> void: s.set_meta("dragging", true))
	s.drag_ended.connect(func(_c: bool) -> void: s.remove_meta("dragging"), CONNECT_DEFERRED)
	parent.add_child(s)
	return s


# ---------------- anatomy explorer (works with or without the live link) ----------------
func _build_anatomy(v: VBoxContainer) -> void:
	var a: Dictionary = main.inventory.get("anatomy", {})
	_label(v, "NERVES", "SectionTitle")
	nerve_list = ItemList.new()
	nerve_list.custom_minimum_size = Vector2(0, 70)
	nerve_list.auto_height = true
	for n in a.get("nerves", []):
		var i := nerve_list.add_item("%s (TA2 %d)" % [n["name"], int(n["ta2_id"])])
		nerve_list.set_item_metadata(i, n["id"])
	nerve_list.item_selected.connect(func(i: int) -> void: select_nerve(nerve_list.get_item_metadata(i)))
	v.add_child(nerve_list)
	_label(v, "MUSCLES (CATALOG)", "SectionTitle")
	catalog_list = ItemList.new()
	catalog_list.custom_minimum_size = Vector2(0, 220)
	catalog_list.size_flags_vertical = Control.SIZE_EXPAND_FILL
	for m in a.get("muscles", []):
		var i := catalog_list.add_item(str(m["name"]))
		catalog_list.set_item_metadata(i, m["id"])
		catalog_list.set_item_tooltip(i, "%s (Gray 1918 p. %s)" % [m["gray1918"]["name"], str(int(m["gray1918"]["page"]))])
	catalog_list.item_selected.connect(func(i: int) -> void: select_catalog_muscle(catalog_list.get_item_metadata(i)))
	v.add_child(catalog_list)
	var clear := Button.new()
	clear.text = "Clear highlight"
	clear.pressed.connect(func() -> void:
		nerve_list.deselect_all()
		catalog_list.deselect_all()
		main.set_highlight([], ""))
	v.add_child(clear)
	var src: Dictionary = a.get("sources", {})
	_build_lesion(v)
	anatomy_note = _label(v, "Names: %s. Attachments and nerves: %s. Modern cross-check: %s. Nerves: %s." % [
		src.get("names", "?"), src.get("origin_insertion_nerves", "?"), src.get("modern_crosscheck", "?"),
		src.get("nerve_paths", "?")], "Muted")


func _muscle(id: String) -> Dictionary:
	for m in main.inventory.get("anatomy", {}).get("muscles", []):
		if m["id"] == id:
			return m
	return {}


func _part_owner(part_id: String) -> String:
	for m in main.inventory.get("anatomy", {}).get("muscles", []):
		for p in m["parts"]:
			if p["id"] == part_id:
				return m["id"]
	return ""


func actuators_of(muscle_id: String) -> Array:
	var out: Array = []
	for p in _muscle(muscle_id).get("parts", []):
		for act in p["actuators"]:
			if not act in out:
				out.append(act)
	return out


func links_of_nerve(nerve: String) -> Array:
	return main.inventory.get("anatomy", {}).get("links", []).filter(func(l: Dictionary) -> bool: return l["nerve"] == nerve)


func muscles_of_link(link: Dictionary) -> Array:
	## Muscles named by a link, including the owners of the parts it names (for listing, not for highlighting).
	var ids: Array = link.get("muscles", []).duplicate()
	for part in link.get("parts", []):
		var owner := _part_owner(part)
		if owner != "" and not owner in ids:
			ids.append(owner)
	return ids


func actuators_of_link(link: Dictionary) -> Array:
	## A muscle-level link highlights all the muscle's actuators; a part-level link only those parts' actuators.
	var out: Array = []
	for mid in link.get("muscles", []):
		for act in actuators_of(mid):
			if not act in out:
				out.append(act)
	for part in link.get("parts", []):
		for p in _muscle(_part_owner(part)).get("parts", []):
			if p["id"] == part:
				for act in p["actuators"]:
					if not act in out:
						out.append(act)
	return out


func select_nerve(nerve: String) -> Array:
	## Highlights every actuator of the muscles this nerve supplies (Gray 1918 links). Returns the actuators.
	var acts: Array = []
	var text := "[b]Supplied by the %s nerve[/b] (Gray 1918 links; schematic: no nerve is simulated)\n" % nerve
	for link in links_of_nerve(nerve):
		var names: Array = []
		for mid in muscles_of_link(link):
			names.append(str(_muscle(mid).get("name", mid)))
		for act in actuators_of_link(link):
			if not act in acts:
				acts.append(act)
		if link.has("parts"):
			names.append("(only parts: %s)" % ", ".join(PackedStringArray(link["parts"])))
		if link.has("shared_with"):
			names.append("(shared with %s; the source gives no split by digit)" % str(link["shared_with"]))
		text += "\n• %s\n  [color=#%s]p. %s%s; roots %s[/color]" % [", ".join(PackedStringArray(names)),
			UiTheme.TEXT_MUTED.to_html(false), str(int(link["page"])),
			(", " + str(link["branch"])) if link.get("branch") != null else "", ", ".join(PackedStringArray(link.get("roots", [])))]
	text += "\n\n[color=#%s]Variations are not shown in the highlight; see docs/NERVE_INNERVATION_MAP.md.[/color]" % UiTheme.TEXT_MUTED.to_html(false)
	main.set_highlight(acts, "%s nerve" % nerve, nerve)
	main.show_text("Nerve: %s" % nerve, text)
	return acts


func select_catalog_muscle(muscle_id: String) -> Array:
	var m := _muscle(muscle_id)
	var acts := actuators_of(muscle_id)
	var g: Dictionary = m.get("gray1918", {})
	var t := "[color=#%s]TA2 %s · Gray 1918: %s, p. %s[/color]\n" % [UiTheme.TEXT_MUTED.to_html(false), str(int(m.get("ta2_id", 0))),
		str(g.get("name")), str(int(g.get("page", 0)))]
	t += "\n[b]Origin[/b]  %s\n[b]Insertion[/b]  %s\n" % [m.get("origin", "?"), m.get("insertion", "?")]
	t += "\n[b]In the model[/b]\n"
	for p in m.get("parts", []):
		var acts_p: Array = p["actuators"]
		t += "• %s: %s (%s)%s\n" % [p["id"], ", ".join(PackedStringArray(acts_p)) if not acts_p.is_empty() else "not simulated",
			p["mapping"], ("  " + str(p["note"])) if str(p["note"]) != "" else ""]
	t += "\n[b]Nerve supply[/b] (Gray 1918)\n"
	for link in main.inventory.get("anatomy", {}).get("links", []):
		if muscle_id in muscles_of_link(link):
			t += "• %s%s, p. %s, roots %s%s%s\n" % [link["nerve"], (" (" + str(link["branch"]) + ")") if link.get("branch") != null else "",
				str(int(link["page"])), ", ".join(PackedStringArray(link.get("roots", []))),
				("; only " + ", ".join(PackedStringArray(link["parts"]))) if link.has("parts") else "",
				("; shared with " + str(link["shared_with"]) + ", no split by digit in the source") if link.has("shared_with") else ""]
	main.set_highlight(acts, str(m.get("name", muscle_id)))
	main.show_text(str(m.get("name", muscle_id)), t)
	return acts


# ---------------- muscle control studio ----------------
func _build_muscles(v: VBoxContainer) -> void:
	muscle_status = _label(v, "Connect the live link (top bar) to control muscles.", "Muted")
	_label(v, "GROUPS", "SectionTitle")
	_label(v, "Groups overlap; the last change wins. A control convenience, not an anatomical claim.", "Muted")
	var grid := VBoxContainer.new()
	grid.name = "Groups"
	v.add_child(grid)
	_label(v, "SELECTED MUSCLE", "SectionTitle")
	selected_label = _label(v, "Select a muscle in the list on the right.", "Muted")
	selected_slider = _slider(v, 0.0, 1.0, 0.01, 0.0, func(x: float) -> void:
		if shown_muscle != "":
			set_excitation({shown_muscle: x}))
	force_plot = Control.new()
	force_plot.set_script(load("res://scripts/history_plot.gd"))
	force_plot.custom_minimum_size = Vector2(0, 110)
	v.add_child(force_plot)
	var zero := Button.new()
	zero.text = "All excitations to 0"
	zero.pressed.connect(func() -> void:
		var all := {}
		for a in main.inventory.get("actuators", []):
			all[a["name"]] = 0.0
		set_excitation(all))
	v.add_child(zero)
	_label(v, "Excitation is MuJoCo's control input; activation, force and motion are computed by MuJoCo.", "Muted")


func set_excitation(values: Dictionary) -> bool:
	for k in values:
		excitation[k] = values[k]
	return main.live_client.send({"type": "set_excitation", "values": values})


func set_group(group: String, value: float) -> bool:
	return main.live_client.send({"type": "set_group", "group": group, "value": value})


# ---------------- neural control studio ----------------
func _build_neural(v: VBoxContainer) -> void:
	neural_status = _label(v, "Connect the live link (top bar). Scenario: M3 wrist, other joints braced.", "Muted")
	_label(v, "TARGET", "SectionTitle")
	var row := HBoxContainer.new()
	v.add_child(row)
	target_slider = _slider(row, -60.0, 60.0, 1.0, 20.0, func(deg: float) -> void:
		target_value.text = "%.0f°" % deg
		set_neural({"target_flexion_rad": deg_to_rad(deg)}))
	target_value = _label(row, "20°")
	target_value.custom_minimum_size = Vector2(44, 0)
	_label(v, "FEEDBACK", "SectionTitle")
	feedback_check = CheckBox.new()
	feedback_check.text = "Feedback on (off: feedforward only)"
	feedback_check.button_pressed = true
	feedback_check.toggled.connect(func(on: bool) -> void:
		if not _quiet:
			set_neural({"feedback": on}))
	v.add_child(feedback_check)
	var drow := HBoxContainer.new()
	v.add_child(drow)
	_label(drow, "Delay")
	delay_slider = _slider(drow, 0.0, 240.0, 1.0, 0.0, func(steps: float) -> void:
		delay_value.text = "%.0f ms" % (steps * float(main.live_client.hello.get("neural", {}).get("timestep_s", 0.0005)) * 1000.0)
		set_neural({"delay_steps": int(steps)}))
	delay_value = _label(drow, "0 ms")
	delay_value.custom_minimum_size = Vector2(56, 0)
	_label(v, "REFLEX AND MOTOR UNITS", "SectionTitle")
	reflex_check = CheckBox.new()
	reflex_check.text = "Stretch reflex (illustrative gains)"
	reflex_check.toggled.connect(func(on: bool) -> void:
		if not _quiet:
			set_neural({"stretch_reflex": on}))
	v.add_child(reflex_check)
	var grow := HBoxContainer.new()
	v.add_child(grow)
	_label(grow, "Gain ×")
	gain_slider = _slider(grow, 0.0, 2.0, 0.05, 1.0, func(x: float) -> void:
		gain_value.text = "%.2f" % x
		set_neural({"reflex_gain_scale": x}))
	gain_value = _label(grow, "1.00")
	gain_value.custom_minimum_size = Vector2(40, 0)
	pool_check = CheckBox.new()
	pool_check.text = "Motor-unit pool (generic, Potvin & Fuglevand 2017)"
	pool_check.toggled.connect(func(on: bool) -> void:
		if not _quiet:
			set_neural({"motor_unit_pool": on}))
	v.add_child(pool_check)
	_label(v, "Changing a setting restarts the controller from the current posture.", "Muted")
	readout = RichTextLabel.new()
	readout.bbcode_enabled = true
	readout.fit_content = true
	readout.custom_minimum_size = Vector2(0, 160)
	v.add_child(readout)


func _build_lesion(v: VBoxContainer) -> void:
	_label(v, "NERVE LESION (LIVE)", "SectionTitle")
	_label(v, "Removes the muscles a nerve or branch supplies (Gray 1918 links) and shows the joint torque left. "
		+ "The motor effect in this model only: passive force stays; no atrophy, adaptation or sensory loss.", "Muted")
	lesion_target = OptionButton.new()
	lesion_target.add_item("No lesion")
	lesion_target.set_item_metadata(0, "none")
	lesion_target.tooltip_text = "Connect the live link to list the nerves and branches"
	v.add_child(lesion_target)
	lesion_shared = OptionButton.new()
	lesion_shared.add_item("Shared muscles: keep (default)")
	lesion_shared.set_item_metadata(0, "keep")
	lesion_shared.add_item("Shared muscles: remove")
	lesion_shared.set_item_metadata(1, "remove")
	lesion_shared.tooltip_text = "Flexor digitorum profundus is supplied by two nerves with no split by digit in the " \
		+ "source. Keep and remove are the two bounds."
	v.add_child(lesion_shared)
	var apply := Button.new()
	apply.text = "Apply lesion"
	apply.pressed.connect(func() -> void:
		set_lesion(str(lesion_target.get_item_metadata(lesion_target.selected)),
			str(lesion_shared.get_item_metadata(lesion_shared.selected))))
	v.add_child(apply)
	lesion_readout = RichTextLabel.new()
	lesion_readout.bbcode_enabled = true
	lesion_readout.fit_content = true
	lesion_readout.custom_minimum_size = Vector2(0, 60)
	v.add_child(lesion_readout)


func set_lesion(target: String, shared: String = "keep") -> bool:
	return main.live_client.send({"type": "set_lesion", "target": target, "shared": shared})


func _direction(joint_name: String, sign_key: String) -> String:
	var j: Dictionary = main._joint(joint_name)
	var d: Variant = j.get("positive_direction" if sign_key == "positive" else "negative_direction")
	return str(d) if d != null else sign_key


func lesion_text(lesion: Dictionary) -> String:
	## The joint directions that lose most of their active torque, weakest first.
	var rows: Array = []
	var frac: Dictionary = lesion.get("capacity_fraction", {})
	for jn in frac:
		for k in frac[jn]:
			var f: Variant = frac[jn][k]
			if f != null and float(f) < 0.5:
				rows.append([float(f), jn, k])
	var order: Dictionary = {}
	for i in main.inventory.get("joints", []).size():
		order[main.inventory["joints"][i]["name"]] = i
	# weakest first; ties (e.g. many at 0 %) in the model's joint order, wrist first
	rows.sort_custom(func(a: Array, b: Array) -> bool:
		if absf(a[0] - b[0]) > 1e-9:
			return a[0] < b[0]
		return int(order.get(a[1], 99)) < int(order.get(b[1], 99)))
	var t := "[b]Lesion: %s[/b] (%s; shared muscles %s). %d actuators removed.\n" % [lesion["target"], lesion["kind"],
		lesion["shared"], (lesion["removed"] as Array).size()]
	if rows.is_empty():
		t += "No joint direction falls below 50 % of its active torque.\n"
	for r in rows.slice(0, 12):
		var col := UiTheme.DANGER if r[0] < 0.1 else UiTheme.WARN
		t += "[color=#%s]%3.0f %%[/color]  %s: %s\n" % [col.to_html(false), maxf(r[0], 0.0) * 100.0 + 0.0,
			str(main._joint(r[1]).get("canonical_name", r[1])), _direction(r[1], r[2])]
	if not (lesion["shared_parts"] as Array).is_empty():
		t += "[color=#%s]Shared with another nerve (%s): %s[/color]\n" % [UiTheme.TEXT_MUTED.to_html(false), lesion["shared"],
			", ".join(PackedStringArray(lesion["shared_parts"]))]
	t += ("[color=#%s]Active isometric torque at the current posture, %% of intact. Not represented in this model, "
		+ "so never counted: supinator, biceps, brachioradialis, opponens digiti minimi.[/color]") % UiTheme.TEXT_MUTED.to_html(false)
	return t


func set_neural(fields: Dictionary) -> bool:
	var msg := {"type": "set_neural"}
	msg.merge(fields)
	return main.live_client.send(msg)


# ---------------- live link events ----------------
func _on_tab_changed(i: int) -> void:
	var title := tabs.get_tab_title(i)
	if not main.live_client.is_live():
		return
	if title == "Muscles":
		main.live_client.send({"type": "set_mode", "mode": "muscle"})
	elif title == "Neural":
		main.live_client.send({"type": "set_mode", "mode": "neural"})
		main._plot_joint("flexion_r")      # the controlled joint


func on_hello(msg: Dictionary) -> void:
	lesion_target.clear()
	lesion_target.add_item("No lesion")
	lesion_target.set_item_metadata(0, "none")
	for tgt in msg.get("lesion_targets", []):
		lesion_target.add_item("%s (%s)" % [tgt["name"], tgt["kind"]])
		lesion_target.set_item_metadata(lesion_target.item_count - 1, tgt["id"])
	lesion_target.tooltip_text = "Nerve or branch to remove"
	var grid: VBoxContainer = tabs.get_node("Muscles").get_child(0).get_node("Groups")
	for c in grid.get_children():
		c.queue_free()
	group_sliders.clear()
	var groups: Dictionary = msg.get("groups", {})
	for g in groups:
		var row := HBoxContainer.new()
		grid.add_child(row)
		var l := _label(row, str(g).replace("_", " "))
		l.custom_minimum_size = Vector2(110, 0)
		l.autowrap_mode = TextServer.AUTOWRAP_OFF
		l.tooltip_text = ", ".join(PackedStringArray(groups[g]))
		var group_name: String = g
		group_sliders[g] = _slider(row, 0.0, 1.0, 0.01, 0.0, func(x: float) -> void: set_group(group_name, x))
	var n: Dictionary = msg.get("neural", {})
	var r: Array = n.get("target_flexion_range_rad", [-1.0, 1.0])
	_quiet = true
	target_slider.min_value = rad_to_deg(r[0])
	target_slider.max_value = rad_to_deg(r[1])
	_apply_config(n.get("defaults", {}))
	_quiet = false
	delay_slider.max_value = int(n.get("max_delay_steps", 240))
	muscle_status.text = "Live. Muscle mode runs the reference model (forearm fixed)."
	var g: Dictionary = n.get("gains", {})
	neural_status.text = "Live. Scenario: M3 wrist, other joints braced. PID gains kp %s, ki %s, kd %s (M3 rule)." % [
		str(g.get("kp")), str(g.get("ki")), str(g.get("kd"))]


func _apply_config(c: Dictionary) -> void:
	if c.is_empty():
		return
	var dt: float = main.live_client.hello.get("neural", {}).get("timestep_s", 0.0005)
	target_slider.set_value_no_signal(rad_to_deg(float(c.get("target_flexion_rad", 0.35))))
	target_value.text = "%.0f°" % target_slider.value
	feedback_check.set_pressed_no_signal(bool(c.get("feedback", true)))
	delay_slider.set_value_no_signal(int(c.get("delay_steps", 0)))
	delay_value.text = "%.0f ms" % (delay_slider.value * dt * 1000.0)
	reflex_check.set_pressed_no_signal(bool(c.get("stretch_reflex", false)))
	gain_slider.set_value_no_signal(float(c.get("reflex_gain_scale", 1.0)))
	gain_value.text = "%.2f" % gain_slider.value
	pool_check.set_pressed_no_signal(bool(c.get("motor_unit_pool", false)))


func on_reply(msg: Dictionary) -> void:
	if msg.get("type") == "ack":
		_apply_config(msg.get("state", {}).get("neural_config", {}))
		# keep the lesion controls in step with the server's state
		var les: Variant = msg.get("state", {}).get("lesion")
		var want := "none" if not (les is Dictionary) else str((les as Dictionary)["target"])
		for i in lesion_target.item_count:
			if str(lesion_target.get_item_metadata(i)) == want:
				lesion_target.select(i)
		if les is Dictionary:
			lesion_shared.select(0 if (les as Dictionary)["shared"] == "keep" else 1)
		if msg.get("command") == "reset":
			_quiet = true
			for g in group_sliders:
				(group_sliders[g] as HSlider).set_value_no_signal(0.0)
			selected_slider.set_value_no_signal(0.0)
			excitation.clear()
			_quiet = false
	elif msg.get("type") == "error":
		main.show_live_status("Rejected: %s" % str(msg.get("message", "")), true)


func on_frame(msg: Dictionary) -> void:
	# nerve lesion: grey the removed muscles; refresh the capacity text a few times per second
	var lesion: Variant = msg.get("lesion")
	main.lesioned.clear()
	main.lesion_target = str((lesion as Dictionary)["target"]) if lesion is Dictionary else ""
	if lesion is Dictionary:
		for a in (lesion as Dictionary)["removed"]:
			main.lesioned[a] = true
		lesion_frames += 1
		if lesion_frames % 10 == 1:
			lesion_readout.text = lesion_text(lesion)
	elif lesion_readout.text != "":
		lesion_readout.text = ""
		lesion_frames = 0
	var f: Dictionary = msg["frame"]
	# muscle studio: the selected muscle and its tension history
	var m: String = main.selected_muscle
	if m != shown_muscle:
		shown_muscle = m
		selected_label.text = "%s: excitation sent to MuJoCo" % m if m != "" else "Select a muscle in the list on the right."
	if m != "" and f["muscles"].has(m):
		var row: Dictionary = f["muscles"][m]
		selected_label.text = "%s  excitation %.0f %%  activation %.0f %%  tension %.1f N" % [
			m, float(row["control"]) * 100.0, float(row["activation"]) * 100.0, float(row["tension_N"])]
		if not selected_slider.has_meta("dragging"):
			_quiet = true
			selected_slider.set_value_no_signal(float(row["control"]))
			_quiet = false
		var t := PackedFloat32Array()
		var v := PackedFloat32Array()
		for h in main.live_history:
			t.append(h["time_s"])
			v.append(h["muscles"][m]["tension_N"])
		var peak: float = main._actuator(m).get("peak_force_N", 1.0)
		force_plot.call("set_series", t, v, "N", peak)
	# neural studio readout
	var n: Variant = msg.get("neural")
	if n is Dictionary:
		var nd: Dictionary = n
		var sensed: Variant = nd.get("sensed_flexion_rad")
		var txt := "[b]Wrist flexion[/b]  target %.1f°   actual %.1f°   sensed %s   error %.1f°\n" % [
			rad_to_deg(nd["target_flexion_rad"]), rad_to_deg(nd["true_flexion_rad"]),
			("%.1f°" % rad_to_deg(sensed)) if sensed != null else "– (feedback off)", rad_to_deg(nd["error_rad"])]
		txt += "Delay %.0f ms   real-time factor %.2f%s\n" % [float(nd["delay_s"]) * 1000.0, float(msg["realtime_factor"]),
			"   [color=#%s]DIVERGED: reset[/color]" % UiTheme.DANGER.to_html(false) if msg.get("diverged", false) else ""]
		txt += "\n[b]Wrist muscles[/b]  drive / excitation%s\n" % ("  / units recruited of %d" % int(nd["units_total"]) if nd["config"]["motor_unit_pool"] else "")
		for mus in nd["wrist_muscles"]:
			var w: Dictionary = nd["wrist_muscles"][mus]
			txt += "%s  %.0f %% / %.0f %%%s\n" % [str(mus).trim_suffix("_r"), float(w["drive"]) * 100.0, float(w["excitation"]) * 100.0,
				("  / %d" % int(w["units_recruited"])) if w.has("units_recruited") else ""]
		var src: Dictionary = msg.get("sources", {})
		txt += "\n[color=#%s]Controller: %s. Reflex: %s. Motor units: %s. Sensed: %s.[/color]" % [
			UiTheme.TEXT_MUTED.to_html(false), src.get("neural.controller", "?"), src.get("neural.reflex", "?"),
			src.get("neural.motor_units", "?"), src.get("neural.sensed", "?")]
		readout.text = txt
