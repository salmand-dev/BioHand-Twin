## Small line plot of one live value over the recent history (e.g. a muscle's tension in N).
## Display only: the values come from the live frames.
extends Control

var times: PackedFloat32Array = PackedFloat32Array()
var values: PackedFloat32Array = PackedFloat32Array()
var unit := ""
var y_max := 1.0


func set_series(t: PackedFloat32Array, v: PackedFloat32Array, unit_label: String, upper: float) -> void:
	times = t
	values = v
	unit = unit_label
	y_max = maxf(upper, 1e-6)
	queue_redraw()


func _draw() -> void:
	var r := Rect2(Vector2(40, 6), size - Vector2(48, 22))
	draw_rect(r, UiTheme.SURFACE_RAISED)
	var font := get_theme_default_font()
	var fs := UiTheme.FONT_SMALL
	draw_string(font, Vector2(2, r.position.y + fs), "%.0f %s" % [y_max, unit], HORIZONTAL_ALIGNMENT_LEFT, -1, fs, UiTheme.TEXT_MUTED)
	draw_string(font, Vector2(2, r.end.y), "0", HORIZONTAL_ALIGNMENT_LEFT, -1, fs, UiTheme.TEXT_MUTED)
	if times.size() < 2:
		draw_string(font, r.position + Vector2(8, r.size.y / 2), "Waiting for live frames", HORIZONTAL_ALIGNMENT_LEFT, -1, fs, UiTheme.TEXT_MUTED)
		return
	var t0 := times[0]
	var t1 := maxf(times[times.size() - 1], t0 + 1e-6)
	var pts := PackedVector2Array()
	for i in times.size():
		var x := r.position.x + (times[i] - t0) / (t1 - t0) * r.size.x
		var y := r.end.y - clampf(values[i] / y_max, 0.0, 1.0) * r.size.y
		pts.append(Vector2(x, y))
	draw_polyline(pts, UiTheme.PLOT_LINE, 1.5, true)
	draw_string(font, Vector2(r.position.x, size.y - 2), "last %.1f s" % (t1 - t0), HORIZONTAL_ALIGNMENT_LEFT, -1, fs, UiTheme.TEXT_MUTED)
