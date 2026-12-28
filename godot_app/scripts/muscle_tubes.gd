## Muscle paths drawn as tubes. Display only: the centre line of every tube is the muscle path MuJoCo
## computes (muscle_paths_godot in the telemetry), so the tubes move exactly as the physics does.
##
## What the tube does NOT show: anatomical shape or thickness. The model has rigid tendons and no fibre/tendon
## split, so the tube has one radius along its whole length. The radius only encodes the muscle's peak force:
## r = RADIUS_BASE + RADIUS_PER_SQRT_N * sqrt(F_max), a visual scale chosen so that every muscle stays visible.
extends RefCounted

const SIDES := 8
const RADIUS_BASE := 0.0003            # m
const RADIUS_PER_SQRT_N := 0.00012     # m per sqrt(N)


static func radius_for(peak_force_n: float) -> float:
	return RADIUS_BASE + RADIUS_PER_SQRT_N * sqrt(maxf(peak_force_n, 0.0))


static func _points(raw: Array) -> PackedVector3Array:
	## Path points without consecutive duplicates (wrapping can repeat a point).
	var out := PackedVector3Array()
	for p in raw:
		var v := Vector3(p[0], p[1], p[2])
		if out.is_empty() or out[out.size() - 1].distance_to(v) > 1e-6:
			out.append(v)
	return out


static func build_arrays(paths: Dictionary, colors: Dictionary, radii: Dictionary) -> Array:
	## Mesh arrays (vertices, normals, colours, indices) with every tube; an empty index array means nothing to draw.
	## Each path point gets one ring of SIDES vertices, shared by the two segments that meet there.
	var verts := PackedVector3Array()
	var norms := PackedVector3Array()
	var cols := PackedColorArray()
	var idx := PackedInt32Array()
	var cosines := PackedFloat32Array()
	var sines := PackedFloat32Array()
	for k in SIDES:
		cosines.append(cos(TAU * float(k) / SIDES))
		sines.append(sin(TAU * float(k) / SIDES))
	for muscle_name in paths:
		var pts := _points(paths[muscle_name])
		if pts.size() < 2:
			continue
		var col: Color = colors.get(muscle_name, Color.WHITE)
		var r: float = radii.get(muscle_name, RADIUS_BASE)
		var base := verts.size()
		var last := pts.size() - 1
		var normal := Vector3.ZERO
		for i in pts.size():
			# parallel-transported frame, so the tube does not twist along the path
			var t := (pts[mini(i + 1, last)] - pts[maxi(i - 1, 0)]).normalized()
			if normal == Vector3.ZERO:
				var ref := Vector3.UP if absf(t.dot(Vector3.UP)) < 0.9 else Vector3.RIGHT
				normal = t.cross(ref).normalized()
			else:
				var projected := normal - t * normal.dot(t)
				if projected.length() > 1e-6:
					normal = projected.normalized()
			var binormal := t.cross(normal).normalized()
			for k in SIDES:
				var n := normal * cosines[k] + binormal * sines[k]
				verts.append(pts[i] + n * r)
				norms.append(n)
				cols.append(col)
		for i in last:
			var a := base + i * SIDES
			var b := a + SIDES
			for k in SIDES:
				var k2 := (k + 1) % SIDES
				idx.append_array(PackedInt32Array([a + k, b + k, b + k2, a + k, b + k2, a + k2]))
	var arrays := []
	arrays.resize(Mesh.ARRAY_MAX)
	arrays[Mesh.ARRAY_VERTEX] = verts
	arrays[Mesh.ARRAY_NORMAL] = norms
	arrays[Mesh.ARRAY_COLOR] = cols
	arrays[Mesh.ARRAY_INDEX] = idx
	return arrays
