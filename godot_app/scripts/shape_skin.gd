## Illustrative muscle bellies and tendons (N2): BodyParts3D bellies fitted to this skeleton, and tendon tubes on the
## muscle paths MuJoCo computes. Display only; the model does not compute muscle shape.
##
## The asset (res://local_assets/anatomy_shapes.json, format 2, gitignored) is written by scripts/n2_fit_meshes.py.
## The placement rule is the one in simulation/tissue_shape.py (its docstring is the definition): path frames with
## start and end references and spread twist, rounded corners, tendons that keep their length, and a belly that takes
## up the path's length change and keeps its volume.
##
## Two equivalent builds: ``build`` computes every vertex here (the reference that the headless check compares with
## Python), and ``update_gpu`` computes only the curve frames here and lets a vertex shader place the vertices with
## the same formulas (fast enough for playback; tools/check_shape_gpu.gd compares the two renderings).
##
## Colours: muscle red, tendon ivory and the fibre streaks are display conventions, not measurements. The streaks run
## along the path; real fibre (pennation) directions are not known to the model.
extends RefCounted

const UP := Vector3(0, 1, 0)
const RIGHT := Vector3(1, 0, 0)
const MIN_STEP_M := 0.001
const CORNER_M := 0.025
const CORNER_MIN_COS := 0.35
const LAM_MIN := 0.5
const LAM_MAX := 1.6
const GUIDE_POINTS := 20
const MAX_POINTS := 64          # points per curve in the GPU table (MuJoCo paths here have far fewer)
const ROWS := 4                 # per curve: (p, cum), (t, .), (n, .), tint; the free cells hold count, dL, widening, dim
const TISSUE_SHADER := """
// shared by the muscle and nerve shaders: value noise stretched along the fibres, and a bump from it
float hash3(vec3 p) {
	p = fract(p * vec3(0.1031, 0.1030, 0.0973));
	p += dot(p, p.yxz + 33.33);
	return fract((p.x + p.y) * p.z);
}

float noise3(vec3 x) {
	vec3 i = floor(x);
	vec3 f = fract(x);
	f = f * f * (3.0 - 2.0 * f);
	return mix(mix(mix(hash3(i), hash3(i + vec3(1, 0, 0)), f.x), mix(hash3(i + vec3(0, 1, 0)), hash3(i + vec3(1, 1, 0)), f.x), f.y),
		mix(mix(hash3(i + vec3(0, 0, 1)), hash3(i + vec3(1, 0, 1)), f.x), mix(hash3(i + vec3(0, 1, 1)), hash3(i + vec3(1, 1, 1)), f.x), f.y), f.z);
}

vec3 bump(vec3 n, vec3 pos, float h, float strength) {
	vec3 sx = dFdx(pos);
	vec3 sy = dFdy(pos);
	vec3 r1 = cross(sy, n);
	vec3 r2 = cross(n, sx);
	float det = dot(sx, r1);
	vec3 g = sign(det) * (dFdx(h) * r1 + dFdy(h) * r2);
	return normalize(abs(det) * n - strength * g);
}
"""
const SHADER := """
shader_type spatial;
render_mode cull_back;
uniform sampler2D path_data : filter_nearest;
uniform bool plain = false;                     // flat colour, for the comparison with the reference build
uniform vec3 belly_deep : source_color = vec3(0.46, 0.11, 0.10);
uniform vec3 belly_light : source_color = vec3(0.77, 0.32, 0.27);
uniform vec3 fascia : source_color = vec3(0.86, 0.66, 0.60);
uniform vec3 tendon_deep : source_color = vec3(0.67, 0.63, 0.56);
uniform vec3 tendon_light : source_color = vec3(0.90, 0.87, 0.81);
varying vec3 rest;                              // rest position in the tissue (arc, normal, binormal), m
varying vec4 tint;                              // rgb and how much of it replaces the natural colour
varying vec2 kind;                              // tendon share, brightness
""" + TISSUE_SHADER + """
vec4 cell(int x, int y) { return texelFetch(path_data, ivec2(x, y), 0); }

void vertex() {
	int k = int(CUSTOM0.x + 0.5);
	int y = 4 * k;
	int n = int(cell(0, y + 1).w + 0.5);
	tint = cell(0, y + 3);
	kind = vec2(CUSTOM1.w, cell(1, y + 3).x);
	rest = vec3(CUSTOM0.y, CUSTOM1.yz);
	if (n < 2) {
		VERTEX = vec3(0.0);
	} else {
		float arc = CUSTOM0.y + CUSTOM0.z * cell(0, y + 2).w;
		float lc = clamp(arc, 0.0, cell(n - 1, y).w);
		int i = 0;                                 // the last path point at or before lc (binary search)
		int last = n - 1;
		for (int s = 0; s < 6 && i < last; s++) {
			int mid = (i + last + 1) / 2;
			if (cell(mid, y).w <= lc) { i = mid; } else { last = mid - 1; }
		}
		i = min(i, n - 2);
		vec4 a = cell(i, y);
		vec4 b = cell(i + 1, y);
		float len = max(b.w - a.w, 1e-9);
		float x = clamp(lc - a.w, 0.0, len);
		vec3 d = (b.xyz - a.xyz) / len;
		float c = min(0.025, 0.5 * len);
		vec3 t0 = cell(i, y + 1).xyz;
		vec3 t1 = cell(i + 1, y + 1).xyz;
		vec3 e0 = t0 / max(dot(t0, d), 0.35) - d;
		vec3 e1 = t1 / max(dot(t1, d), 0.35) - d;
		float r0 = min(x / c, 1.0);
		float r1 = min((len - x) / c, 1.0);
		vec3 q = a.xyz + d * x + e0 * (x * (1.0 - r0) * (1.0 - r0)) - e1 * ((len - x) * (1.0 - r1) * (1.0 - r1));
		vec3 t = normalize(d + e0 * ((1.0 - r0) * (1.0 - 3.0 * r0)) + e1 * ((1.0 - r1) * (1.0 - 3.0 * r1)));
		vec3 nn = mix(cell(i, y + 2).xyz, cell(i + 1, y + 2).xyz, x / len);
		nn = normalize(nn - t * dot(nn, t));
		vec3 bb = cross(t, nn);
		float widen = 1.0 + CUSTOM0.w * (cell(1, y + 2).w - 1.0);
		vec2 centre = vec2(CUSTOM2.w, UV.x);
		vec2 side = centre + (CUSTOM1.yz - centre) * widen;
		VERTEX = q + t * (arc - lc + CUSTOM1.x) + nn * side.x + bb * side.y;
		NORMAL = normalize(t * CUSTOM2.x + nn * CUSTOM2.y + bb * CUSTOM2.z);
	}
}

void fragment() {
	if (plain) {
		ALBEDO = tint.rgb;
		ROUGHNESS = 0.55;
	} else {
		float px = length(fwidth(rest.yz));                              // fade the detail that a pixel cannot show
		float coarse = noise3(rest * vec3(26.0, 420.0, 420.0));
		float fine = mix(noise3(rest * vec3(60.0, 1300.0, 1300.0) + 7.0), 0.5, smoothstep(0.0004, 0.0010, px));
		float broad = noise3(rest * vec3(18.0, 90.0, 90.0) + 3.0);
		float fibre = 0.6 * coarse + 0.4 * fine;
		float edge = smoothstep(0.25, 0.75, kind.x + 0.55 * (coarse - 0.5) * (1.0 - abs(2.0 * kind.x - 1.0)));
		vec3 belly = mix(belly_deep, belly_light, clamp(0.15 + 0.75 * fibre + 0.35 * (broad - 0.5), 0.0, 1.0));
		belly = mix(belly, fascia, 0.35 * smoothstep(0.70, 0.88, coarse));
		vec3 cord = mix(tendon_deep, tendon_light, clamp(0.25 + 0.75 * fibre, 0.0, 1.0));
		belly = mix(belly, tint.rgb * (0.7 + 0.6 * fibre), tint.a);
		cord = mix(cord, tint.rgb, 0.45 * tint.a);
		ALBEDO = mix(belly, cord, edge) * kind.y;
		ROUGHNESS = mix(0.42, 0.34, edge);
		SPECULAR = 0.4;
		NORMAL = bump(NORMAL, VERTEX, fibre, mix(0.0009, 0.0004, edge));
	}
}
"""

var shapes: Array = []
var attribution := ""
var status := ""
# GPU build: one static mesh; per frame only a small float texture with every curve's frame changes
var gpu_mesh := ArrayMesh.new()
var gpu_material := ShaderMaterial.new()
var gpu_curves: Array = []       # [shape index, curve index] per table entry
var gpu_texture: ImageTexture
var gpu_vertices := 0


func load_asset(path: String) -> bool:
	if not FileAccess.file_exists(path):
		return false
	var doc: Variant = JSON.parse_string(FileAccess.get_file_as_string(path))
	if not (doc is Dictionary) or int(doc.get("format", 1)) != 2:
		return false                                   # an older asset: run scripts/n2_fit_meshes.py again
	attribution = str(doc.get("attribution", ""))
	status = str(doc.get("status", ""))
	shapes.clear()
	for m in doc.get("muscles", []):
		shapes.append({"id": m["id"], "actuators": m["actuators"], "guide_length": float(m["guide_length"]),
			"ref_bodies": m["ref_bodies"], "ref_local": _vectors(m["ref_local"]),
			"ref_end_bodies": m["ref_end_bodies"], "ref_end_local": _vectors(m["ref_end_local"]),
			"rest_length": PackedFloat64Array(m["rest_length"]), "belly_length": PackedFloat64Array(m["belly_length"]),
			"faces": PackedInt32Array(m["faces"]), "curve": PackedInt32Array(m["curve"]),
			"arc": PackedFloat32Array(m["arc"]), "gain": PackedFloat32Array(m["gain"]),
			"weight": PackedFloat32Array(m["weight"]), "offset": PackedFloat32Array(m["offset"]),
			"centre": PackedFloat32Array(m["centre"]), "normal": PackedFloat32Array(m["normal"]),
			"tendon": PackedFloat32Array(m["tendon"])})
	_build_gpu_mesh()
	return not shapes.is_empty()


static func _vectors(rows: Array) -> Array:
	var out: Array = []
	for r in rows:
		out.append(Vector3(r[0], r[1], r[2]))
	return out


static func _godot_faces(faces: PackedInt32Array, base: int) -> PackedInt32Array:
	## The asset's triangles are counter-clockwise seen from outside; Godot's front faces are clockwise.
	var out := PackedInt32Array()
	out.resize(faces.size())
	for j in range(0, faces.size(), 3):
		out[j] = faces[j] + base
		out[j + 1] = faces[j + 2] + base
		out[j + 2] = faces[j + 1] + base
	return out


func _build_gpu_mesh() -> void:
	## Static mesh: CUSTOM0 = (table curve, arc, gain, weight), CUSTOM1 = (offset, tendon share),
	## CUSTOM2 = (normal, centre.n), UV.x = centre.b.
	gpu_curves.clear()
	var total := 0
	for sh in shapes:
		total += (sh["arc"] as PackedFloat32Array).size()
	var c0 := PackedFloat32Array()
	var c1 := PackedFloat32Array()
	var c2 := PackedFloat32Array()
	var uv := PackedVector2Array()
	var verts := PackedVector3Array()
	c0.resize(4 * total)
	c1.resize(4 * total)
	c2.resize(4 * total)
	uv.resize(total)
	verts.resize(total)
	var idx := PackedInt32Array()
	var base := 0
	for si in shapes.size():
		var sh: Dictionary = shapes[si]
		var first := gpu_curves.size()
		for k in (sh["ref_bodies"] as Array).size():
			gpu_curves.append([si, k])
		var cu: PackedInt32Array = sh["curve"]
		var ar: PackedFloat32Array = sh["arc"]
		var ga: PackedFloat32Array = sh["gain"]
		var we: PackedFloat32Array = sh["weight"]
		var of: PackedFloat32Array = sh["offset"]
		var ce: PackedFloat32Array = sh["centre"]
		var no: PackedFloat32Array = sh["normal"]
		var te: PackedFloat32Array = sh["tendon"]
		for v in ar.size():
			var a := 4 * (base + v)
			c0[a] = first + cu[v]
			c0[a + 1] = ar[v]
			c0[a + 2] = ga[v]
			c0[a + 3] = we[v]
			c1[a] = of[3 * v]
			c1[a + 1] = of[3 * v + 1]
			c1[a + 2] = of[3 * v + 2]
			c1[a + 3] = te[v]
			c2[a] = no[3 * v]
			c2[a + 1] = no[3 * v + 1]
			c2[a + 2] = no[3 * v + 2]
			c2[a + 3] = ce[2 * v]
			uv[base + v] = Vector2(ce[2 * v + 1], 0.0)
		idx.append_array(_godot_faces(sh["faces"], base))
		base += ar.size()
	gpu_vertices = total
	gpu_mesh.clear_surfaces()
	if total == 0:
		return
	var arrays := []
	arrays.resize(Mesh.ARRAY_MAX)
	arrays[Mesh.ARRAY_VERTEX] = verts
	arrays[Mesh.ARRAY_TEX_UV] = uv
	arrays[Mesh.ARRAY_CUSTOM0] = c0
	arrays[Mesh.ARRAY_CUSTOM1] = c1
	arrays[Mesh.ARRAY_CUSTOM2] = c2
	arrays[Mesh.ARRAY_INDEX] = idx
	var fmt := (Mesh.ARRAY_CUSTOM_RGBA_FLOAT << Mesh.ARRAY_FORMAT_CUSTOM0_SHIFT) \
		| (Mesh.ARRAY_CUSTOM_RGBA_FLOAT << Mesh.ARRAY_FORMAT_CUSTOM1_SHIFT) \
		| (Mesh.ARRAY_CUSTOM_RGBA_FLOAT << Mesh.ARRAY_FORMAT_CUSTOM2_SHIFT)
	gpu_mesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, arrays, [], {}, fmt)
	gpu_mesh.custom_aabb = AABB(Vector3(-2, -2, -2), Vector3(4, 4, 4))     # vertices move in the shader
	var shader := Shader.new()
	shader.code = SHADER
	gpu_material.shader = shader
	gpu_texture = ImageTexture.create_from_image(
		Image.create_empty(MAX_POINTS, ROWS * gpu_curves.size(), false, Image.FORMAT_RGBAF))
	gpu_material.set_shader_parameter("path_data", gpu_texture)


func update_gpu(f: Dictionary, tints: Dictionary, dims: Dictionary = {}) -> int:
	## Writes every curve's frame for one telemetry frame into the shader's table. ``tints``: per actuator a colour
	## whose alpha says how much it replaces the natural tissue colour; ``dims``: per actuator a brightness factor.
	## Returns the vertex count.
	if gpu_curves.is_empty():
		return 0
	var stride := MAX_POINTS * 4
	var data := PackedFloat32Array()
	data.resize(stride * ROWS * gpu_curves.size())      # zeros: a curve with no points collapses its vertices
	var g := 0
	for sh in shapes:
		var curves := _curves(sh, f)
		for k in (sh["ref_bodies"] as Array).size():
			var row := ROWS * g * stride
			g += 1
			if curves.is_empty():
				continue
			var fr: Dictionary = curves[k]
			var p: PackedVector3Array = fr["p"]
			var n_pts := mini(p.size(), MAX_POINTS)
			var cum: PackedFloat32Array = fr["cum"]
			var tv: PackedVector3Array = fr["t"]
			var nv: PackedVector3Array = fr["n"]
			for i in n_pts:
				var a := row + i * 4
				data[a] = p[i].x
				data[a + 1] = p[i].y
				data[a + 2] = p[i].z
				data[a + 3] = cum[i]
				a += stride
				data[a] = tv[i].x
				data[a + 1] = tv[i].y
				data[a + 2] = tv[i].z
				a += stride
				data[a] = nv[i].x
				data[a + 1] = nv[i].y
				data[a + 2] = nv[i].z
			data[row + stride + 3] = float(n_pts)
			data[row + 2 * stride + 3] = fr["change"]
			data[row + 2 * stride + 7] = fr["widen"]
			var col := _tint_of(sh, k, tints)
			data[row + 3 * stride] = col.r
			data[row + 3 * stride + 1] = col.g
			data[row + 3 * stride + 2] = col.b
			data[row + 3 * stride + 3] = col.a
			data[row + 3 * stride + 4] = _dim_of(sh, k, dims)
	gpu_texture.update(Image.create_from_data(MAX_POINTS, ROWS * gpu_curves.size(), false, Image.FORMAT_RGBAF,
		data.to_byte_array()))
	return gpu_vertices


static func _tint_of(sh: Dictionary, k: int, tints: Dictionary) -> Color:
	## A path's tint is its actuator's; the shared belly of several actuators shows their mean.
	var acts: Array = sh["actuators"]
	if k < acts.size():
		return tints.get(acts[k], Color(1, 1, 1, 0))
	var sum := Color(0, 0, 0, 0)
	for a in acts:
		sum += (tints.get(a, Color(1, 1, 1, 0)) as Color) / float(acts.size())
	return sum


static func _dim_of(sh: Dictionary, k: int, dims: Dictionary) -> float:
	var acts: Array = sh["actuators"]
	if k < acts.size():
		return dims.get(acts[k], 1.0)
	var best := 0.0
	for a in acts:
		best = maxf(best, dims.get(a, 1.0))
	return best


static func _curves(sh: Dictionary, f: Dictionary) -> Array:
	## The shape's curves (its paths, then its guide) for one telemetry frame; empty if a path or a body is missing.
	var paths: Dictionary = f.get("muscle_paths_godot", {})
	var bodies: Dictionary = f.get("bodies_godot", {})
	var acts: Array = sh["actuators"]
	var rest: PackedFloat64Array = sh["rest_length"]
	var pts: Array = []
	var change: Array = []
	var mean := 0.0
	for k in acts.size():
		if not paths.has(acts[k]) or (paths[acts[k]] as Array).size() < 2:
			return []
		var p := PackedVector3Array()
		var length := 0.0
		for q in paths[acts[k]]:
			p.append(Vector3(q[0], q[1], q[2]))
			if p.size() > 1:
				length += p[p.size() - 1].distance_to(p[p.size() - 2])
		pts.append(p)
		change.append(length - rest[k])
		mean += (length - rest[k]) / acts.size()
	if sh["guide_length"] > 0.0:
		pts.append(guide(pts, sh["guide_length"] + mean))
		change.append(mean)
	var out: Array = []
	for k in pts.size():
		var b0: String = sh["ref_bodies"][k]
		var b1: String = sh["ref_end_bodies"][k]
		if not bodies.has(b0) or not bodies.has(b1):
			return []
		var fr := frames(pts[k], _basis(bodies[b0]) * (sh["ref_local"][k] as Vector3),
			_basis(bodies[b1]) * (sh["ref_end_local"][k] as Vector3))
		var belly: float = sh["belly_length"][k]
		fr["change"] = change[k]
		fr["widen"] = pow(clampf(1.0 + change[k] / belly, LAM_MIN, LAM_MAX), -0.5) if belly > 0.0 else 1.0
		out.append(fr)
	return out


static func _basis(body: Dictionary) -> Basis:
	var q: Array = body["quat_xyzw"]
	return Basis(Quaternion(q[0], q[1], q[2], q[3]).normalized())


static func guide(paths: Array, length: float) -> PackedVector3Array:
	## Mean of several paths over their first ``length`` metres (GUIDE_POINTS equal arc-length steps).
	var out := PackedVector3Array()
	out.resize(GUIDE_POINTS)
	for p in paths:
		var i := 0
		var before := 0.0
		var seg: float = p[0].distance_to(p[1])
		for j in GUIDE_POINTS:
			var at := length * j / (GUIDE_POINTS - 1)
			while at > before + seg and i < p.size() - 2:
				before += seg
				i += 1
				seg = p[i].distance_to(p[i + 1])
			out[j] += (p[i] as Vector3).lerp(p[i + 1], clampf((at - before) / maxf(seg, 1e-12), 0.0, 1.0)) / paths.size()
	return out


static func frames(raw: PackedVector3Array, ref: Vector3, ref_end: Vector3 = Vector3.ZERO) -> Dictionary:
	var p := PackedVector3Array()
	for v in raw:                                       # without sub-millimetre segments; both ends stay
		if p.is_empty() or p[p.size() - 1].distance_to(v) > MIN_STEP_M:
			p.append(v)
	if p.size() == 1:
		p.append(raw[raw.size() - 1])
	p[p.size() - 1] = raw[raw.size() - 1]
	var m := p.size() - 1
	var cum := PackedFloat32Array([0.0])
	for i in m:
		cum.append(cum[i] + p[i].distance_to(p[i + 1]))
	var t := PackedVector3Array()
	for i in m + 1:
		t.append((p[mini(i + 1, m)] - p[maxi(i - 1, 0)]).normalized())
	var n := PackedVector3Array()
	var n0 := t[0].cross(ref)
	if n0.length() < 1e-9:
		n0 = t[0].cross(UP if absf(t[0].dot(UP)) < 0.9 else RIGHT)
	n.append(n0.normalized())
	for i in range(1, m + 1):
		var q := n[i - 1] - t[i] * n[i - 1].dot(t[i])
		n.append(q.normalized() if q.length() > 1e-9 else n[i - 1])
	if ref_end != Vector3.ZERO:
		var ne := t[m].cross(ref_end)
		if ne.length() > 1e-9:
			ne = ne.normalized()
			var phi := atan2(n[m].cross(ne).dot(t[m]), n[m].dot(ne))
			for i in m + 1:
				var a := phi * cum[i] / cum[m]
				n[i] = n[i] * cos(a) + t[i].cross(n[i]) * sin(a)
	return {"p": p, "cum": cum, "t": t, "n": n}


static func curve_at(fr: Dictionary, arc: float) -> Array:
	## [position, tangent, normal, binormal] on the rounded curve (straight beyond its ends).
	var cum: PackedFloat32Array = fr["cum"]
	var p: PackedVector3Array = fr["p"]
	var tv: PackedVector3Array = fr["t"]
	var nv: PackedVector3Array = fr["n"]
	var lc := clampf(arc, 0.0, cum[cum.size() - 1])
	var i := clampi(cum.bsearch(lc, false) - 1, 0, cum.size() - 2)
	var seg := maxf(cum[i + 1] - cum[i], 1e-9)
	var x := clampf(lc - cum[i], 0.0, seg)
	var d := (p[i + 1] - p[i]) / seg
	var c := minf(CORNER_M, 0.5 * seg)
	var e0 := tv[i] / maxf(tv[i].dot(d), CORNER_MIN_COS) - d
	var e1 := tv[i + 1] / maxf(tv[i + 1].dot(d), CORNER_MIN_COS) - d
	var r0 := minf(x / c, 1.0)
	var r1 := minf((seg - x) / c, 1.0)
	var q := p[i] + d * x + e0 * (x * (1.0 - r0) * (1.0 - r0)) - e1 * ((seg - x) * (1.0 - r1) * (1.0 - r1))
	var t := (d + e0 * ((1.0 - r0) * (1.0 - 3.0 * r0)) + e1 * ((1.0 - r1) * (1.0 - 3.0 * r1))).normalized()
	var n := nv[i].lerp(nv[i + 1], x / seg)
	n = (n - t * n.dot(t)).normalized()
	return [q + t * (arc - lc), t, n, t.cross(n)]


func build(mesh: ArrayMesh, f: Dictionary, colors: Dictionary) -> int:
	## Reference build: every vertex of every shape for one telemetry frame. Returns the vertex count.
	mesh.clear_surfaces()
	var verts := PackedVector3Array()
	var norms := PackedVector3Array()
	var cols := PackedColorArray()
	var idx := PackedInt32Array()
	for sh in shapes:
		var curves := _curves(sh, f)
		if curves.is_empty():
			continue
		var base := verts.size()
		var cu: PackedInt32Array = sh["curve"]
		var ar: PackedFloat32Array = sh["arc"]
		var ga: PackedFloat32Array = sh["gain"]
		var we: PackedFloat32Array = sh["weight"]
		var of: PackedFloat32Array = sh["offset"]
		var ce: PackedFloat32Array = sh["centre"]
		var no: PackedFloat32Array = sh["normal"]
		for v in ar.size():
			var fr: Dictionary = curves[cu[v]]
			var at := curve_at(fr, ar[v] + ga[v] * float(fr["change"]))
			var widen: float = 1.0 + we[v] * (float(fr["widen"]) - 1.0)
			var cn := ce[2 * v]
			var cb := ce[2 * v + 1]
			verts.append((at[0] as Vector3) + (at[1] as Vector3) * of[3 * v]
				+ (at[2] as Vector3) * (cn + (of[3 * v + 1] - cn) * widen)
				+ (at[3] as Vector3) * (cb + (of[3 * v + 2] - cb) * widen))
			norms.append(((at[1] as Vector3) * no[3 * v] + (at[2] as Vector3) * no[3 * v + 1]
				+ (at[3] as Vector3) * no[3 * v + 2]).normalized())
			cols.append(_tint_of(sh, cu[v], colors))
		idx.append_array(_godot_faces(sh["faces"], base))
	if verts.is_empty():
		return 0
	var arrays := []
	arrays.resize(Mesh.ARRAY_MAX)
	arrays[Mesh.ARRAY_VERTEX] = verts
	arrays[Mesh.ARRAY_NORMAL] = norms
	arrays[Mesh.ARRAY_COLOR] = cols
	arrays[Mesh.ARRAY_INDEX] = idx
	mesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, arrays)
	return verts.size()
