## Illustrative anatomical nerve shapes (N2): Z-Anatomy nerves (CC BY-SA 4.0, derived from BodyParts3D) fitted to this
## skeleton and carried by its bones. Display only; the model has no nerves.
##
## The asset (res://local_assets/anatomy_nerves.json, gitignored) is written by scripts/n2_fit_nerves.py. Each vertex
## follows its nearest bone body a, blended with the second nearest b: position = (1 - w)·X_a(local_a) + w·X_b(local_b)
## (simulation/mesh_fit.py, bind_rigid / reconstruct_rigid; tests/test_n2_fit_pipeline.py compares the two).
##
## Two equivalent builds, as for the muscle shapes: ``build`` here (the reference), ``update_gpu`` in a vertex shader.
extends RefCounted

const ShapeSkin := preload("res://scripts/shape_skin.gd")     # the shared tissue shader functions

var objects: Array = []
var bodies: Array = []
var attribution := ""
var status := ""
var gpu_mesh := ArrayMesh.new()
var gpu_material := ShaderMaterial.new()
var gpu_vertices := 0
var body_texture: ImageTexture
var color_texture: ImageTexture

const SHADER := """
shader_type spatial;
render_mode cull_back;
uniform sampler2D body_data : filter_nearest;
uniform sampler2D object_colors : filter_nearest;
uniform bool plain = false;                     // flat colour, for the comparison with the reference build
varying vec3 shade;
varying vec3 rest;                              // position in the bone's frame (m): the streaks move with the nerve
""" + ShapeSkin.TISSUE_SHADER + """

vec3 place(int k, vec3 p) {
	return texelFetch(body_data, ivec2(0, k), 0).xyz + texelFetch(body_data, ivec2(1, k), 0).xyz * p.x
		+ texelFetch(body_data, ivec2(2, k), 0).xyz * p.y + texelFetch(body_data, ivec2(3, k), 0).xyz * p.z;
}

vec3 turn(int k, vec3 v) {
	return texelFetch(body_data, ivec2(1, k), 0).xyz * v.x + texelFetch(body_data, ivec2(2, k), 0).xyz * v.y
		+ texelFetch(body_data, ivec2(3, k), 0).xyz * v.z;
}

void vertex() {
	int a = int(CUSTOM0.x + 0.5);
	int b = int(CUSTOM0.y + 0.5);
	float w = CUSTOM0.z;
	rest = CUSTOM1.xyz;
	shade = texelFetch(object_colors, ivec2(int(CUSTOM0.w + 0.5), 0), 0).rgb;
	VERTEX = mix(place(a, CUSTOM1.xyz), place(b, CUSTOM2.xyz), w);
	NORMAL = normalize(mix(turn(a, CUSTOM3.xyz), turn(b, vec3(CUSTOM1.w, CUSTOM2.w, UV.x)), w));
}

void fragment() {
	ALBEDO = shade;
	ROUGHNESS = 0.5;
	if (!plain) {
		// faint, a display convention; none where a pixel cannot show it, nor where the nerve passes from one bone's
		// frame to the next (rest jumps there)
		float px = length(fwidth(rest));
		float streak = mix(noise3(rest * vec3(900.0, 220.0, 900.0)), 0.5, smoothstep(0.0004, 0.0010, px));
		ALBEDO = pow(shade, vec3(2.2)) * mix(0.86, 1.12, streak);
		ROUGHNESS = 0.36;
		NORMAL = bump(NORMAL, VERTEX, streak, 0.0003);
	}
}
"""


func load_asset(path: String) -> bool:
	if not FileAccess.file_exists(path):
		return false
	var doc: Variant = JSON.parse_string(FileAccess.get_file_as_string(path))
	if not (doc is Dictionary):
		return false
	attribution = str(doc.get("attribution", ""))
	status = str(doc.get("status", ""))
	bodies = doc.get("bodies", [])
	objects.clear()
	for o in doc.get("objects", []):
		objects.append({"name": o["name"], "nerve": o["nerve"], "branch": o["branch"],
			"faces": PackedInt32Array(o["faces"]), "a": PackedInt32Array(o["a"]), "b": PackedInt32Array(o["b"]),
			"w": PackedFloat32Array(o["w"]), "local_a": _vec3s(o["local_a"]), "local_b": _vec3s(o["local_b"]),
			"normal_a": _vec3s(o["normal_a"]), "normal_b": _vec3s(o["normal_b"])})
	_build_gpu_mesh()
	return not objects.is_empty()


static func _vec3s(flat: Array) -> PackedVector3Array:
	var out := PackedVector3Array()
	for i in range(0, flat.size(), 3):
		out.append(Vector3(flat[i], flat[i + 1], flat[i + 2]))
	return out


func _poses(f: Dictionary) -> Array:
	## [origin, basis] per asset body for one telemetry frame; empty if a body is missing.
	var bg: Dictionary = f.get("bodies_godot", {})
	var out: Array = []
	for name in bodies:
		if not bg.has(name):
			return []
		var p: Array = bg[name]["pos"]
		var q: Array = bg[name]["quat_xyzw"]
		out.append([Vector3(p[0], p[1], p[2]), Basis(Quaternion(q[0], q[1], q[2], q[3]))])
	return out


func build(mesh: ArrayMesh, f: Dictionary, colors: Array) -> int:
	## Reference build: every vertex computed here. ``colors`` has one Color per object (or is empty: white).
	mesh.clear_surfaces()
	var poses := _poses(f)
	if poses.is_empty() or objects.is_empty():
		return 0
	var verts := PackedVector3Array()
	var norms := PackedVector3Array()
	var cols := PackedColorArray()
	var idx := PackedInt32Array()
	for oi in objects.size():
		var o: Dictionary = objects[oi]
		var base := verts.size()
		var col: Color = colors[oi] if oi < colors.size() else Color.WHITE
		var a: PackedInt32Array = o["a"]
		var b: PackedInt32Array = o["b"]
		var w: PackedFloat32Array = o["w"]
		var la: PackedVector3Array = o["local_a"]
		var lb: PackedVector3Array = o["local_b"]
		var na: PackedVector3Array = o["normal_a"]
		var nb: PackedVector3Array = o["normal_b"]
		for v in a.size():
			var pa: Array = poses[a[v]]
			var pb: Array = poses[b[v]]
			var xa: Vector3 = pa[0] + (pa[1] as Basis) * la[v]
			var xb: Vector3 = pb[0] + (pb[1] as Basis) * lb[v]
			verts.append(xa.lerp(xb, w[v]))
			norms.append(((pa[1] as Basis) * na[v]).lerp((pb[1] as Basis) * nb[v], w[v]).normalized())
			cols.append(col)
		var faces: PackedInt32Array = o["faces"]
		for j in range(0, faces.size(), 3):          # OBJ-style winding -> Godot's clockwise front faces
			idx.append_array(PackedInt32Array([faces[j] + base, faces[j + 2] + base, faces[j + 1] + base]))
	var arrays := []
	arrays.resize(Mesh.ARRAY_MAX)
	arrays[Mesh.ARRAY_VERTEX] = verts
	arrays[Mesh.ARRAY_NORMAL] = norms
	arrays[Mesh.ARRAY_COLOR] = cols
	arrays[Mesh.ARRAY_INDEX] = idx
	mesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, arrays)
	return verts.size()


func _build_gpu_mesh() -> void:
	## Static mesh: CUSTOM0 = (a, b, w, object), CUSTOM1 = (local_a, normal_b.x), CUSTOM2 = (local_b, normal_b.y),
	## CUSTOM3 = (normal_a, 0), UV.x = normal_b.z.
	var c0 := PackedFloat32Array()
	var c1 := PackedFloat32Array()
	var c2 := PackedFloat32Array()
	var c3 := PackedFloat32Array()
	var uv := PackedVector2Array()
	var verts := PackedVector3Array()
	var idx := PackedInt32Array()
	for oi in objects.size():
		var o: Dictionary = objects[oi]
		var base := verts.size()
		var a: PackedInt32Array = o["a"]
		var b: PackedInt32Array = o["b"]
		var w: PackedFloat32Array = o["w"]
		var la: PackedVector3Array = o["local_a"]
		var lb: PackedVector3Array = o["local_b"]
		var na: PackedVector3Array = o["normal_a"]
		var nb: PackedVector3Array = o["normal_b"]
		for v in a.size():
			c0.append_array(PackedFloat32Array([a[v], b[v], w[v], oi]))
			c1.append_array(PackedFloat32Array([la[v].x, la[v].y, la[v].z, nb[v].x]))
			c2.append_array(PackedFloat32Array([lb[v].x, lb[v].y, lb[v].z, nb[v].y]))
			c3.append_array(PackedFloat32Array([na[v].x, na[v].y, na[v].z, 0.0]))
			uv.append(Vector2(nb[v].z, 0.0))
			verts.append(la[v])
		var faces: PackedInt32Array = o["faces"]
		for j in range(0, faces.size(), 3):
			idx.append_array(PackedInt32Array([faces[j] + base, faces[j + 2] + base, faces[j + 1] + base]))
	gpu_vertices = verts.size()
	gpu_mesh.clear_surfaces()
	if verts.is_empty():
		return
	var arrays := []
	arrays.resize(Mesh.ARRAY_MAX)
	arrays[Mesh.ARRAY_VERTEX] = verts
	arrays[Mesh.ARRAY_TEX_UV] = uv
	arrays[Mesh.ARRAY_CUSTOM0] = c0
	arrays[Mesh.ARRAY_CUSTOM1] = c1
	arrays[Mesh.ARRAY_CUSTOM2] = c2
	arrays[Mesh.ARRAY_CUSTOM3] = c3
	arrays[Mesh.ARRAY_INDEX] = idx
	var fmt := (Mesh.ARRAY_CUSTOM_RGBA_FLOAT << Mesh.ARRAY_FORMAT_CUSTOM0_SHIFT) \
		| (Mesh.ARRAY_CUSTOM_RGBA_FLOAT << Mesh.ARRAY_FORMAT_CUSTOM1_SHIFT) \
		| (Mesh.ARRAY_CUSTOM_RGBA_FLOAT << Mesh.ARRAY_FORMAT_CUSTOM2_SHIFT) \
		| (Mesh.ARRAY_CUSTOM_RGBA_FLOAT << Mesh.ARRAY_FORMAT_CUSTOM3_SHIFT)
	gpu_mesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, arrays, [], {}, fmt)
	gpu_mesh.custom_aabb = AABB(Vector3(-2, -2, -2), Vector3(4, 4, 4))     # vertices move in the shader
	var shader := Shader.new()
	shader.code = SHADER
	gpu_material.shader = shader
	body_texture = ImageTexture.create_from_image(Image.create_empty(4, bodies.size(), false, Image.FORMAT_RGBAF))
	color_texture = ImageTexture.create_from_image(Image.create_empty(objects.size(), 1, false, Image.FORMAT_RGBAF))
	gpu_material.set_shader_parameter("body_data", body_texture)
	gpu_material.set_shader_parameter("object_colors", color_texture)


func update_gpu(f: Dictionary, colors: Array) -> int:
	## Writes the body poses and object colours for one telemetry frame. Returns the vertex count (0: not drawn).
	var poses := _poses(f)
	if poses.is_empty() or objects.is_empty():
		return 0
	var data := PackedFloat32Array()
	for p in poses:
		var o: Vector3 = p[0]
		var bs: Basis = p[1]
		data.append_array(PackedFloat32Array([o.x, o.y, o.z, 0.0, bs.x.x, bs.x.y, bs.x.z, 0.0,
			bs.y.x, bs.y.y, bs.y.z, 0.0, bs.z.x, bs.z.y, bs.z.z, 0.0]))
	body_texture.update(Image.create_from_data(4, bodies.size(), false, Image.FORMAT_RGBAF, data.to_byte_array()))
	var cd := PackedFloat32Array()
	for oi in objects.size():
		var c: Color = colors[oi] if oi < colors.size() else Color.WHITE
		cd.append_array(PackedFloat32Array([c.r, c.g, c.b, 1.0]))
	color_texture.update(Image.create_from_data(objects.size(), 1, false, Image.FORMAT_RGBAF, cd.to_byte_array()))
	return gpu_vertices


func object_colors(base: Color, selected_nerve: String, lesion_target: String, dim: Color, grey: Color,
		bright: Color) -> Array:
	## Display rule (data/mappings/zanatomy_nerves_to_catalog.yaml): a lesioned nerve greys all its objects, a
	## lesioned branch only its own object; a selected nerve is bright and the others dim.
	var out: Array = []
	for o in objects:
		var c := base
		if lesion_target != "" and (o["nerve"] == lesion_target or str(o["branch"]) == lesion_target):
			c = grey
		elif selected_nerve != "":
			c = bright if o["nerve"] == selected_nerve else dim
		out.append(c)
	return out
