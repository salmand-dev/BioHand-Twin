## WebSocket client for the live link (docs/LIVE_LINK.md, protocol 1). It only moves messages: the simulation
## runs in the Python server, never here. Connects to the loopback interface only.
extends Node

signal hello_received(msg: Dictionary)
signal frame_received(msg: Dictionary)
signal reply_received(msg: Dictionary)
signal status_changed(text: String)

const PROTOCOL := 1
const DEFAULT_URL := "ws://127.0.0.1:8765"

var peer: WebSocketPeer
var url := DEFAULT_URL
var hello: Dictionary = {}
var last_state := WebSocketPeer.STATE_CLOSED
var frames_received := 0


func connect_to(target: String = DEFAULT_URL) -> bool:
	if not (target.begins_with("ws://127.0.0.1:") or target.begins_with("ws://localhost:")):
		status_changed.emit("Refused: the live link is local only (%s)" % target)
		return false
	close()
	url = target
	peer = WebSocketPeer.new()
	peer.inbound_buffer_size = 1 << 22
	var err := peer.connect_to_url(url)
	if err != OK:
		status_changed.emit("Cannot connect to %s (error %d)" % [url, err])
		peer = null
		return false
	status_changed.emit("Connecting to %s ..." % url)
	return true


func close() -> void:
	if peer != null:
		peer.close()
	peer = null
	hello = {}
	last_state = WebSocketPeer.STATE_CLOSED


func is_live() -> bool:
	return peer != null and peer.get_ready_state() == WebSocketPeer.STATE_OPEN and not hello.is_empty()


func send(msg: Dictionary) -> bool:
	if peer == null or peer.get_ready_state() != WebSocketPeer.STATE_OPEN:
		return false
	return peer.send_text(JSON.stringify(msg)) == OK


func _process(_delta: float) -> void:
	if peer == null:
		return
	peer.poll()
	var state := peer.get_ready_state()
	if state != last_state:
		last_state = state
		match state:
			WebSocketPeer.STATE_OPEN:
				status_changed.emit("Connected to %s" % url)
			WebSocketPeer.STATE_CLOSED:
				status_changed.emit("Disconnected (%d). Start the server: scripts/biohand.py live" % peer.get_close_code())
				hello = {}
	if state != WebSocketPeer.STATE_OPEN:
		return
	var latest: Dictionary = {}
	while peer.get_available_packet_count() > 0:
		var parsed: Variant = JSON.parse_string(peer.get_packet().get_string_from_utf8())
		if not (parsed is Dictionary):
			continue
		var msg: Dictionary = parsed
		match str(msg.get("type", "")):
			"hello":
				if int(msg.get("protocol", -1)) != PROTOCOL:
					status_changed.emit("Server protocol %s, viewer expects %d" % [str(msg.get("protocol")), PROTOCOL])
					close()
					return
				hello = msg
				hello_received.emit(msg)
			"frame":
				latest = msg            # only the newest frame of this poll is drawn
				frames_received += 1
			_:
				reply_received.emit(msg)
	if not latest.is_empty():
		frame_received.emit(latest)
