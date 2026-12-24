extends SceneTree
## Records what the autopilot in the game commanded, step by step, and where that took the stage, so sim/body.js (a JavaScript
## copy of that body) can fly the same commands and be compared (test/physics.test.js). Run it in the game, not here:
##   "$GODOT" --headless --xr-mode off --path <repo> --script <landbench>/tools/record_from_game.gd -- --out=<landbench>/test/fixtures
const Pilot = preload("res://src/pilot.gd")

class Recorded extends Pilot:
	var by_air := Vector3.ZERO
	func _steer(q: float, push: Vector3) -> Vector3:
		var out := super(q, push)
		by_air = att.inverse() * out - Vector3(-push.z, 0, push.x) * float(craft.com)
		if thrust_now > 1.0e5: by_air -= _lever()
		var most: float = clampf(q, 0.0, 60000.0) * float(craft.fins)
		by_air /= Vector3(maxf(most, 1.0), maxf(most * 0.3 + thrust_now * 0.05, 1.0), maxf(most, 1.0))
		return out

func _init() -> void:
	var out := "."
	for arg in OS.get_cmdline_user_args(): out = arg.trim_prefix("--out=")
	for row in [["booster", 3, "strong"], ["ship", 6, "strong"]]:
		var first := Pilot.new(row[0], row[1], row[2])
		while first.ignited == INF: first.run_to(first.t + 0.05)
		var p := Recorded.new(row[0], row[1], row[2])
		p.run_to(first.ignited - 5.0)
		var began: float = p.t
		var start := {"position": _v(p.pos), "velocity": _v(p.vel), "x": _v(p.att.x), "y": _v(p.att.y), "spin": _v(p.spin), "fuel": p.fuel,
			"strength": p.engines.map(func(e): return snappedf(e.strength, 1e-6))}
		var commands := []
		var states := []
		var hurt := false
		while p.outcome == "" and p.t < p.craft.end:
			if not hurt and p.t - p.ignited > 4.0: hurt = p.kill_engine()
			p._step()
			if p.outcome != "": break
			var mask := 0
			for i in p.engines.size(): mask |= int(p.engines[i].on) << i
			commands.append([mask, snappedf(p.throttle, 1e-5), snappedf(p.gimbal.x, 1e-6), snappedf(p.gimbal.y, 1e-6),
				snappedf(p.by_air.x, 1e-5), snappedf(p.by_air.y, 1e-5), snappedf(p.by_air.z, 1e-5), snappedf(p.wind.x, 1e-3), snappedf(p.wind.z, 1e-3)])
			if commands.size() % 100 == 0: states.append({"after": commands.size(), "position": _v(p.pos), "velocity": _v(p.vel), "x": _v(p.att.x), "y": _v(p.att.y), "spin": _v(p.spin), "fuel": p.fuel})
		var file := FileAccess.open("%s/%s.json" % [out, row[0]], FileAccess.WRITE)
		file.store_string(JSON.stringify({"stage": row[0], "start": start, "outcome": p.outcome, "seconds": p.t - began, "commands": commands, "states": states}))
		print("RESULT %s %s after %.2f s, %d steps, touch %s" % [row[0], p.outcome, p.t - began, commands.size(), p.touch])
	quit()

func _v(v: Vector3) -> Array: return [snappedf(v.x, 1e-6), snappedf(v.y, 1e-6), snappedf(v.z, 1e-6)]
