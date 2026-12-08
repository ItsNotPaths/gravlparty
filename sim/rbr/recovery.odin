package sim

import "core:math/linalg"

// A car that is reset respawns: it waits frozen, the stage places it back on the road at its
// progress in neutral, standing still, then it stays parked with the handbrake on before the driver has it back.

RESPAWN_DELAY :: 0.5 // s frozen before the placement
RESPAWN_HOLD :: 4.0 // s parked after it
TILT_AIRBORNE :: 1.0 // s in the air after which the placement puts the car down tilted
PLACEMENT_HEIGHT :: 0.4 // m above the road
ROAD_SEARCH :: 10 // m above and below the route where a respawn looks for the road
// quaternion part about the road's direction, a roll of about 29 degrees; guess: why is not known
TILT :: 0.2617994

Driving :: struct {}
Respawning :: struct {
	delay:   Real, // s left frozen
	tilted:  bool,
}
Parked :: struct {
	hold: Real, // s left
}
Recovery_Phase :: union #no_nil {
	Driving,
	Respawning,
	Parked,
}

Recovery_State :: struct {
	phase:    Recovery_Phase,
	airborne: Real, // s with fewer than 3 wheels touching
}

// What the stage does when the wait ends: put the car back on the road at its progress (`place_car`), standing
// still in neutral.
Placement :: struct {
	tilted: bool,
}

// Counts the car's time in the air, after the body has moved.
update_recovery_timers :: proc(state: ^Recovery_State, wheels_touching: int, step: Real) {
	state.airborne = state.airborne + step if wheels_touching < 3 else 0
}

// A new car starts parked, as after a respawn.
rest_recovery :: proc() -> Recovery_State {
	return {phase = Parked{hold = RESPAWN_HOLD}}
}

// Facing along the route spline, level across it, above the road found at the spline there, or above the spline
// itself when no road was found. Cars face their -y axis.
place_car :: proc(route: []Route_Point, progress: Real, road: Maybe([3]Real), tilted: bool) -> (position: [3]Real, orientation: Quaternion) {
	back := -linalg.normalize0(route_direction(route, progress))
	side := linalg.normalize0(linalg.cross(back, [3]Real{0, 0, 1}))
	top := linalg.cross(side, back)
	axes: matrix[3, 3]Real
	axes[0], axes[1], axes[2] = side, back, top
	orientation = linalg.quaternion_from_matrix3(axes)
	position = road.? or_else route_position(route, progress)
	position += PLACEMENT_HEIGHT * top
	if tilted {
		tilt := quaternion(real = 1, imag = -TILT * back.x, jmag = -TILT * back.y, kmag = -TILT * back.z)
		orientation = linalg.normalize(tilt * orientation)
		position.z += PLACEMENT_HEIGHT
	}
	return
}

// The stage's own ground at a point, cast from ROAD_SEARCH above to as far below: the nearest face down from above, so
// a bridge over the point wins over the road under it, as in the original. Props are not ground here.
road_under :: proc(level: Level, point: [3]Real) -> Maybe([3]Real) {
	hit, found := stage_ground_cast(level, point + {0, 0, ROAD_SEARCH}, point - {0, 0, ROAD_SEARCH})
	if !found do return nil
	return hit.point
}

// A respawn asked while one is already waiting is ignored.
request_respawn :: proc(state: ^Recovery_State) {
	if _, waiting := state.phase.(Respawning); waiting do return
	state.phase = Respawning {
		delay   = RESPAWN_DELAY,
		tilted  = state.airborne > TILT_AIRBORNE,
	}
}

// Gives the placement in the step the wait ends.
update_respawn :: proc(state: ^Recovery_State, step: Real) -> Maybe(Placement) {
	switch &phase in state.phase {
	case Driving:
	case Respawning:
		phase.delay -= step
		if phase.delay > 0 do return nil
		placement := Placement {
			tilted = phase.tilted,
		}
		state.phase = Parked {
			hold = RESPAWN_HOLD,
		}
			return placement
	case Parked:
		phase.hold -= step
		if phase.hold <= 0 do state.phase = Driving{}
	}
	return nil
}

// Until the hold ends the driver's inputs are held: handbrake on, everything else off.
held_controls :: proc(state: Recovery_State, controls: Controls) -> Controls {
	if _, driving := state.phase.(Driving); driving do return controls
	return {handbrake = 1}
}
