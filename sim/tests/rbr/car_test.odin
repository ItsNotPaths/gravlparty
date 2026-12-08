package tests

import "core:math/linalg"
import "core:testing"
import sim "../../rbr"

STEERING :: sim.Steering{lock = 2.35, rack_ratio = 0.04}
STEERING_STEP :: sim.Real(1.0 / 256)

@(test)
steering_follows_at_a_limited_rate :: proc(test: ^testing.T) {
	state := sim.Steering_State{turn = -1, rack = -2.35 * 0.04}
	steps := 0
	for state.turn < 1 && steps < 1000 {
		before := state.rack
		sim.update_steering(STEERING, &state, 1, STEERING_STEP)
		testing.expect(test, abs(state.rack_rate - (state.rack - before) / STEERING_STEP) < 1e-3)
		steps += 1
	}
	testing.expect_value(test, steps, 26) // lock to lock in 0.1 s: 2 / (20 * STEERING_STEP), rounded up
	testing.expect_value(test, state.turn, 1)
	testing.expect(test, abs(state.rack - 2.35 * 0.04) < 1e-6)

	sim.update_steering(STEERING, &state, 1, STEERING_STEP)
	testing.expect_value(test, state.rack_rate, 0)

	// a small correction lands at once, not at the full rate
	sim.update_steering(STEERING, &state, 0.99, STEERING_STEP)
	testing.expect_value(test, state.turn, 0.99)
	sim.update_steering(STEERING, &state, -1, STEERING_STEP)
	testing.expect(test, abs(state.turn - (0.99 - 20 * STEERING_STEP)) < 1e-6)
}

DRAG_AREA :: sim.Real(0.5 * 2.0) // the Xsara: drag coefficient 0.5, front area 2 m2

@(test)
air_drag_grows_with_the_square_of_speed :: proc(test: ^testing.T) {
	state := sim.Body_State{orientation = 1, velocity = {10, -20, 0}}
	slow, _ := sim.air_drag(DRAG_AREA, state)
	state.velocity *= 2
	fast, _ := sim.air_drag(DRAG_AREA, state)
	testing.expect(test, linalg.dot(slow, state.velocity) < 0, "drag does not oppose the motion")
	testing.expect(test, linalg.length(fast - 4 * slow) < 1e-3)
}

@(test)
air_slows_only_a_fast_spin :: proc(test: ^testing.T) {
	state := sim.Body_State{orientation = 1, angular_velocity = {0, 4.9, 0}}
	_, torque := sim.air_drag(DRAG_AREA, state)
	testing.expect_value(test, torque, [3]sim.Real{})
	state.angular_velocity = {0, 0, 7}
	_, torque = sim.air_drag(DRAG_AREA, state)
	testing.expect(test, abs(torque.z + sim.SPIN_DRAG * 4) < 1e-4)
}
