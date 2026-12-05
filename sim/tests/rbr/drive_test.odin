package tests

import "core:math"
import "core:math/linalg"
import "core:testing"
import sim "../../rbr"

// A 400 m square of gravel at height 0.
FLAT_GRAVEL := [?]sim.Ground_Triangle {
	{corners = {{-200, -200, 0}, {200, -200, 0}, {200, 200, 0}}},
	{corners = {{-200, -200, 0}, {200, 200, 0}, {-200, 200, 0}}},
}
FLAT_SURFACE_MAPS := [1]sim.Surface_Map{} // every cell material 0
FLAT_MATERIALS := [?]sim.Material {
	{kind = .Gravel, static_friction = 1, kinetic_friction = 0.8, soil_static_friction = 1, soil_kinetic_friction = 0.8, response = sim.Bounce{}},
}

flat_gravel :: proc() -> sim.Level {
	return {
		ground       = FLAT_GRAVEL[:],
		ground_grid  = sim.build_ground_grid(FLAT_GRAVEL[:], context.temp_allocator),
		surface_maps = FLAT_SURFACE_MAPS[:],
		materials    = FLAT_MATERIALS[:],
	}
}

// The made-up car at rest on its level, in a world of its own; end_world after.
made_up_sim :: proc(test: ^testing.T, level: sim.Level, position: [3]f32) -> ^sim.Sim {
	world := new(sim.Sim, context.temp_allocator)
	world.car = made_up_car()^
	world.tyre = MADE_UP_TYRE
	world.assists = {.Clutch_Help}
	world.level = level
	world.car_state = sim.rest_car(world.car, .Full, position, 1)
	put_in_world(test, world)
	return world
}

// The sim's car and level, as they are now, in a world of their own; end_world after.
put_in_world :: proc(test: ^testing.T, world: ^sim.Sim) {
	link, started := sim.start_world(world.car, world.level, world.car_state.body, context.temp_allocator)
	testing.expect(test, started)
	world.world = link
}

// Returns the last step's report.
drive :: proc(test: ^testing.T, car: ^sim.Car, state: ^sim.Car_State, controls: sim.Controls, seconds: f32) -> (report: sim.Car_Report) {
	level := flat_gravel()
	link, started := sim.start_world(car^, level, state.body, context.temp_allocator)
	testing.expect(test, started)
	if !started do return
	defer sim.end_world(link, context.temp_allocator)
	events: sim.Events
	for _ in 0 ..< int(seconds / sim.STEP_TIME) do sim.step_car(car^, MADE_UP_TYRE, level, &link, {.Clutch_Help}, state, controls, sim.STEP_TIME, &events, &report)
	return
}

@(test)
car_settles_drives_and_stops_on_flat_gravel :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	car := made_up_car()
	state := sim.rest_car(car^, .Full, {0, 0, 0.6}, 1)

	drive(test, car, &state, {}, 4.5) // through the start hold
	body := state.body
	testing.expectf(test, !math.is_nan(body.position.z) && body.position.z > 0.1 && body.position.z < 0.8, "ride height %v", body.position.z)
	testing.expectf(test, linalg.length(body.velocity) < 0.05, "settled at %v m/s", linalg.length(body.velocity))
	for wheel, corner in state.wheels do testing.expectf(test, wheel.tyre.in_contact, "%v off the ground", corner)

	// a gear selected every step would keep cutting half the cylinders
	drive(test, car, &state, {gear = sim.Select_Gear{sim.Forward_Gear{0}}}, sim.STEP_TIME)
	drive(test, car, &state, {throttle = 1}, 3)
	forward := linalg.quaternion_mul_vector3(state.body.orientation, [3]f32{0, -1, 0})
	speed := linalg.dot(state.body.velocity, forward)
	testing.expectf(test, speed > 5, "after 3 s of throttle: %v m/s", speed)

	drive(test, car, &state, {brake = 1}, 4)
	testing.expectf(test, linalg.length(state.body.velocity) < 0.5, "after 4 s of braking: %v m/s", linalg.length(state.body.velocity))
}

// the wheel odometer counts wheelspin and lockup, the ground one only the body's travel
@(test)
odometers_part_in_wheelspin_and_lockup :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	car := made_up_car()
	state := sim.rest_car(car^, .Full, {0, 0, 0.6}, 1)
	drive(test, car, &state, {}, 4.5) // through the start hold

	ground, wheel := state.ground_distance, state.wheel_distance
	report := drive(test, car, &state, {throttle = 1, gear = sim.Select_Gear{sim.Forward_Gear{0}}}, 1)
	launch_ground, launch_wheel := state.ground_distance - ground, state.wheel_distance - wheel
	testing.expectf(test, launch_ground > 0.2 && launch_wheel > launch_ground, "launch: ground %v m, wheels %v m", launch_ground, launch_wheel)
	testing.expect(test, report.engine_running)
	driven, has_driven := report.driven.?
	testing.expect(test, has_driven)
	for wheel_report, corner in driven.wheels do testing.expectf(test, wheel_report.output.tyre != nil, "%v not pressed", corner)

	drive(test, car, &state, {throttle = 1}, 2)
	ground, wheel = state.ground_distance, state.wheel_distance
	drive(test, car, &state, {brake = 1, clutch = 1}, 0.5)
	stop_ground, stop_wheel := state.ground_distance - ground, state.wheel_distance - wheel
	testing.expectf(test, stop_ground > 1 && stop_wheel < stop_ground, "locked: ground %v m, wheels %v m", stop_ground, stop_wheel)
}
