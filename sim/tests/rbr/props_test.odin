package tests

import "core:math/linalg"
import "core:testing"
import sim "../../rbr"

// Flat gravel with cubes of 10 kg that sleep after 0.5 s still, one resting at each place.
@(private = "file")
cube_level :: proc(test: ^testing.T, places: ..[3]f32) -> sim.Level {
	hull, problem := sim.convex_hull(CUBE_CORNERS[:], context.temp_allocator)
	testing.expect_value(test, problem, "")
	level := flat_gravel()
	level.prop_shapes = make([]sim.Prop_Shape, 1, context.temp_allocator)
	level.prop_bodies = make([]sim.Prop_Body, 1, context.temp_allocator)
	level.props = make([]sim.Level_Prop, len(places), context.temp_allocator)
	level.prop_shapes[0] = {hull, 0}
	level.prop_bodies[0] = {body = cube_body(0.1), sleep = sim.Sleep_Rule{0.5, 0.1, 0.2}}
	for place, index in places do level.props[index] = {rest = {place, 1}, scale = 1}
	return level
}

// A solid metre cube: its inertia about each axis is m / 6.
@(private = "file")
cube_body :: proc(inverse_mass: f32) -> sim.Body {
	turn := 6 * inverse_mass
	return {inverse_mass = inverse_mass, inverse_inertia = matrix[3, 3]f32{turn, 0, 0, 0, turn, 0, 0, 0, turn}}
}

// The car at 10 m/s into a cube: a light one is knocked away and barely slows it, a heavy one takes most of its speed.
@(private = "file")
speed_after_hitting :: proc(test: ^testing.T, inverse_mass: f32) -> (car_speed, prop_moved: f32) {
	level := cube_level(test, {0, -6, 0.5})
	level.prop_bodies[0].body = cube_body(inverse_mass)
	world := made_up_sim(test, level, {0, 0, 0.6})
	defer sim.end_world(world.world, context.temp_allocator)
	world.car_state.recovery.phase = sim.Driving{}
	events: sim.Events
	for _ in 0 ..< 150 do sim.step_once(world, {}, &events) // settle on the wheels
	world.car_state.body.velocity = {0, -10, 0}
	for _ in 0 ..< 150 do sim.step_once(world, {}, &events)
	moved := linalg.distance(sim.prop_pose(world.world, 0).position, [3]f32{0, -6, 0.5})
	return linalg.length(world.car_state.body.velocity), moved
}

@(test)
the_car_knocks_light_props_away_and_is_stopped_by_heavy_ones :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	light_speed, light_moved := speed_after_hitting(test, 0.3) // a cone's mass
	heavy_speed, heavy_moved := speed_after_hitting(test, 0.00025) // a concrete pig's
	testing.expectf(test, light_speed > 8 && light_moved > 2, "light: car %.2f m/s, prop moved %.2f m", light_speed, light_moved)
	testing.expectf(test, heavy_speed < 4, "heavy: car %.2f m/s, prop moved %.2f m", heavy_speed, heavy_moved)
}

// A cone is loose: the car knocks it away as if it were not there, and it neither slows nor damages the car.
@(test)
a_cone_never_touches_the_car :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	speed_past :: proc(test: ^testing.T, place: [3]f32) -> (speed: f32, moved: f32, struck: int) {
		level := cube_level(test, place)
		level.prop_bodies[0].wheels_pass = true
		world := made_up_sim(test, level, {0, 0, 0.6})
		defer sim.end_world(world.world, context.temp_allocator)
		world.car_state.recovery.phase = sim.Driving{}
		events: sim.Events
		for _ in 0 ..< 150 do sim.step_once(world, {}, &events)
		world.car_state.body.velocity = {0, -10, 0}
		for _ in 0 ..< 150 {
			sim.step_once(world, {}, &events)
			struck += world.report.driven.?.hits.count
		}
		return world.car_state.body.velocity.y, linalg.distance(sim.prop_pose(world.world, 0).position, place), struck
	}
	speed, moved, struck := speed_past(test, {0, -6, 0.5})
	clear_speed, _, clear_struck := speed_past(test, {30, -6, 0.5}) // off the car's line
	testing.expectf(test, speed == clear_speed, "%v m/s past the cone, %v m/s past none", speed, clear_speed)
	testing.expectf(test, moved > 2, "the cone moved %.2f m", moved)
	testing.expect_value(test, struck, clear_struck)
}

// A prop too heavy to wake still struck the car: the hit lists it.
@(test)
a_prop_that_stays_asleep_is_a_hit_on_the_car :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	level := cube_level(test, {0, -6, 0.5})
	level.prop_bodies[0].sleep = sim.Sleep_Rule{0.5, 1000, 0.2} // no push wakes it
	world := made_up_sim(test, level, {0, 0, 0.6})
	defer sim.end_world(world.world, context.temp_allocator)
	world.car_state.recovery.phase = sim.Driving{}
	events: sim.Events
	for _ in 0 ..< 150 do sim.step_once(world, {}, &events)
	world.car_state.body.velocity = {0, -10, 0}
	struck: f32
	for _ in 0 ..< 150 {
		sim.step_once(world, {}, &events)
		hits := world.report.driven.?.hits
		for hit in hits.list[:hits.count] do if prop, on_prop := hit.struck.(sim.Struck_Prop); on_prop {
			testing.expect_value(test, prop.prop, 0)
			struck += hit.impulse
		}
	}
	testing.expectf(test, struck > 0.8 * 1250 * 10, "the car's 10 m/s into it gave %.0f N s", struck)
	testing.expect(test, linalg.distance(sim.prop_pose(world.world, 0).position, [3]f32{0, -6, 0.5}) < 0.001, "it stayed where it was")
}

// A 6 by 6 m slab 0.3 m high resting at the origin, for a car to stand on.
@(private = "file")
slab_level :: proc(test: ^testing.T, wheels_pass: bool) -> sim.Level {
	level := cube_level(test, {0, 0, 0.15})
	level.props[0].scale = {6, 6, 0.3}
	level.prop_bodies[0].wheels_pass = wheels_pass
	return level
}

@(private = "file")
standing_height :: proc(test: ^testing.T, level: sim.Level) -> f32 {
	world := new(sim.Sim, context.temp_allocator)
	world.car = made_up_car()^
	// a 2 m cube for its hull, all above the centre of gravity: clear of the slab on either side of it
	world.car.hull = cube_hull(test, {0, 0, 1})
	world.tyre = MADE_UP_TYRE
	world.assists = {.Clutch_Help}
	world.level = level
	world.car_state = sim.rest_car(world.car, .Full, {0, 0, 0.9}, 1)
	world.car_state.recovery.phase = sim.Driving{}
	put_in_world(test, world)
	defer sim.end_world(world.world, context.temp_allocator)
	events: sim.Events
	for _ in 0 ..< 300 do sim.step_once(world, {}, &events)
	return world.car_state.body.position.z
}

@(test)
wheels_ride_on_props_but_not_on_ones_they_pass :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	riding := standing_height(test, slab_level(test, false))
	passing := standing_height(test, slab_level(test, true))
	testing.expectf(test, abs(riding - passing - 0.3) < 0.05, "on the slab at %.3f m, through it at %.3f m", riding, passing)
}
