package tests

import "core:math/linalg"
import "core:slice"
import "core:testing"
import sim "../../rbr"

UNTURNED :: [3][3]f32{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}

@(private = "file")
soft_level :: proc(volumes: ..sim.Soft_Volume) -> (level: sim.Level) {
	level.soft_volumes = slice.clone(volumes, context.temp_allocator) // the arguments live only for the call
	boxes := make([][2][2]f32, len(volumes), context.temp_allocator)
	for volume, index in volumes do boxes[index] = sim.soft_volume_box(volume)
	level.soft_grid = sim.build_box_grid(boxes, context.temp_allocator)
	return
}

@(private = "file")
car_at :: proc(position: [3]f32) -> (state: sim.Car_State) {
	state.body = {position = position, orientation = 1}
	return
}

@(test)
a_soft_box_pushes_the_car_out :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	// a snow wall 5 by 6 by 1 m, reaching 0.5 m into the car's probe from the east
	level := soft_level(sim.Soft_Volume{sim.Soft_Box{{3, 0, 0}, UNTURNED, {2.5, 3, 0.5}}, false})
	events: sim.Events
	state := car_at({0, 0, 0})
	push, turn := sim.soft_push(level, &state, &events)
	testing.expectf(test, push.x < 0 && abs(push.y) < 1e-3 && abs(push.z) < 1e-3, "pushed %v", push)
	testing.expect(test, linalg.length(push) <= sim.SOFT_PUSH)
	testing.expectf(test, linalg.length(turn) < 1e-3, "a push between the centres turned the car by %v", turn)
	state = car_at({-10, 0, 0})
	push, turn = sim.soft_push(level, &state, &events)
	testing.expect_value(test, push, [3]f32{})
	testing.expect_value(test, events.count, 0)
}

// a bush does not push; it holds back a car moving through it, at the touch point, so it turns the car as well
@(test)
a_soft_sphere_only_drags :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	level := soft_level(sim.Soft_Volume{sim.Soft_Sphere{{0, 3, 0}, 1.5}, false})
	events: sim.Events
	state := car_at({0, 0, 0})
	push, turn := sim.soft_push(level, &state, &events)
	testing.expect_value(test, push, [3]f32{})
	state.body.velocity = {5, 0, 0}
	push, turn = sim.soft_push(level, &state, &events)
	testing.expectf(test, push.x < 0 && abs(push.y) < 1e-3, "dragged %v", push)
	testing.expectf(test, turn.z > 0, "a drag ahead of the centre turned the car by %v", turn)
}

@(test)
entering_a_spectator_area_is_reported_once_each_time :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	// 40 m square: filed in many grid cells
	area := sim.Soft_Volume{sim.Soft_Box{{0, 30, 0}, UNTURNED, {20, 20, 2}}, true}
	level := soft_level(area)
	events: sim.Events
	state := car_at({0, 0, 0})
	// out, in, still in, in on a corner of four of its cells, out, in again
	for place in ([?][2]f32{{0, 0}, {4, 10}, {4, 12}, {4, 34}, {0, 0}, {4, 10}}) {
		state.body.position = {place.x, place.y, 0}
		push, _ := sim.soft_push(level, &state, &events)
		testing.expectf(test, linalg.length(push) <= sim.SOFT_PUSH + 1e-3, "at %v pushed %v", place, push)
	}
	testing.expect_value(test, events.count, 2)
	for event in events.list[:events.count] do testing.expect_value(test, event, sim.Event(sim.Spectator_Area_Entered{0}))
}

// a bush at the probe's front edge, level with the car across and in height, drags less than one well inside
@(test)
a_soft_sphere_at_the_edge_drags_less :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	drag_at :: proc(bush: [3]f32) -> f32 {
		level := soft_level(sim.Soft_Volume{sim.Soft_Sphere{bush, 1.5}, false})
		events: sim.Events
		state := car_at({0, 0, 0})
		state.body.velocity = {0, 5, 0}
		push, _ := sim.soft_push(level, &state, &events)
		return linalg.length(push)
	}
	edge, inside := drag_at({0, 3.4, 0}), drag_at({0, 1, 0})
	testing.expectf(test, edge > 0 && edge < inside, "edge %v, inside %v", edge, inside)
}
