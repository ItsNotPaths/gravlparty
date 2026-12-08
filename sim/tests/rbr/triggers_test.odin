package tests

import "core:math"
import "core:math/linalg"
import "core:slice"
import "core:testing"
import sim "../../rbr"

UNTURNED :: [3][3]sim.Real{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}
SNOW_WALL :: sim.Soft_Push{push = 5000, drag = 50}
BUSH :: sim.Soft_Push{drag = 50}

// a car 2 m wide, 4.4 m long and 1.5 m high round its centre of gravity
@(private = "file")
box_hull :: proc() -> (hull: sim.Hull) {
	points := make([][3]sim.Real, 8, context.temp_allocator)
	for &point, index in points do point = {index & 1 == 1 ? 1 : -1, index & 2 == 2 ? 2.2 : -2.2, index & 4 == 4 ? 0.75 : -0.75}
	hull.points = points
	return
}

@(private = "file")
trigger_level :: proc(triggers: ..sim.Trigger) -> (level: sim.Level) {
	level.triggers = slice.clone(triggers, context.temp_allocator) // the arguments live only for the call
	boxes := make([][2][2]sim.Real, len(triggers), context.temp_allocator)
	for trigger, index in triggers do boxes[index] = sim.trigger_box(trigger)
	level.trigger_grid = sim.build_box_grid(boxes, context.temp_allocator)
	return
}

@(private = "file")
bounds_level :: proc(quads: ..sim.Bounds_Quad) -> (level: sim.Level) {
	level.bounds = slice.clone(quads, context.temp_allocator)
	boxes := make([][2][2]sim.Real, len(quads), context.temp_allocator)
	for quad, index in quads do boxes[index] = sim.bounds_box(quad)
	level.bounds_grid = sim.build_box_grid(boxes, context.temp_allocator)
	return
}

@(private = "file")
car_at :: proc(position: [3]sim.Real) -> (state: sim.Car_State) {
	state.body = {position = position, orientation = 1}
	return
}

@(test)
a_soft_box_pushes_the_car_out :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	// a snow wall 5 by 6 by 1 m, reaching 0.5 m into the car from the east
	level := trigger_level(sim.Trigger{sim.Oriented_Box{{3, 0, 0}, UNTURNED, {2.5, 3, 0.5}}, SNOW_WALL, "snow wall"})
	events: sim.Events
	state := car_at({0, 0, 0})
	push, turn := sim.touch_triggers(level, 2, box_hull(), &state, &events)
	testing.expectf(test, push.x < 0 && abs(push.y) < 1e-3 && abs(push.z) < 1e-3, "pushed %v", push)
	testing.expect(test, linalg.length(push) <= SNOW_WALL.push)
	testing.expectf(test, linalg.length(turn) < 1e-3, "a push between the centres turned the car by %v", turn)
	state = car_at({-10, 0, 0})
	push, turn = sim.touch_triggers(level, 2, box_hull(), &state, &events)
	testing.expect_value(test, push, [3]sim.Real{})
}

// a bush does not push; it holds back a car moving through it, at the touch point, so it turns the car as well
@(test)
a_soft_sphere_with_no_push_only_drags :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	level := trigger_level(sim.Trigger{sim.Trigger_Sphere{{0, 3, 0}, 1.5}, BUSH, "bush"})
	events: sim.Events
	state := car_at({0, 0, 0})
	push, turn := sim.touch_triggers(level, 2, box_hull(), &state, &events)
	testing.expect_value(test, push, [3]sim.Real{})
	state.body.velocity = {5, 0, 0}
	push, turn = sim.touch_triggers(level, 2, box_hull(), &state, &events)
	testing.expectf(test, push.x < 0 && abs(push.y) < 1e-3, "dragged %v", push)
	testing.expectf(test, turn.z > 0, "a drag ahead of the centre turned the car by %v", turn)
}

// a bush at the car's front edge, level with it across and in height, drags less than one well inside
@(test)
a_soft_sphere_at_the_edge_drags_less :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	drag_at :: proc(bush: [3]sim.Real) -> sim.Real {
		level := trigger_level(sim.Trigger{sim.Trigger_Sphere{bush, 1.5}, BUSH, "bush"})
		events: sim.Events
		state := car_at({0, 0, 0})
		state.body.velocity = {0, 5, 0}
		push, _ := sim.touch_triggers(level, 2, box_hull(), &state, &events)
		return linalg.length(push)
	}
	edge, inside := drag_at({0, 3.4, 0}), drag_at({0, 1, 0})
	testing.expectf(test, edge > 0 && edge < inside, "edge %v, inside %v", edge, inside)
}

@(test)
each_trigger_drags_by_its_own_amount :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	drag_of :: proc(soft: Maybe(sim.Soft_Push)) -> (drag: sim.Real, events: sim.Events) {
		level := trigger_level(sim.Trigger{sim.Trigger_Sphere{{0, 1, 0}, 1.5}, soft, "bush"})
		state := car_at({0, 0, 0})
		state.body.velocity = {0, 5, 0}
		push, _ := sim.touch_triggers(level, 2, box_hull(), &state, &events)
		return linalg.length(push), events
	}
	light, _ := drag_of(BUSH)
	heavy, _ := drag_of(sim.Soft_Push{drag = 2 * BUSH.drag})
	testing.expectf(test, light > 0 && abs(heavy - 2 * light) < 1e-3, "drag %v, doubled %v", light, heavy)
	none, events := drag_of(nil)
	testing.expect_value(test, none, 0)
	testing.expect_value(test, events.count, 1)
}

@(test)
entering_a_trigger_is_reported_once_each_time :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	// 40 m square: filed in many grid cells
	level := trigger_level(sim.Trigger{sim.Oriented_Box{{0, 30, 0}, UNTURNED, {20, 20, 2}}, SNOW_WALL, "spectators"})
	events: sim.Events
	state := car_at({0, 0, 0})
	// out, in, still in, in on a corner of four of its cells, out, in again
	for place in ([?][2]sim.Real{{0, 0}, {4, 10}, {4, 12}, {4, 34}, {0, 0}, {4, 10}}) {
		state.body.position = {place.x, place.y, 0}
		push, _ := sim.touch_triggers(level, 2, box_hull(), &state, &events)
		testing.expectf(test, linalg.length(push) <= SNOW_WALL.push + 1e-3, "at %v pushed %v", place, push)
	}
	testing.expect_value(test, events.count, 2)
	for event in events.list[:events.count] do testing.expect_value(test, event, sim.Event(sim.Trigger_Entered{2, 0}))
}

// the car's whole box counts, not its centre: a bush by the front corner is met
@(test)
a_trigger_at_the_cars_corner_is_met :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	level := trigger_level(sim.Trigger{sim.Trigger_Sphere{{1.4, 2.6, 0}, 0.5}, BUSH, "bush"})
	events: sim.Events
	state := car_at({0, 0, 0})
	sim.touch_triggers(level, 2, box_hull(), &state, &events)
	testing.expect_value(test, events.count, 1)
}

ROAD_SIDE :: [4][2]sim.Real{{5, -20}, {15, -20}, {15, 20}, {5, 20}}
ROAD_END :: [4][2]sim.Real{{-5, 20}, {15, 20}, {15, 30}, {-5, 30}}

@(test)
entering_bounds_is_reported_once_per_quad :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	level := bounds_level({ROAD_SIDE, "wall"}, {ROAD_END, "water"})
	events: sim.Events
	state := car_at({0, 0, 0})
	// clear, a wheel's width into the side, further in, into the end while still in the side, clear, in again
	for place in ([?][2]sim.Real{{0, 0}, {4.5, 0}, {8, 0}, {8, 19}, {0, 0}, {4.5, 0}}) {
		state.body.position = {place.x, place.y, 0}
		sim.touch_bounds(level, 2, box_hull(), &state, &events)
	}
	testing.expect_value(test, events.count, 3)
	testing.expect_value(test, events.list[0], sim.Event(sim.Bounds_Entered{2, 0}))
	testing.expect_value(test, events.list[1], sim.Event(sim.Bounds_Entered{2, 1}))
	testing.expect_value(test, events.list[2], sim.Event(sim.Bounds_Entered{2, 0}))
}

// a wall seen from above as a line, its ends twice: met when the car's box reaches it, from either side
@(test)
a_bounds_line_is_met_when_the_car_reaches_it :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	level := bounds_level({{{5, -20}, {5, 20}, {5, 20}, {5, -20}}, "wall"})
	events: sim.Events
	state := car_at({0, 0, 0})
	// half a metre short, touching, through, clear past it, back onto it
	for place in ([?][2]sim.Real{{3.5, 0}, {4.5, 0}, {6, 0}, {10, 0}, {6, 0}}) {
		state.body.position = {place.x, place.y, 0}
		sim.touch_bounds(level, 2, box_hull(), &state, &events)
	}
	testing.expect_value(test, events.count, 2)
}

// a car turned 45 degrees: its box's reach seen from above touches the quad, the car itself does not, until it moves
// a little closer
@(test)
bounds_meet_the_turned_car_not_its_reach :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	// the car's side faces the quad's corner 1.8 m off on the diagonal
	level := bounds_level({{{2, 2}, {10, 2}, {10, 10}, {2, 10}}, "wall"})
	events: sim.Events
	state := car_at({0, 0, 0})
	state.body.orientation = linalg.quaternion_angle_axis(sim.Real(math.PI / 4), [3]sim.Real{0, 0, 1})
	sim.touch_bounds(level, 2, box_hull(), &state, &events)
	testing.expect_value(test, events.count, 0)
	state.body.position = {1.5, 1.5, 0}
	sim.touch_bounds(level, 2, box_hull(), &state, &events)
	testing.expect_value(test, events.count, 1)
}
