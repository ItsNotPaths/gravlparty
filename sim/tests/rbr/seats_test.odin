package tests

import "core:testing"
import sim "../../rbr"

// Two made-up cars on flat gravel, seats 0 and 1, driving; end_sim after.
@(private = "file")
two_cars :: proc(test: ^testing.T, first, second: [3]sim.Real) -> (world: ^sim.Sim, seated: bool) {
	car := made_up_car()
	state := sim.rest_car(car^, .Full, first, 1)
	state.recovery.phase = sim.Driving{}
	world = seat_car(test, flat_gravel(), car^, state) or_return
	state = sim.rest_car(car^, .Full, second, 1)
	state.recovery.phase = sim.Driving{}
	seated = sim.join(world, 1, car^, MADE_UP_TYRE, {.Clutch_Help}, state)
	testing.expect(test, seated)
	return
}

@(test)
a_seat_is_joined_once_and_left_once :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	world, seated := two_cars(test, {0, 0, 0.6}, {10, 0, 0.6})
	if !seated do return
	defer sim.end_sim(world, context.temp_allocator)
	car := made_up_car()
	testing.expect(test, !sim.join(world, 1, car^, MADE_UP_TYRE, {}, {}))
	testing.expect(test, !sim.join(world, sim.MOST_CARS, car^, MADE_UP_TYRE, {}, {}))
	testing.expect(test, sim.leave(world, 1))
	testing.expect(test, !sim.leave(world, 1))
	testing.expect(test, sim.join(world, 1, car^, MADE_UP_TYRE, {}, sim.rest_car(car^, .Full, {10, 0, 0.6}, 1)))
}

// An order reaches its own seat only.
@(test)
a_respawn_order_freezes_only_its_seat :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	world, seated := two_cars(test, {0, 0, 0.6}, {10, 0, 0.6})
	if !seated do return
	defer sim.end_sim(world, context.temp_allocator)
	sim.step(world, {1 = {order = sim.Respawn{}}})
	_, first_waits := seat_of(world, 0).state.recovery.phase.(sim.Respawning)
	_, second_waits := seat_of(world, 1).state.recovery.phase.(sim.Respawning)
	testing.expect(test, !first_waits && second_waits)
}

// Two cars meeting head on: each car's damage hits name the other's slot, and every hit is listed by its zones for the
// host's seen damage. (The made-up car has no damage zones, so the hits break nothing.)
@(test)
a_hit_between_two_cars_reaches_both :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	world, seated := two_cars(test, {0, 0, 0.6}, {0, -12, 0.6})
	if !seated do return
	defer sim.end_sim(world, context.temp_allocator)
	for _ in 0 ..< 150 do sim.step(world, {}) // settle on the wheels
	seat_of(world, 0).state.body.velocity = {0, -8, 0}
	seat_of(world, 1).state.body.velocity = {0, 8, 0}
	struck: [2]sim.Real
	for _ in 0 ..< 150 {
		sim.step(world, {})
		for index in 0 ..< 2 {
			drive := seat_of(world, index).report.driven.? or_continue
			testing.expect_value(test, drive.zone_hits.count, drive.hits.count + drive.hits.missed)
			for hit in drive.hits.list[:drive.hits.count] {
				body := hit.struck.(sim.Struck_Body) or_continue
				testing.expect_value(test, body.slot, u32(1 - index))
				struck[index] += hit.impulse
			}
		}
	}
	testing.expectf(test, struck[0] > 1000 && struck[1] > 1000, "impulses from the other car: %v", struck)
}
