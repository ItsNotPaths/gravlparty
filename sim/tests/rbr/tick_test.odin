package tests

import "core:testing"
import sim "../../rbr"

// A respawn reaches the step only as an order in its input: the car freezes from that step, the steps count on.
@(test)
respawn_order_freezes_the_car :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	world := made_up_sim(test, flat_gravel(), {0, 0, 0.6})
	defer sim.end_sim(world, context.temp_allocator)
	seat_of(world, 0).state.recovery.phase = sim.Driving{}
	sim.step(world, {})
	_, waiting := seat_of(world, 0).state.recovery.phase.(sim.Respawning)
	testing.expect(test, !waiting)
	sim.step(world, {0 = {order = sim.Respawn{}}})
	_, waiting = seat_of(world, 0).state.recovery.phase.(sim.Respawning)
	testing.expect(test, waiting)
	_, driven := seat_of(world, 0).report.driven.?
	testing.expect(test, !driven)
	testing.expect_value(test, world.ticks, 2)
}
