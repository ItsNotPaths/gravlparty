package tests

import "core:testing"
import sim "../../rbr"

// Two made-up cars driving on flat gravel, seats 0 and 3; seat 0's left door can come off. end_sim after.
@(private = "file")
two_driving :: proc(test: ^testing.T) -> (world: ^sim.Sim, inputs: [sim.MOST_CARS]sim.Tick_Input, seated: bool) {
	car := made_up_car()
	car.hinges[.Door_Left] = {axis = {0, 0, 1}, point = {0, 2, 0.5}, lever = {0, 0.5, 0}, rest = 1, mass = 20, hull = cube_hull(test, {}), sleep = sim.Sleep_Rule{0.5, 0.5, 6}}
	state := sim.rest_car(car^, .Full, {0, 0, 0.6}, 1)
	state.recovery.phase = sim.Driving{}
	world = seat_car(test, flat_gravel(), car^, state) or_return
	other := made_up_car()
	state = sim.rest_car(other^, .Full, {0, 12, 0.6}, 1)
	state.recovery.phase = sim.Driving{}
	seated = sim.join(world, 3, other^, MADE_UP_TYRE, {.Clutch_Help}, state)
	testing.expect(test, seated)
	inputs = {0 = {controls = {throttle = 1}}, 3 = {controls = {throttle = 1, steering = 0.5}}}
	for _ in 0 ..< 50 do sim.step(world, inputs)
	return
}

// Steps once per hash, the door torn off at the 20th step, each step's hash after it.
@(private = "file")
run_tearing :: proc(world: ^sim.Sim, inputs: [sim.MOST_CARS]sim.Tick_Input, hashes: []u64) {
	for &hash, index in hashes {
		if index == 20 do seat_of(world, 0).state.hinges[.Door_Left].phase = .Torn_Off
		sim.step(world, inputs)
		hash = sim.hash(world)
	}
}

// A rollback crosses a door torn off, either way: restored, the sim steps the same bits again.
@(test)
a_restored_sim_steps_the_same_bits_through_a_torn_off_door :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	world, inputs, seated := two_driving(test)
	if !seated do return
	defer sim.end_sim(world, context.temp_allocator)
	before := sim.snapshot(world, context.temp_allocator)
	first_run: [400]u64
	run_tearing(world, inputs, first_run[:])
	if !testing.expect(test, seat_of(world, 0).state.thrown_hinges[.Door_Left]) do return
	after := sim.snapshot(world, context.temp_allocator)

	testing.expect(test, sim.restore(world, before))
	testing.expect(test, !seat_of(world, 0).state.thrown_hinges[.Door_Left])
	testing.expect_value(test, world.ticks, 50)
	testing.expect(test, sim.restore(world, after))
	testing.expect_value(test, sim.hash(world), first_run[len(first_run) - 1])
	testing.expect(test, sim.restore(world, before))
	second_run: [400]u64
	run_tearing(world, inputs, second_run[:])
	testing.expect(test, second_run == first_run)
}

// A restore takes only a whole snapshot of the seats as they are; refused, nothing changed. Any one byte gone wrong
// is refused or taken, never a crash.
@(test)
a_restore_refuses_what_is_not_this_sims_snapshot :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	world, inputs, seated := two_driving(test)
	if !seated do return
	defer sim.end_sim(world, context.temp_allocator)
	saved := sim.snapshot(world, context.temp_allocator)
	at_save := sim.hash(world)
	sim.step(world, inputs)
	moved := sim.hash(world)

	testing.expect(test, !sim.restore(world, saved[:len(saved) - 1]))
	testing.expect(test, !sim.restore(world, saved[:9]))
	testing.expect(test, !sim.restore(world, {}))
	car := made_up_car()
	testing.expect(test, sim.join(world, 5, car^, MADE_UP_TYRE, {}, sim.rest_car(car^, .Full, {20, 0, 0.6}, 1)))
	testing.expect(test, !sim.restore(world, saved)) // a join since
	testing.expect(test, sim.leave(world, 5))
	testing.expect_value(test, sim.hash(world), moved)

	testing.expect(test, sim.restore(world, saved))
	refused := 0
	for index in 0 ..< len(saved) {
		kept := saved[index]
		saved[index] = 255
		if sim.restore(world, saved) {
			saved[index] = kept
			testing.expect(test, sim.restore(world, saved))
		} else {
			refused += 1
			testing.expect_value(test, sim.hash(world), at_save)
			saved[index] = kept
		}
	}
	testing.expect(test, refused > 0)
	testing.expect_value(test, sim.hash(world), at_save)
}
