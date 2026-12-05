package tests

import "core:math/rand"
import "core:testing"
import sim "../../rbr"

// the Xsara on gravel
xsara_drivetrain :: proc() -> sim.Drivetrain {
	front := sim.Brake {
		foot_pressure = 6.5e6,
		piston_area   = 0.0023,
		radius        = 0.18,
		friction      = 0.398,
	}
	rear := front
	rear.foot_pressure = 5.4e6
	rear.handbrake_pressure = 15e6
	return {
		driven = {.Front = true, .Rear = true},
		reverse = -2.286,
		forward = {2.923, 2.125, 1.667, 1.333, 1.087, 0.893},
		forward_gears = 6,
		final_ratio = (35.0 / 9) / (22.0 / 28),
		input_inertia = 0.1,
		output_inertia = 0.01,
		carrier_inertia = 0.05,
		side_gear_inertia = 0.01,
		wheel_inertia = 1,
		clutch = 900,
		gear_torque_least = -8000,
		gear_torque_most = 10000,
		shift_out = 0.01,
		shift_in = 0.03,
		differentials = {
			.Centre = sim.Plate_Differential{700},
			.Front = sim.Plate_Differential{320},
			.Rear = sim.Plate_Differential{600},
		},
		brakes = {.Front_Left = front, .Front_Right = front, .Rear_Left = rear, .Rear_Right = rear},
		starter = 80,
	}
}

SOUND_DRIVETRAIN :: sim.Drivetrain_Health {
	clutch  = 1,
	brakes  = true,
	starter = true,
	battery = 1,
	gears   = 1,
	gearbox = true,
	gear_wear = {0 ..< sim.GEAR_SLOTS = 1},
}
ENGINE_INERTIA :: 0.1
FIRST :: sim.Forward_Gear{0}

// every part turning with wheels at the spin, the engine with the gearbox's input
rolling_drivetrain :: proc(drivetrain: sim.Drivetrain, spin: f32, gear: sim.Gear) -> (state: sim.Drivetrain_State) {
	for part in sim.WHEEL_PARTS do state.speeds[part] = spin
	for part in sim.SIDE_PARTS do state.speeds[part] = spin
	for part in sim.CARRIER_PARTS do state.speeds[part] = spin
	state.speeds[.Output] = drivetrain.final_ratio * spin
	ratio, _ := sim.gear_ratio(drivetrain, gear)
	state.speeds[.Input] = ratio * state.speeds[.Output]
	state.speeds[.Engine] = state.speeds[.Input]
	state.gear = gear
	return state
}

// kg m2 the driven wheels carry, at their spin, with every part turning with them in first
carried_in_first :: proc(drivetrain: sim.Drivetrain, axles: int, engine_inertia: f32) -> f32 {
	gearing := drivetrain.forward[0] * drivetrain.final_ratio
	wheel_side := f32(2 * axles) * (drivetrain.wheel_inertia + drivetrain.side_gear_inertia)
	carriers := f32(axles == 2 ? 3 : 1) * drivetrain.carrier_inertia
	return wheel_side + carriers + sim.square(drivetrain.final_ratio) * drivetrain.output_inertia + sim.square(gearing) * (drivetrain.input_inertia + engine_inertia)
}

@(test)
locked_drivetrain_turns_as_one :: proc(test: ^testing.T) {
	drivetrain := xsara_drivetrain()
	for &differential in drivetrain.differentials do differential = sim.Locked_Differential{}
	gearing := drivetrain.forward[0] * drivetrain.final_ratio
	state := rolling_drivetrain(drivetrain, 10, FIRST)
	state.speeds[.Engine] = gearing * 10
	state.last_engine_torque = sim.ENGINE_TORQUE_GAIN * 300
	wheels: [sim.Corner]sim.Wheel_Drag
	wheels[.Front_Left].spin_torque = -100
	sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &state, {gear = FIRST}, SOUND_DRIVETRAIN, wheels, 300, STEP)

	for spin in sim.wheel_spins(state) do testing.expectf(test, abs(spin - state.speeds[sim.WHEEL_PARTS[.Rear_Right]]) < 1e-3, "wheels apart: %v", sim.wheel_spins(state))
	testing.expectf(test, abs(state.speeds[.Engine] - gearing * state.speeds[sim.WHEEL_PARTS[.Rear_Right]]) < 1e-2, "engine %v against %v", state.speeds[.Engine], gearing * state.speeds[sim.WHEEL_PARTS[.Rear_Right]])
	carried := carried_in_first(drivetrain, 2, ENGINE_INERTIA)
	expected := 10 + (gearing * sim.ENGINE_TORQUE_GAIN * 300 - 100) / carried * STEP
	testing.expectf(test, abs(state.speeds[sim.WHEEL_PARTS[.Rear_Right]] - expected) < 1e-3, "spin %v against %v", state.speeds[sim.WHEEL_PARTS[.Rear_Right]], expected)
}

// The driven axle turns with the gearbox; the other's wheels keep their own spins, each under its own torque.
@(test)
one_driven_axle_leaves_the_other_free :: proc(test: ^testing.T) {
	cases := [?]struct {
		driven:      sim.Axle,
		driven_pair: [2]sim.Corner,
		free_pair:   [2]sim.Corner,
	} {
		{.Front, {.Front_Left, .Front_Right}, {.Rear_Left, .Rear_Right}},
		{.Rear, {.Rear_Left, .Rear_Right}, {.Front_Left, .Front_Right}},
	}
	for item in cases {
		drivetrain := xsara_drivetrain()
		drivetrain.driven = {}
		drivetrain.driven[item.driven] = true
		for &differential in drivetrain.differentials do differential = sim.Locked_Differential{}
		gearing := drivetrain.forward[0] * drivetrain.final_ratio
		state := rolling_drivetrain(drivetrain, 10, FIRST)
		state.speeds[.Engine] = gearing * 10
		state.last_engine_torque = sim.ENGINE_TORQUE_GAIN * 300
		wheels: [sim.Corner]sim.Wheel_Drag
		wheels[item.free_pair[0]].spin_torque = -100
		wheels[item.driven_pair[0]].spin_torque = -50
		sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &state, {gear = FIRST}, SOUND_DRIVETRAIN, wheels, 300, STEP)

		free_left, free_right := state.speeds[sim.WHEEL_PARTS[item.free_pair[0]]], state.speeds[sim.WHEEL_PARTS[item.free_pair[1]]]
		testing.expectf(test, abs(free_left - (10 - 100 / drivetrain.wheel_inertia * STEP)) < 1e-4, "%v: free wheel %v", item.driven, free_left)
		testing.expectf(test, abs(free_right - 10) < 1e-4, "%v: untouched free wheel %v", item.driven, free_right)
		driven := state.speeds[sim.WHEEL_PARTS[item.driven_pair[0]]]
		testing.expectf(test, abs(driven - state.speeds[sim.WHEEL_PARTS[item.driven_pair[1]]]) < 1e-3, "%v: driven wheels apart: %v", item.driven, sim.wheel_spins(state))
		carried := carried_in_first(drivetrain, 1, ENGINE_INERTIA)
		expected := 10 + (gearing * sim.ENGINE_TORQUE_GAIN * 300 - 50) / carried * STEP
		testing.expectf(test, abs(driven - expected) < 1e-3, "%v: driven spin %v against %v", item.driven, driven, expected)
		testing.expectf(test, abs(sim.gearbox_speed(drivetrain, state) - driven) < 1e-3, "%v: gearbox %v against %v", item.driven, sim.gearbox_speed(drivetrain, state), driven)
	}
}

@(test)
plate_slips_at_its_torque :: proc(test: ^testing.T) {
	drivetrain := xsara_drivetrain()
	state := rolling_drivetrain(drivetrain, 10, sim.Neutral{})
	wheels: [sim.Corner]sim.Wheel_Drag
	wheels[.Front_Left].spin_torque = 1000
	wheels[.Front_Right].spin_torque = -1000
	controls := sim.Drivetrain_Controls {
		gear  = sim.Neutral{},
		locks = {.Centre = 1, .Front = 1, .Rear = 1},
	}
	sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &state, controls, SOUND_DRIVETRAIN, wheels, 0, STEP)
	// the axle's slip feels the tyres' 2000 N m less the plates' 320 on each side, over half a wheel and side gear each
	slip := state.speeds[sim.WHEEL_PARTS[.Front_Left]] - state.speeds[sim.WHEEL_PARTS[.Front_Right]]
	expected := (1000 - 320) / ((drivetrain.wheel_inertia + drivetrain.side_gear_inertia) / 2) * STEP
	testing.expectf(test, abs(slip - expected) < 1e-3, "slip %v against %v", slip, expected)

	held := rolling_drivetrain(drivetrain, 10, sim.Neutral{})
	wheels[.Front_Left].spin_torque = 100
	wheels[.Front_Right].spin_torque = -100
	sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &held, controls, SOUND_DRIVETRAIN, wheels, 0, STEP)
	testing.expectf(test, abs(held.speeds[sim.WHEEL_PARTS[.Front_Left]] - held.speeds[sim.WHEEL_PARTS[.Front_Right]]) < 1e-4, "plates under their torque hold: %v", sim.wheel_spins(held))
}

@(test)
plates_open_at_a_standstill_and_without_lock :: proc(test: ^testing.T) {
	drivetrain := xsara_drivetrain()
	wheels: [sim.Corner]sim.Wheel_Drag
	wheels[.Front_Left].spin_torque = 100
	unlocked := rolling_drivetrain(drivetrain, 10, sim.Neutral{})
	sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &unlocked, {gear = sim.Neutral{}}, SOUND_DRIVETRAIN, wheels, 0, STEP)
	testing.expect(test, unlocked.speeds[sim.WHEEL_PARTS[.Front_Left]] - unlocked.speeds[sim.WHEEL_PARTS[.Front_Right]] > 0.1, "no lock, no hold")

	standing := rolling_drivetrain(drivetrain, 0, sim.Neutral{})
	locked := sim.Drivetrain_Controls {
		gear  = sim.Neutral{},
		locks = {.Centre = 1, .Front = 1, .Rear = 1},
	}
	sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &standing, locked, SOUND_DRIVETRAIN, wheels, 0, STEP)
	testing.expect(test, standing.speeds[sim.WHEEL_PARTS[.Front_Left]] - standing.speeds[sim.WHEEL_PARTS[.Front_Right]] > 0.1, "a standing plate is open")
}

@(test)
brakes_hold_and_stop_without_reversing :: proc(test: ^testing.T) {
	drivetrain := xsara_drivetrain()
	braking := sim.Drivetrain_Controls {
		gear  = sim.Neutral{},
		brake = 1,
	}
	pushed: [sim.Corner]sim.Wheel_Drag
	for &wheel in pushed do wheel.spin_torque = 500
	standing := rolling_drivetrain(drivetrain, 0, sim.Neutral{})
	for _ in 0 ..< 100 do sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &standing, braking, SOUND_DRIVETRAIN, pushed, 0, STEP)
	for spin in sim.wheel_spins(standing) do testing.expectf(test, abs(spin) < 1e-4, "a braked wheel crept: %v", sim.wheel_spins(standing))

	rolling := rolling_drivetrain(drivetrain, 20, sim.Neutral{})
	free: [sim.Corner]sim.Wheel_Drag
	sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &rolling, braking, SOUND_DRIVETRAIN, free, 0, STEP)
	testing.expect(test, rolling.speeds[sim.WHEEL_PARTS[.Front_Left]] < 20 && rolling.speeds[sim.WHEEL_PARTS[.Front_Left]] > 0, "a rolling wheel slows")
	for _ in 0 ..< 400 do sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &rolling, braking, SOUND_DRIVETRAIN, free, 0, STEP)
	for spin in sim.wheel_spins(rolling) do testing.expectf(test, abs(spin) < 1e-4, "a stopped wheel turned back: %v", sim.wheel_spins(rolling))
}

@(test)
handbrake_holds_only_the_rear :: proc(test: ^testing.T) {
	drivetrain := xsara_drivetrain()
	state := rolling_drivetrain(drivetrain, 20, sim.Neutral{})
	wheels: [sim.Corner]sim.Wheel_Drag
	for _ in 0 ..< 400 {
		sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &state, {gear = sim.Neutral{}, handbrake = 1}, SOUND_DRIVETRAIN, wheels, 0, STEP)
	}
	testing.expectf(test, abs(state.speeds[sim.WHEEL_PARTS[.Rear_Left]]) < 1e-4 && abs(state.speeds[sim.WHEEL_PARTS[.Rear_Right]]) < 1e-4, "rears turning: %v", sim.wheel_spins(state))
	testing.expectf(test, state.speeds[sim.WHEEL_PARTS[.Front_Left]] > 10 && state.speeds[sim.WHEEL_PARTS[.Front_Right]] > 10, "fronts braked: %v", sim.wheel_spins(state))
}

@(test)
clutch_slips_at_its_torque :: proc(test: ^testing.T) {
	drivetrain := xsara_drivetrain()
	gearing := drivetrain.forward[0] * drivetrain.final_ratio
	state := rolling_drivetrain(drivetrain, 10, FIRST)
	state.speeds[.Engine] = gearing * 10 + 100
	state.last_engine_torque = sim.ENGINE_TORQUE_GAIN * 600
	controls := sim.Drivetrain_Controls {
		gear   = FIRST,
		clutch = 0.5,
		locks  = {.Centre = 1, .Front = 1, .Rear = 1},
	}
	wheels: [sim.Corner]sim.Wheel_Drag
	before := state.speeds[.Engine]
	sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &state, controls, SOUND_DRIVETRAIN, wheels, 600, STEP)
	held := f32(450)
	engine_expected := before + (sim.ENGINE_TORQUE_GAIN * 600 - held) / ENGINE_INERTIA * STEP
	testing.expectf(test, abs(state.speeds[.Engine] - engine_expected) < 1e-2, "engine %v against %v", state.speeds[.Engine], engine_expected)
	carried := carried_in_first(drivetrain, 2, 0)
	wheels_expected := 10 + gearing * held / carried * STEP
	testing.expectf(test, abs(state.speeds[sim.WHEEL_PARTS[.Rear_Left]] - wheels_expected) < 1e-3, "wheels %v against %v", state.speeds[sim.WHEEL_PARTS[.Rear_Left]], wheels_expected)
}

@(test)
shift_cuts_drive_then_engages :: proc(test: ^testing.T) {
	drivetrain := xsara_drivetrain()
	state := rolling_drivetrain(drivetrain, 10, FIRST)
	second := sim.Forward_Gear{1}
	run :: proc(drivetrain: sim.Drivetrain, state: ^sim.Drivetrain_State, wanted: sim.Gear, steps: int) {
		for _ in 0 ..< steps do sim.step_drivetrain(drivetrain, ENGINE_INERTIA, state, {gear = wanted}, SOUND_DRIVETRAIN, {}, 0, STEP)
	}
	run(drivetrain, &state, second, 2)
	testing.expect(test, state.gear == FIRST, "still in first at 5 ms")
	run(drivetrain, &state, second, 4)
	testing.expect(test, state.gear == sim.Gear(sim.Neutral{}), "out of gear at 15 ms")
	run(drivetrain, &state, second, 8)
	testing.expect(test, state.gear == sim.Gear(second), "in second by 35 ms")
	_, shifting := state.shift.?
	testing.expect(test, !shifting)

	_, beyond := sim.gear_ratio(drivetrain, sim.Forward_Gear{6})
	testing.expect(test, !beyond, "a gear the box does not have is no gear")
}

// a gearbox broken in gear keeps that gear; broken mid shift, it stays out of gear
@(test)
broken_gearbox_shifts_no_more :: proc(test: ^testing.T) {
	drivetrain := xsara_drivetrain()
	broken := SOUND_DRIVETRAIN
	broken.gearbox = false
	second := sim.Forward_Gear{1}
	state := rolling_drivetrain(drivetrain, 10, FIRST)
	for _ in 0 ..< 20 do sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &state, {gear = second}, broken, {}, 0, STEP)
	testing.expect_value(test, state.gear, sim.Gear(FIRST))

	state = rolling_drivetrain(drivetrain, 10, FIRST)
	for _ in 0 ..< 6 do sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &state, {gear = second}, SOUND_DRIVETRAIN, {}, 0, STEP)
	testing.expect_value(test, state.gear, sim.Gear(sim.Neutral{}))
	for _ in 0 ..< 20 do sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &state, {gear = second}, broken, {}, 0, STEP)
	testing.expect_value(test, state.gear, sim.Gear(sim.Neutral{}))
}

// one step in first at a held engine torque, wheels free; the clutch passes about 0.55 of it to the gearbox
gear_after_a_step :: proc(health: sim.Drivetrain_Health, engine_torque: f32) -> sim.Gear {
	drivetrain := xsara_drivetrain()
	state := rolling_drivetrain(drivetrain, 10, FIRST)
	state.speeds[.Engine] = drivetrain.forward[0] * drivetrain.final_ratio * 10
	state.last_engine_torque = sim.ENGINE_TORQUE_GAIN * engine_torque
	wheels: [sim.Corner]sim.Wheel_Drag
	sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &state, {gear = FIRST}, health, wheels, engine_torque, STEP)
	return state.gear
}

@(test)
damaged_gears_jump_out_under_load :: proc(test: ^testing.T) {
	testing.expect_value(test, gear_after_a_step(SOUND_DRIVETRAIN, 500), sim.Gear(FIRST))
	worn := SOUND_DRIVETRAIN
	worn.gears = 0.02 // holds -160 to 200 N m
	testing.expect_value(test, gear_after_a_step(worn, 310), sim.Gear(FIRST))
	testing.expect_value(test, gear_after_a_step(worn, 500), sim.Gear(sim.Neutral{}))
}

// With the front left half shaft broken in first and the engine pulling, the front right tyre gripping hard: the
// broken wheel rolls on its own, and what reaches the front right is up to the front differential.
front_right_drive_with_a_broken_half_shaft :: proc(front: sim.Differential) -> (wheel_torque: f32, state: sim.Drivetrain_State) {
	drivetrain := xsara_drivetrain()
	drivetrain.differentials[.Centre] = sim.Locked_Differential{}
	drivetrain.differentials[.Front] = front
	health := SOUND_DRIVETRAIN
	health.broken_half_shafts = {.Front_Left}
	state = rolling_drivetrain(drivetrain, 10, FIRST)
	state.last_engine_torque = sim.ENGINE_TORQUE_GAIN * 300
	wheels: [sim.Corner]sim.Wheel_Drag
	for &wheel in wheels do wheel.spin_torque = -200
	wheels[.Front_Right].spin_torque = -3000
	spin_up, _ := sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &state, {gear = FIRST, locks = #partial {.Front = 1}}, health, wheels, 300, STEP)
	return spin_up[.Front_Right] - wheels[.Front_Right].spin_torque, state
}

@(test)
a_broken_half_shaft_leaves_the_rest_to_the_differential :: proc(test: ^testing.T) {
	open, open_state := front_right_drive_with_a_broken_half_shaft(sim.Open_Differential{})
	// open, the other wheel gets only what spinning up the free side gear takes
	testing.expectf(test, abs(open) < 100, "an open differential drives the other wheel little: %v N m", open)
	free := open_state.speeds[sim.WHEEL_PARTS[.Front_Left]]
	testing.expectf(test, abs(free - (10 - 200 / xsara_drivetrain().wheel_inertia * STEP)) < 1e-4, "the broken wheel rolls on its tyre alone: %v", free)
	testing.expectf(test, open_state.speeds[.Front_Left_Side] > open_state.speeds[.Front_Right_Side] + 1, "the free side gear runs away: %v", open_state.speeds)

	plate, _ := front_right_drive_with_a_broken_half_shaft(sim.Plate_Differential{320})
	// the plates hold each side their torque either way, so the gripping side gets twice it over the open share
	testing.expectf(test, abs(plate - open - 2 * 320) < 30, "the plates pass their torque: %v N m", plate)

	locked, _ := front_right_drive_with_a_broken_half_shaft(sim.Locked_Differential{})
	testing.expectf(test, locked > plate + 500, "a locked differential drives the other wheel fully: %v N m", locked)
}

// A locked drivetrain with every wheel braked repeats links; the solve still holds every wheel, sharing the brakes'
// hold: the rear left is pushed past its own brake, the four together are not.
@(test)
locked_and_braked_wheels_stay_held :: proc(test: ^testing.T) {
	drivetrain := xsara_drivetrain()
	for &differential in drivetrain.differentials do differential = sim.Locked_Differential{}
	state := rolling_drivetrain(drivetrain, 0, FIRST)
	pushed: [sim.Corner]sim.Wheel_Drag
	pushed[.Front_Left].spin_torque = 900
	pushed[.Front_Right].spin_torque = -700
	pushed[.Rear_Left].spin_torque = 1300
	pushed[.Rear_Right].spin_torque = 150
	for _ in 0 ..< 400 do sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &state, {gear = FIRST, brake = 1, clutch = 1}, SOUND_DRIVETRAIN, pushed, 0, STEP)
	for speed in state.speeds do testing.expectf(test, abs(speed) < 1e-3, "a held part turned: %v", state.speeds)
}

spin_energy :: proc(drivetrain: sim.Drivetrain, state: sim.Drivetrain_State) -> f32 {
	inertia := sim.part_inertia(drivetrain, ENGINE_INERTIA)
	energy: f32
	for speed, part in state.speeds do energy += inertia[part] * speed * speed / 2
	return energy
}

// With nothing driving the parts, the clutch, plates and brakes only take energy out, however they grip or slip.
@(test)
couplings_never_add_energy :: proc(test: ^testing.T) {
	random_state := rand.create(7)
	context.random_generator = rand.default_random_generator(&random_state)
	drivetrain := xsara_drivetrain()
	for _ in 0 ..< 2000 {
		state := rolling_drivetrain(drivetrain, rand.float32_range(0, 10), FIRST)
		for corner in sim.Corner {
			spin := state.speeds[sim.WHEEL_PARTS[corner]] + rand.float32_range(-3, 3)
			state.speeds[sim.WHEEL_PARTS[corner]] = spin
			state.speeds[sim.SIDE_PARTS[corner]] = spin
		}
		state.speeds[.Front_Carrier] = (state.speeds[.Front_Left_Side] + state.speeds[.Front_Right_Side]) / 2
		state.speeds[.Rear_Carrier] = (state.speeds[.Rear_Left_Side] + state.speeds[.Rear_Right_Side]) / 2
		state.speeds[.Engine] += rand.float32_range(-100, 100)
		wheels: [sim.Corner]sim.Wheel_Drag
		for &wheel in wheels do if rand.float32() < 0.5 do wheel.hold_torque = rand.float32_range(0, 3000)
		controls := sim.Drivetrain_Controls {
			gear   = FIRST,
			clutch = rand.float32(),
			brake  = rand.float32() < 0.3 ? rand.float32() : 0,
			locks  = {.Centre = rand.float32(), .Front = rand.float32(), .Rear = rand.float32()},
		}
		before := spin_energy(drivetrain, state)
		state.last_engine_torque = 0
		sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &state, controls, SOUND_DRIVETRAIN, wheels, 0, STEP)
		after := spin_energy(drivetrain, state)
		if !testing.expectf(test, after <= before * (1 + 1e-4) + 1e-2, "energy grew from %v to %v", before, after) do return
	}
}

// First goes in from a standstill with the clutch open and the input shaft at idle: the synchro drags the shaft down
// no faster than its torque, and the momentum it takes off the shaft ends up in the wheels.
@(test)
gear_goes_in_through_its_synchro :: proc(test: ^testing.T) {
	drivetrain := xsara_drivetrain()
	state := rolling_drivetrain(drivetrain, 0, FIRST)
	idle := f32(300)
	state.speeds[.Engine], state.speeds[.Input] = idle, idle
	open_clutch := sim.Drivetrain_Controls{gear = FIRST, clutch = 1}
	sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &state, open_clutch, SOUND_DRIVETRAIN, {}, 0, STEP)
	slowed := idle - state.speeds[.Input]
	most := sim.SYNCHRO_TORQUE * STEP / drivetrain.input_inertia
	testing.expectf(test, slowed > 0 && slowed <= most * 1.001, "the shaft slowed %v, the synchro allows %v", slowed, most)

	for _ in 0 ..< 400 do sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &state, open_clutch, SOUND_DRIVETRAIN, {}, 0, STEP)
	gearing := drivetrain.forward[0] * drivetrain.final_ratio
	testing.expectf(test, abs(state.speeds[.Input] - gearing * state.speeds[sim.WHEEL_PARTS[.Rear_Left]]) < 1e-2, "not in gear: %v", state.speeds)
	expected := gearing * drivetrain.input_inertia * idle / carried_in_first(drivetrain, 2, 0)
	testing.expectf(test, abs(state.speeds[sim.WHEEL_PARTS[.Rear_Left]] - expected) < 1e-3, "wheels %v against %v", state.speeds[sim.WHEEL_PARTS[.Rear_Left]], expected)
}

// A gear that is in holds its shafts together past the synchro's torque: the clutch slipping at its 900 N m into
// braked wheels does not turn the input shaft.
@(test)
gear_in_carries_the_clutch :: proc(test: ^testing.T) {
	drivetrain := xsara_drivetrain()
	state := rolling_drivetrain(drivetrain, 0, FIRST)
	state.speeds[.Engine] = 300
	held: [sim.Corner]sim.Wheel_Drag
	for &wheel in held do wheel.hold_torque = 20000
	sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &state, {gear = FIRST}, SOUND_DRIVETRAIN, held, 0, STEP)
	testing.expectf(test, abs(state.speeds[.Input]) < 1e-3, "the input shaft turned: %v", state.speeds)
	testing.expect(test, state.speeds[.Engine] < 300, "the clutch slowed the engine")
}

// Going in through its synchro, first takes a jolt of all the momentum the synchro took off the input shaft, once.
@(test)
gear_going_in_reports_its_jolt :: proc(test: ^testing.T) {
	drivetrain := xsara_drivetrain()
	state := rolling_drivetrain(drivetrain, 0, FIRST)
	idle := f32(300)
	state.speeds[.Engine], state.speeds[.Input] = idle, idle
	locks: [dynamic]sim.Gear_Lock
	defer delete(locks)
	for _ in 0 ..< 400 {
		_, lock := sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &state, {gear = FIRST, clutch = 1}, SOUND_DRIVETRAIN, {}, 0, STEP)
		if jolt, jolted := lock.?; jolted do append(&locks, jolt)
	}
	if !testing.expect_value(test, len(locks), 1) do return
	testing.expect_value(test, locks[0].slot, 1)
	taken := drivetrain.input_inertia * (idle - state.speeds[.Input])
	testing.expectf(test, abs(abs(locks[0].impulse) - taken) < 1e-2 * taken, "jolt %v against %v", locks[0].impulse, taken)
}

// A gear taken out partway through its synchro's work leaves none of it to the next time it goes in.
@(test)
a_gear_out_mid_sync_starts_its_jolt_again :: proc(test: ^testing.T) {
	drivetrain := xsara_drivetrain()
	state := rolling_drivetrain(drivetrain, 0, FIRST)
	idle := f32(300)
	state.speeds[.Engine], state.speeds[.Input] = idle, idle
	open_clutch := sim.Drivetrain_Controls{gear = FIRST, clutch = 1}
	for _ in 0 ..< 3 do sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &state, open_clutch, SOUND_DRIVETRAIN, {}, 0, STEP)
	state.gear = sim.Neutral{}
	sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &state, {gear = sim.Neutral{}, clutch = 1}, SOUND_DRIVETRAIN, {}, 0, STEP)
	state.gear = FIRST
	from := state.speeds[.Input]
	for _ in 0 ..< 400 {
		_, lock := sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &state, open_clutch, SOUND_DRIVETRAIN, {}, 0, STEP)
		jolt, jolted := lock.?
		if !jolted do continue
		taken := drivetrain.input_inertia * (from - state.speeds[.Input])
		testing.expectf(test, abs(abs(jolt.impulse) - taken) < 1e-2 * taken, "jolt %v against %v", jolt.impulse, taken)
		return
	}
	testing.expect(test, false, "first never went in")
}

// In gear, a slipping clutch that grips again jolts the gear; one that keeps gripping does not.
@(test)
clutch_gripping_again_reports_a_jolt :: proc(test: ^testing.T) {
	drivetrain := xsara_drivetrain()
	state := rolling_drivetrain(drivetrain, 10, FIRST)
	state.speeds[.Engine] += 50
	slipping := sim.Drivetrain_Controls{gear = FIRST, clutch = 0.9}
	_, lock := sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &state, slipping, SOUND_DRIVETRAIN, {}, 0, STEP)
	testing.expect(test, lock == nil, "a slipping clutch jolted")
	testing.expect(test, state.clutch_slipping)
	for _ in 0 ..< 100 {
		_, lock = sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &state, {gear = FIRST}, SOUND_DRIVETRAIN, {}, 0, STEP)
		if lock != nil do break
	}
	jolt, jolted := lock.?
	testing.expect(test, jolted && jolt.slot == 1 && jolt.impulse != 0, "no jolt as the clutch gripped")
	_, lock = sim.step_drivetrain(drivetrain, ENGINE_INERTIA, &state, {gear = FIRST}, SOUND_DRIVETRAIN, {}, 0, STEP)
	testing.expect(test, lock == nil, "a gripping clutch jolted again")
}

// The original's generator from its seed: the first draws are 48220 and 4381 of 100001. No wear setting, no wear.
@(test)
gear_wear_draws_as_the_original :: proc(test: ^testing.T) {
	health := SOUND_DRIVETRAIN
	seed := u32(sim.WEAR_SEED)
	jolt := f32(1500 * sim.WEAR_SCALE)
	expected := 1 - jolt * jolt * 0.48220
	sim.wear_gear(&health, &seed, {slot = 2, impulse = -1500}, 1)
	testing.expectf(test, abs(health.gear_wear[2] - expected) < 1e-6, "second gear %v against %v", health.gear_wear[2], expected)
	testing.expect_value(test, health.gear_wear[1], 1)
	expected -= jolt * jolt * 0.04381
	sim.wear_gear(&health, &seed, {slot = 2, impulse = 1500}, 1)
	testing.expectf(test, abs(health.gear_wear[2] - expected) < 1e-6, "second gear %v against %v", health.gear_wear[2], expected)

	sim.wear_gear(&health, &seed, {slot = 2, impulse = 1e6}, 0)
	testing.expectf(test, abs(health.gear_wear[2] - expected) < 1e-6, "worn with wear off: %v", health.gear_wear[2])
	sim.wear_gear(&health, &seed, {slot = 2, impulse = 1e6}, 1)
	testing.expect_value(test, health.gear_wear[2], 0)
}

// a worn first jumps out under a load a sound second holds
@(test)
each_gear_holds_by_its_own_wear :: proc(test: ^testing.T) {
	worn := SOUND_DRIVETRAIN
	worn.gear_wear[1] = 0.02
	testing.expect_value(test, gear_after_a_step(worn, 500), sim.Gear(sim.Neutral{}))
	worn.gear_wear[1], worn.gear_wear[2] = 1, 0.02
	testing.expect_value(test, gear_after_a_step(worn, 500), sim.Gear(FIRST))
}
