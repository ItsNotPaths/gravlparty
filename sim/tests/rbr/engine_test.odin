package tests

import "core:math"
import "core:testing"
import sim "../../rbr"

RPM :: math.PI / 30

HEALTHY :: sim.Engine_Health {
	cylinders     = {{spark = true}, {spark = true}, {spark = true}, {spark = true}},
	oil_pump      = 1,
	coolant_flows = true,
}
RUNNING :: sim.Engine_Controls {
	pedal    = 1,
	ignition = true,
	fire     = {true, true, true, true},
}

// mean crank torque over whole cycles at a held speed, after the cylinders have filled at it
mean_torque :: proc(engine: sim.Engine, controls: sim.Engine_Controls, speed: sim.Real) -> sim.Real {
	state := sim.rest_engine(engine, 0, 1)
	state.smoothed_speed = speed
	for _ in 0 ..< 2000 do sim.turn_engine(engine, &state, controls, HEALTHY, speed, 0, STEP)
	work, angle: sim.Real
	for angle < 20 * sim.CYCLE {
		work += sim.turn_engine(engine, &state, controls, HEALTHY, speed, 0, STEP) * speed * STEP
		angle += speed * STEP
	}
	return work / angle
}

@(test)
work_table_follows_the_cycle :: proc(test: ^testing.T) {
	engine := made_up_engine()
	displacement := engine.geometry.displacement
	start, end := engine.work[0], engine.work[sim.CRANK_POSITIONS]
	testing.expect_value(test, start, sim.Work_Row{})
	// the intake stroke draws in one displacement at charge pressure
	testing.expect(test, abs(engine.work[64].burns[.Fast] - displacement) < 1e-6)
	testing.expect(test, abs(engine.work[64].crankcase + displacement) < 1e-6)
	testing.expect(test, abs(engine.work[128].crankcase) < 1e-6)
	testing.expect(test, abs(end.exhaust + displacement) < 1e-6)
	// with nothing burnt the compression comes back on the way down, less a little loss
	testing.expect(test, end.motoring > 0.94 * displacement && end.motoring < displacement)
}

@(test)
full_throttle_torque_curve :: proc(test: ^testing.T) {
	engine := made_up_engine()
	at_4500 := mean_torque(engine, RUNNING, 4500 * RPM)
	at_7000 := mean_torque(engine, RUNNING, 7000 * RPM)
	testing.expectf(test, at_4500 > 150 && at_4500 < 190, "4500 rpm: %v N m", at_4500)
	testing.expectf(test, at_7000 > 90 && at_7000 < at_4500, "7000 rpm: %v N m", at_7000)
}

@(test)
closed_throttle_brakes :: proc(test: ^testing.T) {
	engine := made_up_engine()
	lifted := RUNNING
	lifted.pedal = 0
	torque := mean_torque(engine, lifted, 4500 * RPM)
	testing.expectf(test, torque < 0, "closed at 4500 rpm: %v N m", torque)
	testing.expect(test, torque < mean_torque(engine, RUNNING, 4500 * RPM))
}

@(test)
cut_cylinders_only_pump :: proc(test: ^testing.T) {
	engine := made_up_engine()
	cut := RUNNING
	cut.fire = {false, false, false, false}
	torque := mean_torque(engine, cut, 4500 * RPM)
	testing.expectf(test, torque < 0, "all cut: %v N m", torque)
	no_ignition := RUNNING
	no_ignition.ignition = false
	testing.expect(test, abs(mean_torque(engine, no_ignition, 4500 * RPM) - torque) < 1e-3)
}

@(test)
nothing_fires_below_the_firing_speed :: proc(test: ^testing.T) {
	engine := made_up_engine()
	state := sim.rest_engine(engine, 0, 1)
	for _ in 0 ..< 4000 do sim.turn_engine(engine, &state, RUNNING, HEALTHY, 60, 0, STEP)
	for cylinder in state.cylinders do testing.expect(test, cylinder.burn == nil)
}

@(test)
rocking_crank_does_no_work :: proc(test: ^testing.T) {
	engine := made_up_engine()
	state := sim.rest_engine(engine, 0, 1)
	for _ in 0 ..< 10 do sim.turn_engine(engine, &state, RUNNING, HEALTHY, 30, 0, STEP)
	work: sim.Real
	for swing in 0 ..< 40 {
		state.speed = swing % 2 == 0 ? -20 : 20
		for _ in 0 ..< 10 {
			torque, _ := sim.turn_crank(engine, &state, RUNNING, HEALTHY, STEP)
			work += torque * state.speed * STEP
		}
	}
	// the gas alone; friction takes its share either way
	testing.expectf(test, abs(work) < 1e-3, "net gas work %v J", work)
}

@(test)
standing_torque_meets_turning_torque :: proc(test: ^testing.T) {
	engine := made_up_engine()
	state := sim.rest_engine(engine, 1.5 * math.PI, 1)
	standing := state
	still := sim.turn_engine(engine, &standing, RUNNING, HEALTHY, 0, 0, STEP)
	creeping := sim.turn_engine(engine, &state, RUNNING, HEALTHY, 1, 0, STEP)
	testing.expectf(test, abs(still - creeping) < 0.01 * abs(still) + 0.01, "standing %v, creeping %v", still, creeping)
	testing.expect(test, still != 0)
}

@(test)
long_step_stays_in_the_cycle :: proc(test: ^testing.T) {
	engine := made_up_engine()
	state := sim.rest_engine(engine, 0, 1)
	torque := sim.turn_engine(engine, &state, RUNNING, HEALTHY, sim.MAX_ENGINE_SPEED, 0, 0.05)
	testing.expect(test, !math.is_nan(torque) && !math.is_inf(torque))
	testing.expect(test, state.crank_angle >= 0 && state.crank_angle < sim.CYCLE)
	torque = sim.turn_engine(engine, &state, RUNNING, HEALTHY, -sim.MAX_ENGINE_SPEED, 0, 0.05)
	testing.expect(test, !math.is_nan(torque) && state.crank_angle >= 0 && state.crank_angle < sim.CYCLE)
}

// mean intake pressure over a second after spooling at full pedal for some seconds
spooled_boost :: proc(engine: sim.Engine, health: sim.Engine_Health, speed: sim.Real, seconds: int) -> sim.Real {
	state := sim.rest_engine(engine, 0, 1)
	state.smoothed_speed = speed
	for _ in 0 ..< seconds * 400 do sim.turn_engine(engine, &state, RUNNING, health, speed, 0, STEP)
	pressure: sim.Real
	for _ in 0 ..< 400 {
		sim.turn_engine(engine, &state, RUNNING, health, speed, 0, STEP)
		pressure += state.turbo.?.intake.pressure / 400
	}
	return pressure
}

@(test)
turbo_holds_the_boost_limit :: proc(test: ^testing.T) {
	engine := made_up_turbo_engine()
	turbo := engine.turbo.?
	for rpm in ([]sim.Real{3500, 6000, 7500}) {
		limit := sim.sample_curve(turbo.boost_speed_axis, turbo.boost_limit, rpm * RPM)
		boost := spooled_boost(engine, HEALTHY, rpm * RPM, 3)
		testing.expectf(test, abs(boost - limit) < 20000, "%v rpm: %v Pa against a %v Pa limit", rpm, boost, limit)
	}
	boosted := mean_torque(engine, RUNNING, 4500 * RPM)
	breathing := mean_torque(made_up_engine(), RUNNING, 4500 * RPM)
	testing.expectf(test, boosted > 2 * breathing, "boost %v N m against %v", boosted, breathing)
}

@(test)
turbo_lags_and_blows_off :: proc(test: ^testing.T) {
	engine := made_up_turbo_engine()
	speed := sim.Real(3500) * RPM
	state := sim.rest_engine(engine, 0, 1)
	state.smoothed_speed = speed
	for _ in 0 ..< 40 do sim.turn_engine(engine, &state, RUNNING, HEALTHY, speed, 0, STEP)
	testing.expectf(test, state.turbo.?.intake.pressure < 120000, "boost after 0.1 s: %v Pa", state.turbo.?.intake.pressure)
	for _ in 0 ..< 360 do sim.turn_engine(engine, &state, RUNNING, HEALTHY, speed, 0, STEP)
	limit := sim.sample_curve(engine.turbo.?.boost_speed_axis, engine.turbo.?.boost_limit, speed)
	testing.expectf(test, state.turbo.?.intake.pressure > limit - 30000, "boost after 1 s: %v Pa against a %v Pa limit", state.turbo.?.intake.pressure, limit)
	spooled := state.turbo.?.speed

	lifted := RUNNING
	lifted.pedal = 0
	for _ in 0 ..< 200 do sim.turn_engine(engine, &state, lifted, HEALTHY, speed, 0, STEP)
	testing.expectf(test, state.turbo.?.intake.pressure < 130000, "boost 0.5 s after lifting: %v Pa", state.turbo.?.intake.pressure)
	testing.expectf(test, state.turbo.?.speed < spooled / 3, "shaft %v rad/s against %v spooled", state.turbo.?.speed, spooled)
}

@(test)
intake_leak_loses_boost :: proc(test: ^testing.T) {
	engine := made_up_turbo_engine()
	leaking := HEALTHY
	leaking.intake_leak = 1
	sound := spooled_boost(engine, HEALTHY, 4500 * RPM, 2)
	leaked := spooled_boost(engine, leaking, 4500 * RPM, 2)
	testing.expectf(test, leaked < sound - 30000, "leaking %v Pa against %v", leaked, sound)
}

@(test)
ideal_compressor_heats_air_as_the_original :: proc(test: ^testing.T) {
	expected := sim.AMBIENT_AIR_TEMPERATURE * math.pow(sim.Real(2), sim.Real(0.25))
	testing.expectf(test, abs(sim.compressor_outlet(2, 1) - expected) < 0.01, "%v K against %v", sim.compressor_outlet(2, 1), expected)
	// a real compressor wastes the rest as heat
	testing.expect(test, sim.compressor_outlet(2, 0.7) > expected)
}

@(test)
turbo_maps_hold_at_their_edges :: proc(test: ^testing.T) {
	turbo := made_up_turbo()
	line := turbo.compressor[4].points
	_, stalled := sim.compressor_point(line, line[0].ratio)
	testing.expect(test, stalled, "a compressor at its first ratio is stalled")
	choked, choke_stalled := sim.compressor_point(line, -1)
	testing.expect(test, !choke_stalled && choked.flow == line[sim.TURBO_POINTS - 1].flow, "below the last ratio it gives the last point")
	middle, _ := sim.compressor_point(line, (line[1].ratio + line[2].ratio) / 2)
	testing.expect(test, abs(middle.flow - (line[1].flow + line[2].flow) / 2) < 1e-6)

	fastest := sim.blend_lines(turbo.compressor, 1e9)
	testing.expect(test, fastest == turbo.compressor[9].points, "past the last line it uses the last line")
	standing := sim.blend_lines(turbo.compressor, -5)
	testing.expect(test, standing == turbo.compressor[0].points, "below the first line it uses the first line")

	turbine := turbo.turbine[1].points
	testing.expect(test, sim.turbine_point(turbine, 1).flow == 0, "no flow below the turbine's first ratio")
	testing.expect(test, sim.turbine_point(turbine, 50).flow == turbine[sim.TURBO_POINTS - 1].flow)
}

// runs an engine at a held speed and pedal for some seconds
run_engine :: proc(engine: sim.Engine, state: ^sim.Engine_State, controls: sim.Engine_Controls, health: sim.Engine_Health, rpm: sim.Real, seconds: int) {
	state.smoothed_speed = rpm * RPM
	for _ in 0 ..< seconds * 400 do sim.turn_engine(engine, state, controls, health, rpm * RPM, 30, STEP)
}

@(test)
cooling_holds_a_hard_run_engine :: proc(test: ^testing.T) {
	engine := made_up_engine()
	state := sim.rest_engine(engine, 0, 1)
	run_engine(engine, &state, RUNNING, HEALTHY, 4500, 200)
	settling := state.block_temperature
	run_engine(engine, &state, RUNNING, HEALTHY, 4500, 20)
	testing.expectf(test, abs(state.block_temperature - settling) < 2, "block still moving: %v K to %v K", settling, state.block_temperature)
	testing.expectf(test, abs(state.jacket.temperature - engine.cooling.thermostat) < 2, "jacket %v K", state.jacket.temperature)
	testing.expect(test, state.radiator.mass == engine.cooling.radiator_start && state.jacket.mass == engine.cooling.jacket, "no coolant lost")
}

@(test)
holed_radiator_boils_the_engine_dry :: proc(test: ^testing.T) {
	engine := made_up_engine()
	holed := HEALTHY
	holed.radiator_hole = 1
	state := sim.rest_engine(engine, 0, 1)
	run_engine(engine, &state, RUNNING, holed, 4500, 200)
	testing.expectf(test, state.radiator.mass < engine.cooling.radiator_dry + 0.01, "radiator drained to %v kg", state.radiator.mass)
	testing.expectf(test, state.jacket.temperature >= sim.COOLANT_BOILING, "jacket %v K", state.jacket.temperature)
	testing.expectf(test, state.jacket.mass < engine.cooling.jacket, "jacket steamed to %v kg", state.jacket.mass)
}

@(test)
leaking_oil_branch_starves_and_drains :: proc(test: ^testing.T) {
	engine := made_up_engine()
	leaking := HEALTHY
	leaking.cylinders[2].oil_leak = 1
	sound := sim.rest_engine(engine, 0, 1)
	broken := sim.rest_engine(engine, 0, 1)
	run_engine(engine, &sound, RUNNING, HEALTHY, 3000, 1)
	run_engine(engine, &broken, RUNNING, leaking, 3000, 10)
	sound_flow := sim.pump_oil(engine.lubrication, &sound, HEALTHY, false, STEP)
	broken_flow := sim.pump_oil(engine.lubrication, &broken, leaking, false, STEP)
	testing.expect(test, sim.engine_friction(engine, sound, sound_flow) == 0, "a sound engine has no starvation friction")
	testing.expectf(test, sim.engine_friction(engine, broken, broken_flow) > 2 * engine.lubrication.starved_friction, "starved friction %v N m", sim.engine_friction(engine, broken, broken_flow))
	testing.expect(test, sound.oil == 1, "a sound engine keeps its oil")
	testing.expectf(test, broken.oil < 0.9, "leaking sump at %v", broken.oil)
}

// a dry sump still turns the pump with the crank: nothing reaches the cylinders, so all of them starve
@(test)
dry_engine_starves_every_cylinder :: proc(test: ^testing.T) {
	engine := made_up_engine()
	dry := sim.rest_engine(engine, 0, 1)
	run_engine(engine, &dry, RUNNING, HEALTHY, 3000, 1)
	dry.oil = 0
	flow := sim.pump_oil(engine.lubrication, &dry, HEALTHY, false, STEP)
	expected := sim.CYLINDERS * engine.lubrication.starved_friction
	friction := sim.engine_friction(engine, dry, flow)
	testing.expectf(test, abs(friction - expected) < 1e-3 * expected, "dry friction %v N m, %v expected", friction, expected)
}

@(test)
hot_block_cracks_boosted_cylinders :: proc(test: ^testing.T) {
	engine := made_up_engine()
	boosted := sim.Cylinder {
		charge = 268000,
		burn   = sim.burn_weights(sim.BURN_QUALITY),
	}
	cool, hot := boosted, boosted
	random: u32 = 7
	for _ in 0 ..< 100000 {
		sim.crack_cylinder(engine.block, &cool, engine.block.strong_below, &random)
		sim.crack_cylinder(engine.block, &hot, engine.block.weak_above, &random)
	}
	testing.expect(test, cool.damage == 0, "a cool block holds full boost")
	testing.expectf(test, hot.damage > 0.5, "a hot block cracked to %v", hot.damage)
}

@(test)
broken_engine_cannot_idle :: proc(test: ^testing.T) {
	engine := made_up_engine()
	state := sim.rest_engine(engine, 0, 1)
	testing.expect(test, sim.engine_can_run(state, HEALTHY))
	dry := state
	dry.oil = 0.05
	testing.expect(test, !sim.engine_can_run(dry, HEALTHY), "no oil, no idle")
	wrecked := state
	for index in 0 ..< 3 do wrecked.cylinders[index].damage = 0.8
	testing.expect(test, !sim.engine_can_run(wrecked, HEALTHY), "three broken cylinders, no idle")
	wrecked.smoothed_speed = 100
	testing.expect(test, sim.engine_can_run(wrecked, HEALTHY), "a fast engine keeps turning")
}
