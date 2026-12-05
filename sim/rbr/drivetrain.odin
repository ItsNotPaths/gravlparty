package sim

import "core:math"

// (hole drivetrain :tags (physics powertrain) :sev unchecked :needs (engine)) ported: gears and shifting, clutch, differentials, brakes, starter, one coupled solve; the shift timer, brakes, starter and its battery drain and the four wheel solve (clutch out) checked against the original, the one axle solve not; gears jump out past their torque; gear wear has no lock event to measure in the one solve, the wheels' drive coming off needs its own coordinate in it, and what a broken gearbox stops is not read (the operable test); ledger: ledger/drivetrain.txt

// The engine turns the gearbox through the clutch; the gearbox drives the centre differential, which splits to the
// front and rear differentials, each splitting to its two wheels. With one axle driven the gearbox drives that
// axle's differential alone and the other axle's wheels roll free. The clutch, the differentials' plates and the
// brakes are friction couplings: each holds its two sides together up to its torque and slips at that torque
// beyond. They are solved together each step.
//
// The original solved the wheels and differentials as a 4 x 4 system and switched stuck wheels and locked
// differentials in and out by hand, with the engine a step behind; here every coupling, the clutch with it, goes
// through one projected Gauss-Seidel solve.

MAX_FORWARD_GEARS :: 6

Neutral :: struct {}
Reverse :: struct {}
Forward_Gear :: struct {
	index: int, // 0 first
}
Gear :: union #no_nil {
	Neutral,
	Reverse,
	Forward_Gear,
}

// plates that hold the two outputs together up to a torque, which the control unit scales
Plate_Differential :: struct {
	max_torque: f32, // N m at full lock
}
Locked_Differential :: struct {}
Open_Differential :: struct {}
Differential :: union #no_nil {
	Plate_Differential,
	Locked_Differential,
	Open_Differential,
}

Differential_Position :: enum {
	Centre,
	Front,
	Rear,
}

Brake :: struct {
	foot_pressure:      f32, // Pa at full pedal
	handbrake_pressure: f32, // Pa at full lever
	piston_area:        f32, // m2
	radius:             f32, // m, effective
	// pad on disc; the original tracked disc heat for a fade curve, then reset the disc to 500 K every step,
	// so RBR's brakes always gripped at that temperature's 0.398
	friction:           f32,
}

Drivetrain :: struct {
	driven:         [Axle]bool, // the axles the gearbox turns; both through the centre differential
	reverse:        f32, // gearbox ratio, negative
	forward:        [MAX_FORWARD_GEARS]f32,
	forward_gears:  int,
	final_ratio:    f32, // final drive over the drop gear
	input_inertia:  f32, // kg m2, the gearbox input shaft
	output_inertia: f32, // kg m2, the gearbox output shaft
	// kg m2 each; the original never read the car's WheelInertia (2.0) and spun every wheel at 1.0
	wheel_inertia:  f32,
	clutch:         f32, // N m the clutch holds with the pedal up
	// N m through the clutch a gear holds, against the engine braking and driving; past them it jumps out
	gear_torque_least: f32,
	gear_torque_most:  f32,
	shift_out:      f32, // s from the start of a shift until the old gear is out
	shift_in:       f32, // s until the new one is in
	differentials:  [Differential_Position]Differential,
	brakes:         [Corner]Brake,
	starter:        f32, // N m
}

Shift :: struct {
	to:   Gear,
	time: f32, // s since it began
}

Drivetrain_State :: struct {
	engine_speed:       f32, // rad/s
	spins:              [Corner]f32, // rad/s, rolling forward positive
	gear:               Gear, // engaged; neutral between gears
	shift:              Maybe(Shift),
	last_engine_torque: f32, // N m, for the two step mean
}

Drivetrain_Controls :: struct {
	clutch:    f32, // pedal, 0 up to 1 down
	brake:     f32, // 0 to 1
	handbrake: f32, // 0 to 1
	gear:      Gear, // wanted
	starter:   bool,
	locks:     [Differential_Position]f32, // 0 to 1, the control unit's plate pressure
}

Drivetrain_Health :: struct {
	clutch:  f32, // 1 sound, 0 burnt out
	brakes:  bool,
	starter: bool,
	battery: f32, // 0 to 1
	gears:   f32, // 1 sound; the share of their torque limits the gears still hold
	gearbox: bool, // shifts; broken, the gear in stays in and one out stays out
}

// what each wheel's tyre does to its spin this step
Wheel_Drag :: struct {
	spin_torque: f32, // N m, speeding the spin up
	hold_torque: f32, // N m the standing patch resists turning with
}

// The original took 1.05 of the engine's torque, with no reason given, averaged over the last two steps.
ENGINE_TORQUE_GAIN :: 1.05
// a plate differential's lock fades in as its input shaft turns between these speeds, so it is open at a standstill
PLATE_LOCK_FROM :: 1.0 // rad/s
PLATE_LOCK_FULL :: 2.0 // rad/s
// the starter gives full torque up to its first speed, nothing from the second
STARTER_FULL_SPEED :: 300.0 // rad/s
STARTER_CUT_SPEED :: 400.0 // rad/s
BATTERY_DRAIN :: 0.02 // per second at full share
SOLVE_PASSES :: 24

// The solve's coordinates. Each axle turns at its mean and slips left minus right. With both axles driven the
// gearbox turns the mean of all four and Split is the centre slip, front minus rear; with one, the gearbox turns
// that axle's mean and Split is the other axle's own mean. Either way the directions are orthogonal, so the wheels'
// inertia stays diagonal in them.
Coordinate :: enum {
	Engine,
	Gearbox,
	Split,
	Front_Slip,
	Rear_Slip,
}

@(rodata)
WHEEL_AXLES := [Corner]Axle {
	.Front_Left  = .Front,
	.Front_Right = .Front,
	.Rear_Left   = .Rear,
	.Rear_Right  = .Rear,
}
// a wheel's share of its axle's slip
@(rodata)
WHEEL_SIDES := [Corner]f32 {
	.Front_Left  = 0.5,
	.Front_Right = -0.5,
	.Rear_Left   = 0.5,
	.Rear_Right  = -0.5,
}
@(rodata)
AXLE_SLIPS := [Axle]Coordinate {
	.Front = .Front_Slip,
	.Rear  = .Rear_Slip,
}
@(rodata)
DIFFERENTIAL_SLIPS := [Differential_Position]Coordinate {
	.Centre = .Split,
	.Front  = .Front_Slip,
	.Rear   = .Rear_Slip,
}

// a velocity row the solve holds at zero, with at most this much torque
Coupling :: struct {
	row:     [Coordinate]f32,
	limit:   f32, // N m
	applied: f32, // N s so far this step
}

gear_ratio :: proc(drivetrain: Drivetrain, gear: Gear) -> (ratio: f32, engaged: bool) {
	switch selected in gear {
	case Neutral:
		return 0, false
	case Reverse:
		return drivetrain.reverse, true
	case Forward_Gear:
		if selected.index < 0 || selected.index >= drivetrain.forward_gears do return 0, false
		return drivetrain.forward[selected.index], true
	}
	return 0, false
}

// The old gear comes out partway into a shift and the new one goes in at its end; between them no torque passes.
// The time is judged before this step adds to it, as in the original.
shift_gears :: proc(drivetrain: Drivetrain, state: ^Drivetrain_State, wanted: Gear, step: f32) {
	if _, shifting := state.shift.?; !shifting && wanted != state.gear do state.shift = Shift{}
	shift, shifting := &state.shift.?
	if !shifting do return
	shift.to = wanted
	if shift.time >= drivetrain.shift_in {
		state.gear = shift.to
		state.shift = nil
		return
	}
	if shift.time >= drivetrain.shift_out do state.gear = Neutral{}
	shift.time += step
}

// One step of the drivetrain, given the engine's torque at the speed the drivetrain kept. Returns the torque that
// spun each wheel up, for the car's reaction.
step_drivetrain :: proc(
	drivetrain: Drivetrain,
	engine_inertia: f32,
	state: ^Drivetrain_State,
	controls: Drivetrain_Controls,
	health: Drivetrain_Health,
	wheels: [Corner]Wheel_Drag,
	engine_torque: f32,
	step: f32,
) -> (
	spin_up: [Corner]f32,
) {
	// a broken gearbox stops a shift under way where it is, as the original did
	if health.gearbox do shift_gears(drivetrain, state, controls.gear, step)
	gearing, engaged := gear_ratio(drivetrain, state.gear)
	gearing *= drivetrain.final_ratio
	rows := wheel_rows(drivetrain.driven)

	inertia: [Coordinate]f32
	for row in rows {
		for value, coordinate in row do inertia[coordinate] += value * value * drivetrain.wheel_inertia
	}
	inertia[.Engine] = engine_inertia
	inertia[.Gearbox] += square(drivetrain.final_ratio) * drivetrain.output_inertia
	if engaged do inertia[.Gearbox] += square(gearing) * drivetrain.input_inertia
	else do inertia[.Engine] += drivetrain.input_inertia

	torque := ENGINE_TORQUE_GAIN * engine_torque
	forces: [Coordinate]f32
	forces[.Engine] = (torque + state.last_engine_torque) / 2 + drivetrain.starter * starter_share(state.engine_speed, controls.starter, health)
	state.last_engine_torque = torque
	for wheel, corner in wheels {
		for value, coordinate in rows[corner] do forces[coordinate] += value * wheel.spin_torque
	}

	speeds := coordinates_of(rows, state.engine_speed, state.spins)
	couplings: [1 + len(Differential_Position) + len(Corner)]Coupling
	count := 0
	if engaged {
		couplings[count] = {row = #partial [Coordinate]f32{.Engine = 1, .Gearbox = -gearing}, limit = (1 - controls.clutch) * health.clutch * drivetrain.clutch}
		count += 1
	}
	for differential, position in drivetrain.differentials {
		if !has_differential(drivetrain.driven, position) do continue
		limit, coupled := differential_limit(differential, controls.locks[position], differential_input(rows, position, speeds))
		if !coupled do continue
		couplings[count] = {limit = limit}
		couplings[count].row[DIFFERENTIAL_SLIPS[position]] = 1
		count += 1
	}
	for brake, corner in drivetrain.brakes {
		couplings[count] = {row = rows[corner], limit = wheels[corner].hold_torque}
		if health.brakes do couplings[count].limit += brake_torque(brake, controls.brake, controls.handbrake)
		count += 1
	}

	for &speed, coordinate in speeds do speed += forces[coordinate] / inertia[coordinate] * step
	solve_couplings(couplings[:count], inertia, &speeds, step)
	if engaged {
		through := -couplings[0].applied / step
		if through < health.gears * drivetrain.gear_torque_least || through > health.gears * drivetrain.gear_torque_most do state.gear = Neutral{}
	}

	old_spins := state.spins
	state.engine_speed = speeds[.Engine]
	for corner in Corner {
		state.spins[corner] = row_speed(rows[corner], speeds)
		spin_up[corner] = drivetrain.wheel_inertia * (state.spins[corner] - old_spins[corner]) / step
	}
	return spin_up
}

// each wheel's spin in the coordinates
wheel_rows :: proc(driven: [Axle]bool) -> (rows: [Corner][Coordinate]f32) {
	both := driven[.Front] && driven[.Rear]
	for &row, corner in rows {
		axle := WHEEL_AXLES[corner]
		row[AXLE_SLIPS[axle]] = WHEEL_SIDES[corner]
		if !driven[axle] {
			row[.Split] = 1
			continue
		}
		row[.Gearbox] = 1
		if both do row[.Split] = axle == .Front ? 0.5 : -0.5
	}
	return rows
}

// one differential on each driven axle, and the centre one between two
has_differential :: proc(driven: [Axle]bool, position: Differential_Position) -> bool {
	switch position {
	case .Centre:
		return driven[.Front] && driven[.Rear]
	case .Front:
		return driven[.Front]
	case .Rear:
		return driven[.Rear]
	}
	return false
}

// rad/s the gearbox's output turns at, as a wheel's spin: the mean of the driven wheels
gearbox_speed :: proc(drivetrain: Drivetrain, state: Drivetrain_State) -> f32 {
	return coordinates_of(wheel_rows(drivetrain.driven), state.engine_speed, state.spins)[.Gearbox]
}

// Passes over every coupling in turn, each time taking out its slip within its torque limit.
solve_couplings :: proc(couplings: []Coupling, inertia: [Coordinate]f32, speeds: ^[Coordinate]f32, step: f32) {
	for _ in 0 ..< SOLVE_PASSES {
		for &coupling in couplings {
			resistance: f32
			for value, coordinate in coupling.row do resistance += value * value / inertia[coordinate]
			if resistance == 0 do continue
			most := coupling.limit * step
			total := clamp(coupling.applied - row_speed(coupling.row, speeds^) / resistance, -most, most)
			impulse := total - coupling.applied
			coupling.applied = total
			for value, coordinate in coupling.row do speeds[coordinate] += impulse * value / inertia[coordinate]
		}
	}
}

row_speed :: proc(row: [Coordinate]f32, speeds: [Coordinate]f32) -> f32 {
	sum: f32
	for value, coordinate in row do sum += value * speeds[coordinate]
	return sum
}

// the rows are orthogonal, so each coordinate is the spins projected on its column
coordinates_of :: proc(rows: [Corner][Coordinate]f32, engine_speed: f32, spins: [Corner]f32) -> (speeds: [Coordinate]f32) {
	weights: [Coordinate]f32
	for row, corner in rows {
		for value, coordinate in row {
			speeds[coordinate] += value * spins[corner]
			weights[coordinate] += value * value
		}
	}
	for &speed, coordinate in speeds do if weights[coordinate] != 0 do speed /= weights[coordinate]
	speeds[.Engine] = engine_speed
	return speeds
}

// rad/s a differential's input shaft turns at, as a wheel's spin
differential_input :: proc(rows: [Corner][Coordinate]f32, position: Differential_Position, speeds: [Coordinate]f32) -> f32 {
	switch position {
	case .Centre:
		return speeds[.Gearbox]
	case .Front:
		return axle_speed(rows, .Front, speeds)
	case .Rear:
		return axle_speed(rows, .Rear, speeds)
	}
	return 0
}

axle_speed :: proc(rows: [Corner][Coordinate]f32, axle: Axle, speeds: [Coordinate]f32) -> f32 {
	mean: f32
	for row, corner in rows do if WHEEL_AXLES[corner] == axle do mean += row_speed(row, speeds) / 2
	return mean
}

// N m a differential's plates hold, which fade in with its input's speed; an open one couples nothing
differential_limit :: proc(differential: Differential, lock: f32, input: f32) -> (limit: f32, coupled: bool) {
	switch kind in differential {
	case Open_Differential:
		return 0, false
	case Locked_Differential:
		return math.INF_F32, true
	case Plate_Differential:
		fade := clamp((abs(input) - PLATE_LOCK_FROM) / (PLATE_LOCK_FULL - PLATE_LOCK_FROM), 0, 1)
		return kind.max_torque * lock * fade, true
	}
	return 0, false
}

brake_torque :: proc(brake: Brake, pedal: f32, lever: f32) -> f32 {
	pressure := brake.foot_pressure * pedal + brake.handbrake_pressure * lever
	return brake.radius * brake.friction * brake.piston_area * pressure
}

// Share of the starter's torque turning the engine, which also drains the battery. The original gave the whole
// battery's torque up to the first speed and dropped the battery above it.
starter_share :: proc(engine_speed: f32, turning: bool, health: Drivetrain_Health) -> f32 {
	if !turning || !health.starter || engine_speed >= STARTER_CUT_SPEED do return 0
	fade := clamp((STARTER_CUT_SPEED - engine_speed) / (STARTER_CUT_SPEED - STARTER_FULL_SPEED), 0, 1)
	return health.battery * fade
}

// a full battery drains in 50 s of turning the starter, scaled by the damage setting's wear
drain_battery :: proc(health: ^Drivetrain_Health, starter_share: f32, wear: f32, step: f32) {
	health.battery -= BATTERY_DRAIN * wear * starter_share * step
}
