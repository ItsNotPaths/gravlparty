package sim

import "core:math"

// (hole drivetrain :tags (physics powertrain) :sev unchecked :needs (engine)) ported: gears and shifting, clutch, differentials, brakes, starter; a parts graph in place of the original's solve; the shift timer, brakes, starter and its battery drain checked against the original, the four wheel solve (clutch out) checked before the parts graph; gears jump out past their torque; gears wear as they go in and as the clutch grips again; ledger: ledger/drivetrain.txt

// Every spinning part is a body with its own inertia. The engine turns the gearbox's input shaft through the clutch,
// the gear in mesh turns the output shaft, the final drive turns the centre differential's carrier, which splits to
// the front and rear carriers, each splitting to its two side gears, each turning its wheel through a half shaft.
// With one axle driven the final drive turns that axle's carrier and the other axle's wheels roll free.
// Each link is a row the solve holds at no relative speed: gear meshes, the differentials' carrier at the mean of
// its sides and the half shafts rigid; the clutch, the differentials' plates and the brakes up to their torque.
// The rigid links and the gripping ones are solved together exactly; a link past its torque slips at it.
//
// The original solved the wheels and differentials as a 4 x 4 system, switched stuck wheels and locked
// differentials in and out by hand, ran the engine a step behind, and kept a stand-in wheel in the solve for a wheel
// whose drive came off.

MAX_FORWARD_GEARS :: 6
// reverse, then the forward gears
GEAR_SLOTS :: 1 + MAX_FORWARD_GEARS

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
	max_torque: Real, // N m at full lock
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
	foot_pressure:      Real, // Pa at full pedal
	handbrake_pressure: Real, // Pa at full lever
	piston_area:        Real, // m2
	radius:             Real, // m, effective
	// pad on disc; the original tracked disc heat for a fade curve, then reset the disc to 500 K every step,
	// so RBR's brakes always gripped at that temperature's 0.398
	friction:           Real,
}

Drivetrain :: struct {
	driven:         [Axle]bool, // the axles the gearbox turns; both through the centre differential
	reverse:        Real, // gearbox ratio, negative
	forward:        [MAX_FORWARD_GEARS]Real,
	forward_gears:  int,
	final_ratio:    Real, // final drive over the drop gear
	// kg m2, the gearbox input shaft; RBR's 0.1 is heavy for one, see sync_input_shaft
	input_inertia:  Real,
	output_inertia: Real, // kg m2, the gearbox output shaft
	carrier_inertia:   Real, // kg m2, each differential's carrier; RBR's data has none
	side_gear_inertia: Real, // kg m2, each differential side gear; RBR's data has none
	// kg m2 each; the original never read the car's WheelInertia (2.0) and spun every wheel at 1.0
	wheel_inertia:  Real,
	clutch:         Real, // N m the clutch holds with the pedal up
	// N m through the clutch a gear holds, against the engine braking and driving; past them it jumps out
	gear_torque_least: Real,
	gear_torque_most:  Real,
	shift_out:      Real, // s from the start of a shift until the old gear is out
	shift_in:       Real, // s until the new one is in
	differentials:  [Differential_Position]Differential,
	brakes:         [Corner]Brake,
	starter:        Real, // N m
}

Shift :: struct {
	to:   Gear,
	time: Real, // s since it began
}

// the parts that spin, each in its own rad/s, forward positive
Part :: enum {
	Engine,
	Input, // the gearbox's input shaft, the clutch's driven side
	Output, // the gearbox's output shaft, at the final drive's ratio to its carrier
	Centre_Carrier,
	Front_Carrier,
	Rear_Carrier,
	Front_Left_Side, // side gears
	Front_Right_Side,
	Rear_Left_Side,
	Rear_Right_Side,
	Front_Left_Wheel,
	Front_Right_Wheel,
	Rear_Left_Wheel,
	Rear_Right_Wheel,
}

@(rodata)
WHEEL_PARTS := [Corner]Part {
	.Front_Left  = .Front_Left_Wheel,
	.Front_Right = .Front_Right_Wheel,
	.Rear_Left   = .Rear_Left_Wheel,
	.Rear_Right  = .Rear_Right_Wheel,
}
@(rodata)
SIDE_PARTS := [Corner]Part {
	.Front_Left  = .Front_Left_Side,
	.Front_Right = .Front_Right_Side,
	.Rear_Left   = .Rear_Left_Side,
	.Rear_Right  = .Rear_Right_Side,
}
@(rodata)
CARRIER_PARTS := [Differential_Position]Part {
	.Centre = .Centre_Carrier,
	.Front  = .Front_Carrier,
	.Rear   = .Rear_Carrier,
}
@(rodata)
WHEEL_AXLES := [Corner]Axle {
	.Front_Left  = .Front,
	.Front_Right = .Front,
	.Rear_Left   = .Rear,
	.Rear_Right  = .Rear,
}
// each differential's two sides, left or front first
@(rodata)
DIFFERENTIAL_SIDES := [Differential_Position][2]Part {
	.Centre = {.Front_Carrier, .Rear_Carrier},
	.Front  = {.Front_Left_Side, .Front_Right_Side},
	.Rear   = {.Rear_Left_Side, .Rear_Right_Side},
}

Drivetrain_State :: struct {
	speeds:             [Part]Real, // rad/s
	gear:               Gear, // engaged; neutral between gears
	shift:              Maybe(Shift),
	last_engine_torque: Real, // N m, for the two step mean
	clutch_slipping:    bool,
	wear_seed:          u32, // the original's generator for gear wear
}

Drivetrain_Controls :: struct {
	clutch:    Real, // pedal, 0 up to 1 down
	brake:     Real, // 0 to 1
	handbrake: Real, // 0 to 1
	gear:      Gear, // wanted
	starter:   bool,
	locks:     [Differential_Position]Real, // 0 to 1, the control unit's plate pressure
}

Drivetrain_Health :: struct {
	clutch:  Real, // 1 sound, 0 burnt out
	brakes:  bool,
	starter: bool,
	battery: Real, // 0 to 1
	gears:   Real, // 1 sound; the share of their torque limits the gears still hold
	gear_wear: [GEAR_SLOTS]Real, // 1 sound; each gear's own share, worn as it goes in
	gearbox: bool, // shifts; broken, the gear in stays in and one out stays out
	broken_half_shafts: bit_set[Corner], // the wheel rolls free of its side gear
}

// what each wheel's tyre does to its spin this step
Wheel_Drag :: struct {
	spin_torque: Real, // N m, speeding the spin up
	hold_torque: Real, // N m the standing patch resists turning with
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
// the most passes sorting the capped links into gripping and slipping, one link each pass
GRIP_PASSES :: 4 * MAX_LINKS
// rad/s a link may be in the wrong by, over the rounding of speeds in the hundreds; less and a link slipping at
// exactly its torque flips back and forth
GRIP_TOLERANCE :: 1e-3

// a row the solve holds at no relative speed, rigid or up to a torque
Rigid :: struct {}
Capped :: struct {
	limit: Real, // N m
}
Hold :: union #no_nil {
	Rigid,
	Capped,
}
Link :: struct {
	row:  [Part]Real,
	hold: Hold,
}
// clutch, gear, final drive, three differential means and plates, four half shafts and brakes
MAX_LINKS :: 3 + 2 * len(Differential_Position) + 2 * len(Corner)
Links :: struct {
	items: [MAX_LINKS]Link,
	count: int,
}

add_link :: proc(links: ^Links, row: [Part]Real, hold: Hold) {
	links.items[links.count] = {row, hold}
	links.count += 1
}

// standing in neutral, the clutch in and the gearbox's input shaft turning with the engine
rest_drivetrain :: proc(engine_speed: Real) -> Drivetrain_State {
	return {speeds = #partial {.Engine = engine_speed, .Input = engine_speed}, gear = Neutral{}, wear_seed = WEAR_SEED}
}

// Every car started from the same seed; the original drew from it only to wear gears.
WEAR_SEED :: 0x130807
WEAR_SCALE :: 0.0005

// a gear taking a jolt: going in, or the clutch gripping again
Gear_Lock :: struct {
	slot:    int,
	impulse: Real, // N s
}

gear_slot :: proc(gear: Gear) -> (slot: int, has_slot: bool) {
	switch selected in gear {
	case Neutral:
		return 0, false
	case Reverse:
		return 0, true
	case Forward_Gear:
		return 1 + selected.index, selected.index >= 0 && selected.index < MAX_FORWARD_GEARS
	}
	return 0, false
}

// The gear loses the square of its jolt times a draw of 0 to 1, scaled by the damage setting's wear.
wear_gear :: proc(health: ^Drivetrain_Health, seed: ^u32, lock: Gear_Lock, wear: Real) {
	seed^ = seed^ * 0x2000081 + 0xe623f41d
	draw := f64(seed^ % 100001) * f64(Real(1e-5))
	jolt := f64(abs(lock.impulse)) * f64(wear) * f64(Real(WEAR_SCALE))
	health.gear_wear[lock.slot] = clamp(Real(f64(health.gear_wear[lock.slot]) - jolt * jolt * draw), 0, 1)
}

gear_ratio :: proc(drivetrain: Drivetrain, gear: Gear) -> (ratio: Real, engaged: bool) {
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
shift_gears :: proc(drivetrain: Drivetrain, state: ^Drivetrain_State, wanted: Gear, step: Real) {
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
// spun each wheel up, for the car's reaction, and a gear's jolt when one went in or the clutch gripped again.
step_drivetrain :: proc(
	drivetrain: Drivetrain,
	engine_inertia: Real,
	state: ^Drivetrain_State,
	controls: Drivetrain_Controls,
	health: Drivetrain_Health,
	wheels: [Corner]Wheel_Drag,
	engine_torque: Real,
	step: Real,
) -> (
	spin_up: [Corner]Real,
	lock: Maybe(Gear_Lock),
) {
	before := state.gear
	// a broken gearbox stops a shift under way where it is, as the original did
	if health.gearbox do shift_gears(drivetrain, state, controls.gear, step)
	inertia := part_inertia(drivetrain, engine_inertia)

	torque := ENGINE_TORQUE_GAIN * engine_torque
	forces: [Part]Real
	forces[.Engine] = (torque + state.last_engine_torque) / 2 + drivetrain.starter * starter_share(state.speeds[.Engine], controls.starter, health)
	state.last_engine_torque = torque
	for wheel, corner in wheels do forces[WHEEL_PARTS[corner]] = wheel.spin_torque

	links: Links
	// the clutch first, for the torque through it
	add_link(&links, geared_row(.Engine, .Input, 1), Capped{(1 - controls.clutch) * health.clutch * drivetrain.clutch})
	ratio, engaged := gear_ratio(drivetrain, state.gear)
	went_in := engaged && before != state.gear
	// the original's jolt: what the engine and input shaft would take to jump to the gear's speed
	jump := (drivetrain.input_inertia + engine_inertia) * (ratio * state.speeds[.Output] - state.speeds[.Engine])
	if engaged {
		sync_input_shaft(&state.speeds, ratio)
		add_link(&links, geared_row(.Input, .Output, ratio), Rigid{})
	}
	add_link(&links, geared_row(.Output, CARRIER_PARTS[driving_differential(drivetrain.driven)], drivetrain.final_ratio), Rigid{})
	for differential, position in drivetrain.differentials {
		if !has_differential(drivetrain.driven, position) do continue
		sides := DIFFERENTIAL_SIDES[position]
		add_link(&links, mean_row(CARRIER_PARTS[position], sides), Rigid{})
		apart := geared_row(sides[0], sides[1], 1)
		switch kind in differential {
		case Open_Differential:
		case Locked_Differential:
			add_link(&links, apart, Rigid{})
		case Plate_Differential:
			add_link(&links, apart, Capped{plate_torque(kind, controls.locks[position], state.speeds[CARRIER_PARTS[position]])})
		}
	}
	for corner in Corner {
		wheel := WHEEL_PARTS[corner]
		if drivetrain.driven[WHEEL_AXLES[corner]] && corner not_in health.broken_half_shafts {
			add_link(&links, geared_row(SIDE_PARTS[corner], wheel, 1), Rigid{})
		}
		limit := wheels[corner].hold_torque
		if health.brakes do limit += brake_torque(drivetrain.brakes[corner], controls.brake, controls.handbrake)
		held: [Part]Real
		held[wheel] = 1
		add_link(&links, held, Capped{limit})
	}

	old_spins := wheel_spins(state^)
	for &speed, part in state.speeds do speed += forces[part] / inertia[part] * step
	impulses, grips := solve_links(links, inertia, &state.speeds, step)
	slot, has_slot := gear_slot(state.gear)
	clutch_slipping := grips[0] != .Gripping
	if engaged && has_slot {
		if went_in {
			lock = Gear_Lock{slot, jump}
		} else if state.clutch_slipping && !clutch_slipping {
			lock = Gear_Lock{slot, impulses[0]}
		}
		through := -impulses[0] / step
		held := health.gears * health.gear_wear[slot]
		if through < held * drivetrain.gear_torque_least || through > held * drivetrain.gear_torque_most do state.gear = Neutral{}
	}
	state.clutch_slipping = clutch_slipping
	for corner in Corner {
		spin_up[corner] = drivetrain.wheel_inertia * (state.speeds[WHEEL_PARTS[corner]] - old_spins[corner]) / step
	}
	return spin_up, lock
}

// a row holding the first part at the ratio times the second's speed
geared_row :: proc(first: Part, second: Part, ratio: Real) -> (row: [Part]Real) {
	row[first] = 1
	row[second] = -ratio
	return row
}

// a row holding a differential's carrier at the mean of its two sides
mean_row :: proc(carrier: Part, sides: [2]Part) -> (row: [Part]Real) {
	row[carrier] = 1
	row[sides[0]] = -0.5
	row[sides[1]] = -0.5
	return row
}

// RBR's model, not a gearbox's: the input shaft takes the gear's speed for free, its spin thrown away, and the clutch
// then brings the engine to it. A real synchro would hand that spin to the wheels, but RBR's input shaft is heavy
// (0.1 kg m2, 21 at the wheels in first, five times the wheels) and its acceleration in first was tuned on it: with
// synchros the shaft kicks the wheels at every gear going in (to 18 rad/s at a launch) and the cars ran 20 m ahead of
// RBR's in 4 s of scripted driving on every surface; a lighter shaft pulled harder in first instead. With this, 1 to
// 2 m (rbr-native behave, against the old solve).
sync_input_shaft :: proc(speeds: ^[Part]Real, ratio: Real) {
	speeds[.Input] = ratio * speeds[.Output]
}

part_inertia :: proc(drivetrain: Drivetrain, engine_inertia: Real) -> (inertia: [Part]Real) {
	inertia[.Engine] = engine_inertia
	inertia[.Input] = drivetrain.input_inertia
	inertia[.Output] = drivetrain.output_inertia
	for part in CARRIER_PARTS do inertia[part] = drivetrain.carrier_inertia
	for part in SIDE_PARTS do inertia[part] = drivetrain.side_gear_inertia
	for part in WHEEL_PARTS do inertia[part] = drivetrain.wheel_inertia
	return inertia
}

wheel_spins :: proc(state: Drivetrain_State) -> (spins: [Corner]Real) {
	for part, corner in WHEEL_PARTS do spins[corner] = state.speeds[part]
	return spins
}

// the differential the final drive turns: the centre one between two driven axles, else the driven axle's own
driving_differential :: proc(driven: [Axle]bool) -> Differential_Position {
	if driven[.Front] && driven[.Rear] do return .Centre
	return driven[.Front] ? .Front : .Rear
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

// rad/s the gearbox's output turns at, as a wheel's spin: its differential's carrier
gearbox_speed :: proc(drivetrain: Drivetrain, state: Drivetrain_State) -> Real {
	return state.speeds[CARRIER_PARTS[driving_differential(drivetrain.driven)]]
}

// how a capped link holds in a pass: gripping, or slipping at its torque one way or the other
Grip :: enum {
	Gripping,
	Slipping_Forward,
	Slipping_Back,
}

// Each link's impulse this step, N s, applied to the speeds. Every link first grips. Each pass then changes the one
// link most in the wrong: a gripping one pushing furthest past its torque slips at it, the way it was pushing; a
// slipping one whose side overtakes the other grips again. One at a time, so the passes cannot go round in a ring.
solve_links :: proc(links: Links, inertia: [Part]Real, speeds: ^[Part]Real, step: Real) -> (impulses: [MAX_LINKS]Real, grips: [MAX_LINKS]Grip) {
	free := speeds^
	for _ in 0 ..< GRIP_PASSES {
		impulses = solve_gripping(links, grips, inertia, free, step)
		speeds^ = free
		for index in 0 ..< links.count do apply_link_impulse(links.items[index].row, impulses[index], inertia, speeds)
		worst: Maybe(int)
		worst_wrong: Real = GRIP_TOLERANCE
		for index in 0 ..< links.count {
			capped, is_capped := links.items[index].hold.(Capped)
			if !is_capped do continue
			wrong: Real
			switch grips[index] {
			case .Gripping:
				wrong = (abs(impulses[index]) - capped.limit * step) * row_resistance(links.items[index].row, inertia)
			case .Slipping_Forward, .Slipping_Back:
				wrong = row_speed(links.items[index].row, speeds^) * math.sign(impulses[index])
			}
			if wrong > worst_wrong do worst, worst_wrong = index, wrong
		}
		index, found := worst.?
		if !found do break
		switch grips[index] {
		case .Gripping:
			grips[index] = impulses[index] > 0 ? .Slipping_Forward : .Slipping_Back
		case .Slipping_Forward, .Slipping_Back:
			grips[index] = .Gripping
		}
	}
	return impulses, grips
}

// The gripping links' impulses solved together so each holds its row at no speed, with the slipping ones at their
// torque. A whisker added to each diagonal keeps links that repeat others, such as a
// locked differential between two held wheels, from leaving the system singular.
solve_gripping :: proc(links: Links, grips: [MAX_LINKS]Grip, inertia: [Part]Real, free: [Part]Real, step: Real) -> (impulses: [MAX_LINKS]Real) {
	speeds := free
	for index in 0 ..< links.count {
		if grips[index] == .Gripping do continue
		most := links.items[index].hold.(Capped).limit * step
		impulses[index] = grips[index] == .Slipping_Forward ? most : -most
		apply_link_impulse(links.items[index].row, impulses[index], inertia, &speeds)
	}
	gripping: [MAX_LINKS]int
	count := 0
	for index in 0 ..< links.count do if grips[index] == .Gripping {
		gripping[count] = index
		count += 1
	}
	system: [MAX_LINKS][MAX_LINKS]f64
	values: [MAX_LINKS]f64
	for row_index in 0 ..< count {
		row := links.items[gripping[row_index]].row
		for column_index in 0 ..< count {
			column := links.items[gripping[column_index]].row
			for part in Part do system[row_index][column_index] += f64(row[part]) * f64(column[part]) / f64(inertia[part])
		}
		system[row_index][row_index] *= 1 + 1e-9
		values[row_index] = -f64(row_speed(row, speeds))
	}
	solve_linear(&system, &values, count)
	for row_index in 0 ..< count do impulses[gripping[row_index]] = Real(values[row_index])
	return impulses
}

// Gaussian elimination with the largest pivot in each column; the answer replaces values.
solve_linear :: proc(system: ^[MAX_LINKS][MAX_LINKS]f64, values: ^[MAX_LINKS]f64, count: int) {
	for column in 0 ..< count {
		pivot := column
		for row in column + 1 ..< count do if abs(system[row][column]) > abs(system[pivot][column]) do pivot = row
		system[column], system[pivot] = system[pivot], system[column]
		values[column], values[pivot] = values[pivot], values[column]
		if system[column][column] == 0 do continue
		for row in column + 1 ..< count {
			factor := system[row][column] / system[column][column]
			for index in column ..< count do system[row][index] -= factor * system[column][index]
			values[row] -= factor * values[column]
		}
	}
	for column := count - 1; column >= 0; column -= 1 {
		sum := values[column]
		for index in column + 1 ..< count do sum -= system[column][index] * values[index]
		values[column] = system[column][column] == 0 ? 0 : sum / system[column][column]
	}
}

apply_link_impulse :: proc(row: [Part]Real, impulse: Real, inertia: [Part]Real, speeds: ^[Part]Real) {
	for value, part in row do speeds[part] += impulse * value / inertia[part]
}

row_speed :: proc(row: [Part]Real, speeds: [Part]Real) -> Real {
	sum: Real
	for value, part in row do sum += value * speeds[part]
	return sum
}

// rad/s a unit impulse along the row changes its speed by
row_resistance :: proc(row: [Part]Real, inertia: [Part]Real) -> Real {
	sum: Real
	for value, part in row do sum += value * value / inertia[part]
	return sum
}

// N m a differential's plates hold, which fade in with its carrier's speed
plate_torque :: proc(plates: Plate_Differential, lock: Real, carrier_speed: Real) -> Real {
	fade := clamp((abs(carrier_speed) - PLATE_LOCK_FROM) / (PLATE_LOCK_FULL - PLATE_LOCK_FROM), 0, 1)
	return plates.max_torque * lock * fade
}

brake_torque :: proc(brake: Brake, pedal: Real, lever: Real) -> Real {
	pressure := brake.foot_pressure * pedal + brake.handbrake_pressure * lever
	return brake.radius * brake.friction * brake.piston_area * pressure
}

// Share of the starter's torque turning the engine, which also drains the battery. The original gave the whole
// battery's torque up to the first speed and dropped the battery above it.
starter_share :: proc(engine_speed: Real, turning: bool, health: Drivetrain_Health) -> Real {
	if !turning || !health.starter || engine_speed >= STARTER_CUT_SPEED do return 0
	fade := clamp((STARTER_CUT_SPEED - engine_speed) / (STARTER_CUT_SPEED - STARTER_FULL_SPEED), 0, 1)
	return health.battery * fade
}

// a full battery drains in 50 s of turning the starter, scaled by the damage setting's wear
drain_battery :: proc(health: ^Drivetrain_Health, starter_share: Real, wear: Real, step: Real) {
	health.battery -= BATTERY_DRAIN * wear * starter_share * step
}
