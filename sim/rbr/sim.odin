// The car sim: no files, no game values. The host hands it a car and a level as plain data.
package sim

// (hole car-dataset :tags (physics base) :sev unchecked) the car's values, which rbr-import writes and the loader reads; the fields follow the step. Engines are their own data files that a car names, held by value. The files carry comments where an imported value keeps an original oddity (the MG ZR's front diff never unlocked, so it imports as locked; it only slipped with one front wheel held by its brake). Control unit: shift points in rpm become rad/s, a 0 point becomes none. The damage table, the engine's values (all but its volumetric efficiency, turbo or not, and rev limit) and the tyres' heat masses are the same for every car and live only in the exe: the importer finds them in the player's exe by pattern. Tyres are their own file of seven types (tarmac, gravel dry, intermediate, wet; snow); the stage's pick goes on all four wheels. The hull and other body points import in the car frame, centred on the centre of gravity, shifted once; the original shifted the shared shape in place on each car's first step; ledger: ledger/dataset.txt
// One car, as its data files give it.
Car :: struct {
	body:            Body,
	drag_area:       Real, // m2, drag coefficient times frontal area
	front_anti_roll: Real, // N/m, the front bar's stiffness
	rear_anti_roll:  Real,
	steering:        Steering,
	wheels:          [Corner]Wheel,
	drivetrain:      Drivetrain,
	control_unit:    Control_Unit,
	engine:          Engine, // its own file, which the car names
	damage:          Damage_Table,
	hinges:          [Hinged_Part]Hinge,
	mounts:          [Mounted_Part]Mount,
	hull:            Hull, // the body's, in the car frame
}

Controls :: struct {
	steering:  Real, // -1 left .. 1 right
	throttle:  Real, // 0 .. 1
	brake:     Real,
	handbrake: Real,
	clutch:    Real,
	gear:      Gear_Change,
}

// The stage as plain data the host keeps.
Level :: struct {
	ground:        []Ground_Triangle, // the stage's own first, then the fixed props'
	stage_ground:  int, // how many of ground are the stage's own
	ground_grid:   Box_Grid, // build_ground_grid of ground
	surface_maps:  []Surface_Map,
	materials:     []Material, // by the surface maps' cells
	body_material: u8, // into materials: what a body with no surface of its own, as a torn part, is to a wheel or a touch
	route_spline:  []Route_Point, // the road's centre line
	lines:         Stage_Lines,
	prop_shapes:   []Prop_Shape,
	prop_bodies:   []Prop_Body,
	props:         []Level_Prop, // the ones that move; fixed props are part of the ground
	triggers:      []Trigger,
	trigger_grid:  Box_Grid, // of trigger_box
	bounds:        []Bounds_Quad,
	bounds_grid:   Box_Grid, // of bounds_box
}

MOST_CARS :: 8 // seats; seat n is the world's slot n

// One car in the sim: what it is, the tyres it drives on, how it stands now and what its last step worked out.
Car_Seat :: struct {
	car:         Car,
	tyre:        Tyre, // the stage's pick, on all four wheels
	assists:     Assists,
	state:       Car_State,
	report:      Car_Report, // the last step's
	hinge_props: [Hinged_Part]Maybe(u32), // the world's prop each part with a hull is, held until it tears off
	mount_props: [Mounted_Part]Maybe(u32),
}

Sim :: struct {
	level: Level,
	world: World_Link, // start_sim's: what the cars meet
	seats: [MOST_CARS]Maybe(Car_Seat), // none: an empty seat
	ticks: u64, // fixed steps taken
}

// What the host hears from the sim; it decides what follows.
Trigger_Entered :: struct {
	seat:    int,
	trigger: int, // into Level.triggers, one the car's box began to overlap
}
Bounds_Entered :: struct {
	seat: int,
	quad: int, // into Level.bounds
}
Event :: union {
	Trigger_Entered,
	Bounds_Entered,
}

MOST_EVENTS :: 2 * MOST_OVERLAPS * MOST_CARS
Events :: struct {
	list:  [MOST_EVENTS]Event,
	count: int,
}

report :: proc(events: ^Events, event: Event) {
	if events.count == MOST_EVENTS do return
	events.list[events.count] = event
	events.count += 1
}

STEP_TIME :: 0.007 // s, RBR's MaxTimeStep, about 143 steps a second

// What the host asks of the car beside its controls; its rules decide when.
Respawn :: struct {}
Order :: union {
	Respawn,
}

// One fixed step's input from the host.
Tick_Input :: struct {
	controls: Controls,
	order:    Order, // nil: none
}

// (hole car-step :tags (physics world) :sev unchecked :needs (car-dataset car collision damage stage)) the car steps in the order read from the original (step_car), the wheels' forces reaching the body in the same step (the original was one step late), the world's solve in place of the original's collision pass, the respawn's wait every step; each step leaves a Car_Report beside the state (report.odin), the original's dashboard values and the rest; steering feedback joins it with force-feedback; ledger: ledger/step.txt
// One fixed step: each seat's order, every car up to the world's solve, the one solve of the cars, the ground and the
// props, then every car on from it; the seats in order each side. An empty seat's input is not read.
step :: proc(sim: ^Sim, inputs: [MOST_CARS]Tick_Input) -> (events: Events) {
	for &held, seat in sim.seats {
		entry, joined := &held.?
		if !joined do continue
		switch _ in inputs[seat].order {
		case Respawn:
			request_respawn(&entry.state.recovery)
		}
		step_car_to_solve(sim.level, sim.world, seat, entry, inputs[seat].controls, STEP_TIME, &events)
	}
	solve_world(&sim.world, &sim.seats, STEP_TIME)
	hits := read_world_hits(sim.world)
	for &held, seat in sim.seats {
		entry, joined := &held.?
		if !joined do continue
		step_car_from_solve(sim.level, &sim.world, seat, entry, &hits, STEP_TIME, &events)
	}
	sim.ticks += 1
	return
}
