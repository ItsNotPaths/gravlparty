package sim

import "core:math/linalg"
import "../libm"

// What one fixed step worked out beyond the car's state, which the host reads beside it (Sim.car_state). SI units;
// car frame unless a field says world.
Car_Report :: struct {
	given:          Controls, // as the host sent them
	ground_speed:   Real, // m/s, the body's over the ground
	wheel_speed:    Real, // m/s at the gearbox: the wheels' mean spin times the rolling radius, wheelspin and all
	local_velocity: [3]Real, // m/s
	drift_angle:    Real, // rad from the car's heading to its travel over the ground, toward its left positive; near pi reversing
	engine_running: bool, // the smoothed engine speed above ENGINE_RUNNING
	boost:          Maybe(Real), // Pa over the air outside; none without a turbo
	driven:         Maybe(Drive_Report), // none while the car waits frozen for its respawn
}

// What the car's own step worked out.
Drive_Report :: struct {
	held:          Controls, // after the start hold and the recovery
	commands:      Control_Commands, // the control unit's: its throttle, the cylinders it fires, the drivetrain's
	engine_torque: Real, // N m on the crank
	starter:       Real, // share of the starter's torque turning the engine
	blow_off:      Maybe(Real), // kg/s the turbo's blow-off valve vents after the step; none without a turbo
	wheels:        [Corner]Wheel_Report,
	air_force:     [3]Real, // N, world
	air_torque:    [3]Real, // N m, world
	soft_push:     [3]Real, // N, world
	soft_torque:   [3]Real, // N m, world
	hits:          Hit_List,
	zone_hits:     Zone_Hit_List,
}

Wheel_Report :: struct {
	pose:         Wheel_Pose,
	contact:      Maybe(Wheel_Contact), // none when the search found no ground or prop
	drive_torque: Real, // N m the drivetrain spun it up with
	anti_roll:    Real, // N from its bar along the strut
	output:       Wheel_Output,
}

// the original's dashboard counted the engine running above this
ENGINE_RUNNING :: 40 // rad/s

Struck_Level :: struct {} // the ground or a fixed prop
Struck_Body :: struct {
	slot: u32, // the world's, of a moving body: a prop, a torn part
}
Struck_Prop :: struct {
	prop: u32, // into Level.props, one asleep
}
Struck_Part :: struct {
	prop: u32, // the world's, of a part torn off a car, asleep: a Car_Seat's hinge_props or mount_props
}
Struck :: union #no_nil {
	Struck_Level,
	Struck_Body,
	Struck_Prop,
	Struck_Part,
}

// One world hit on the car's hull, world frame.
Car_Hit :: struct {
	struck:  Struck,
	impulse: Real, // N s
	speed:   Real, // m/s closing
	point:   [3]Real,
	normal:  [3]Real,
}

MOST_LISTED_HITS :: 32
Hit_List :: struct {
	list:   [MOST_LISTED_HITS]Car_Hit,
	count:  int,
	missed: int, // hits past the list; they damaged the car all the same
}

list_hit :: proc(hits: ^Hit_List, hit: Car_Hit) {
	if hits.count == MOST_LISTED_HITS {
		hits.missed += 1
		return
	}
	hits.list[hits.count] = hit
	hits.count += 1
}

// A hit as damage took it: the zones of the hull it struck, and its impulse before the damage setting. The host's seen
// damage (dents, cracks, lamps) folds these.
Zone_Hit :: struct {
	part_zone: u8,
	body_zone: u8,
	impulse:   Real, // N s
}

MOST_ZONE_HITS :: 3 * MOST_WORLD_HITS // every hit a step's world reads back: on the level, on props, between bodies
Zone_Hit_List :: struct {
	list:  [MOST_ZONE_HITS]Zone_Hit,
	count: int,
}

// A step never lists more than it reads back; a host calling damage_car past it is refused the rest.
list_zone_hit :: proc(hits: ^Zone_Hit_List, hit: Zone_Hit) {
	if hits.count == MOST_ZONE_HITS do return
	hits.list[hits.count] = hit
	hits.count += 1
}

// m/s at the gearbox
wheel_road_speed :: proc(tyre: Tyre, drivetrain: Drivetrain, state: Drivetrain_State) -> Real {
	return gearbox_speed(drivetrain, state) * tyre.rolling_radius
}

// The readings any step leaves, frozen or driven.
read_car :: proc(drivetrain: Drivetrain, tyre: Tyre, state: Car_State, report: ^Car_Report) {
	body := state.body
	report.ground_speed = linalg.length(body.velocity)
	report.wheel_speed = wheel_road_speed(tyre, drivetrain, state.drivetrain)
	report.local_velocity = linalg.quaternion_mul_vector3(conj(body.orientation), body.velocity)
	// the car's front is -y
	report.drift_angle = libm.atan2(report.local_velocity.x, -report.local_velocity.y)
	report.engine_running = state.engine.smoothed_speed > ENGINE_RUNNING
	if turbo, turbocharged := state.engine.turbo.?; turbocharged do report.boost = turbo.intake.pressure - ATMOSPHERE
}
