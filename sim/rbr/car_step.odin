package sim

import "core:math"
import "core:math/linalg"

// Everything about one car that changes as it drives.
Car_State :: struct {
	body:              Body_State,
	steering:          Steering_State,
	wheels:            [Corner]Wheel_State,
	corners:           [Corner]Corner_Damage,
	drags:             [Corner]Wheel_Drag, // each tyre's hold on its spin last step, which the drivetrain solves with
	drivetrain:        Drivetrain_State,
	drivetrain_health: Drivetrain_Health,
	control:           Control_Unit_State,
	engine:            Engine_State,
	engine_health:     Engine_Health,
	damage:            Damage_State,
	hinges:            [Hinged_Part]Hinge_State,
	mounts:            [Mounted_Part]Mount_State,
	thrown_hinges:     [Hinged_Part]bool, // torn off and released into the world, as its seat's hinge_props
	thrown_mounts:     [Mounted_Part]bool,
	dirt:              Real, // 0 to DIRT_MOST, how muddy the paint looks; it only grows
	recovery:          Recovery_State,
	progress:          Real, // along the route spline, as nearest_progress counts it
	triggers_overlapped: Overlaps, // at the last step
	bounds_overlapped: Overlaps,
	ground_distance:   f64, // m the body has moved over the ground, respawns not counted; never reset
	wheel_distance:    f64, // m the wheels have rolled at the gearbox, wheelspin and all; never reset
}

// the tyre's air as the original started it, before the setup's pressure
TYRE_AIR_TEMPERATURE :: 333.15 // K
TYRE_AIR_VOLUME :: 0.0015708 // m3
TYRE_START_TEMPERATURE :: 293.15 // K, tread, carcass and rim
IDLE_SPEED :: 900 * math.PI / 30 // rad/s, the engine at the start
// m the wheel's ground search reaches out from the hub along the strut, as the original's sweeps did
// (hole car-tunables :tags (physics vehicle) :sev tune :needs (car-dataset)) the original's search, read not ported: it swept from both tyre edges and the centre, and blended them
GROUND_SEARCH_REACH :: 1.0

// The soil the tyres throw up dirties the car, by step as the original added it, to a most. The original kept one
// amount for every car in the world, replays and ghosts adding to it; ours is each car's own.
DIRT_PER_SOIL :: 0.01 // per m2/s of thrown soil from one tyre, each step
DIRT_MOST :: 0.9

// A sound car standing at a place, engine idling, in the start hold, under the game's damage setting.
rest_car :: proc(car: Car, damage_mode: Damage_Mode, position: [3]Real, orientation: Quaternion) -> (state: Car_State) {
	state.body = {position = position, orientation = orientation}
	for &wheel, corner in state.wheels {
		tyre := &wheel.tyre
		tyre.air = {temperature = TYRE_AIR_TEMPERATURE, volume = TYRE_AIR_VOLUME, pressure = car.wheels[corner].tyre_pressure}
		tyre.air.mass = tyre.air.pressure * tyre.air.volume / (AIR_GAS_CONSTANT * tyre.air.temperature)
		for &temperature in tyre.tread_temperature do temperature = TYRE_START_TEMPERATURE
		tyre.carcass_temperature, tyre.rim_temperature = TYRE_START_TEMPERATURE, TYRE_START_TEMPERATURE
	}
	state.drivetrain = rest_drivetrain(IDLE_SPEED)
	state.drivetrain_health = {clutch = 1, brakes = true, starter = true, battery = 1, gears = 1, gearbox = true}
	for &gear in state.drivetrain_health.gear_wear do gear = 1
	state.engine = rest_engine(car.engine, 0, 1)
	state.engine_health = {
		cylinders       = {{spark = true}, {spark = true}, {spark = true}, {spark = true}},
		oil_pump        = 1,
		coolant_flows   = true,
		cylinders_break = DAMAGE_SETTINGS[damage_mode].cylinders_break,
	}
	state.damage = rest_damage(damage_mode)
	for &hinge, part in state.hinges do hinge = rest_hinge(car.hinges[part])
	rest_engine_health(car.engine, &state.engine)
	state.recovery = rest_recovery()
	return
}

// One step of a car in the order read from the original, split round the world's one solve. Up to the solve: the
// controls through the start hold, the steering and the control unit; the engine; the drivetrain against the tyres'
// hold of the last step; each wheel on the ground; then the air, the soft triggers and the body's new velocity. The
// wheels' forces reach the body in the same step. A car waiting frozen for its respawn does not move.
step_car_to_solve :: proc(level: Level, link: World_Link, seat: int, entry: ^Car_Seat, controls: Controls, step: Real, events: ^Events) {
	car, tyre, state, car_report := &entry.car, &entry.tyre, &entry.state, &entry.report
	car_report^ = {given = controls}
	// the respawn's wait runs every step
	if placement, placed := update_respawn(&state.recovery, step).?; placed && len(level.route_spline) >= 2 {
		road := road_under(level, route_position(level.route_spline, state.progress))
		position, orientation := place_car(level.route_spline, state.progress, road, placement.tilted)
		state.body = {position = position, orientation = orientation}
	}
	if _, frozen := state.recovery.phase.(Respawning); frozen do return
	held := held_controls(state.recovery, controls)
	car_report.driven = Drive_Report{held = held}
	drive, _ := &car_report.driven.?
	update_steering(car.steering, &state.steering, held.steering, step)
	body := &state.body
	to_world := body.orientation
	to_car := conj(to_world)
	forward := linalg.quaternion_mul_vector3(to_world, [3]Real{0, -1, 0})
	road_speed := linalg.dot(body.velocity, forward)

	pedals := Pedals{held.throttle, held.brake, held.handbrake, held.clutch}
	commands := update_control_unit(car.control_unit, entry.assists, car.engine, car.drivetrain, state.drivetrain, &state.control, pedals, held.gear, road_speed, step)
	engine_controls := Engine_Controls{pedal = commands.throttle, ignition = true, fire = commands.fire}
	engine_torque := turn_engine(car.engine, &state.engine, engine_controls, state.engine_health, state.drivetrain.speeds[.Engine], abs(road_speed), step)
	starter := starter_share(state.drivetrain.speeds[.Engine], commands.drivetrain.starter, state.drivetrain_health)
	drive.commands, drive.engine_torque, drive.starter = commands, engine_torque, starter
	if turbo, turbocharged := car.engine.turbo.?; turbocharged do drive.blow_off = blow_off_flow(turbo, state.engine.turbo.?)
	spin_up, lock := step_drivetrain(car.drivetrain, car.engine.inertia, &state.drivetrain, commands.drivetrain, state.drivetrain_health, state.drags, engine_torque, step)
	wear := DAMAGE_SETTINGS[state.damage.mode].drivetrain_wear
	drain_battery(&state.drivetrain_health, starter, wear, step)
	if jolt, jolted := lock.?; jolted do wear_gear(&state.drivetrain_health, &state.drivetrain.wear_seed, jolt, wear)

	bars: [Corner]Real
	front := anti_roll_forces(car.front_anti_roll, {bar_travel_of(car^, state, .Front_Left), bar_travel_of(car^, state, .Front_Right)})
	rear := anti_roll_forces(car.rear_anti_roll, {bar_travel_of(car^, state, .Rear_Left), bar_travel_of(car^, state, .Rear_Right)})
	bars = {.Front_Left = front[0], .Front_Right = front[1], .Rear_Left = rear[0], .Rear_Right = rear[1]}

	force := [3]Real{0, 0, -GRAVITY / car.body.inverse_mass}
	torque: [3]Real
	for &wheel_state, corner in state.wheels {
		wheel := car.wheels[corner]
		pose := wheel_pose(wheel.suspension, state.corners[corner], wheel.spring_damper.platform_height, tyre.hub_offset, wheel_state.travel, state.steering.rack, wheel_state.angle)
		// the drivetrain counts every wheel's spin as rolling forward; a wheel spins about its own axle, which
		// points out of the car on either side, so the two sides turn opposite ways for the same roll
		sense := math.sign(pose.axle.x)
		input := Wheel_Input {
			spin               = sense * state.drivetrain.speeds[WHEEL_PARTS[corner]],
			drive_torque       = sense * spin_up[corner],
			car_spin           = linalg.quaternion_mul_vector3(to_car, body.angular_velocity),
			rack_rate          = state.steering.rack_rate,
			anti_roll          = bars[corner],
			damage_sensitivity = DAMAGE_SETTINGS[state.damage.mode].damper_sensitivity,
		}
		contact := wheel_contact(level, link, u32(seat), tyre^, body^, pose, wheel_state)
		output := update_wheel(wheel, tyre^, &wheel_state, pose, contact, input, step)
		drive.wheels[corner] = {pose, contact, input.drive_torque, input.anti_roll, output}
		load_corner(&state.corners[corner], wheel.suspension, pose, output, DAMAGE_SETTINGS[state.damage.mode].corner_sensitivity)
		force += linalg.quaternion_mul_vector3(to_world, output.force)
		torque += linalg.quaternion_mul_vector3(to_world, output.moment)
		state.drags[corner] = {sense * output.spin_torque, output.hold_torque}
		state.dirt = min(state.dirt + DIRT_PER_SOIL * output.thrown_soil, DIRT_MOST)
	}

	drive.air_force, drive.air_torque = air_drag(car.drag_area, body^)
	drive.soft_push, drive.soft_torque = touch_triggers(level, seat, car.hull, state, events)
	force += drive.air_force + drive.soft_push
	torque += drive.air_torque + drive.soft_torque + gyroscopic_torque(car.body, body^)
	linear, angular := accelerations(car.body, body^, force, torque)
	accelerate(body, linear, angular, step)
	hold_still(body)
}

// From the world's solve on: the solved motion, the hits' damage, the move; the loose parts; then the stage's bounds.
step_car_from_solve :: proc(level: Level, link: ^World_Link, seat: int, entry: ^Car_Seat, hits: ^World_Hits, step: Real, events: ^Events) {
	car, tyre, state, car_report := &entry.car, &entry.tyre, &entry.state, &entry.report
	drive, driven := &car_report.driven.?
	if !driven {
		read_car(car.drivetrain, tyre^, state^, car_report)
		return
	}
	take_solved(link^, u32(seat), &state.body)
	damage_from_world(level, hits, u32(seat), car^, state, &drive.hits, &drive.zone_hits)
	body := &state.body
	move(body, step)
	state.ground_distance += f64(linalg.length(body.velocity) * step)
	state.wheel_distance += f64(abs(wheel_road_speed(tyre^, car.drivetrain, state.drivetrain)) * step)
	measure_accelerations(body, step)
	for &hinge, part in state.hinges do step_hinge(car.hinges[part], &hinge, body^, step)
	for &mount, part in state.mounts do step_mount(car.mounts[part], &mount, body^, step)
	touch_hinges(link^, level, u32(seat), car^, state, step)
	throw_torn_parts(link, entry)
	update_recovery_timers(&state.recovery, wheels_touching(drive^), step)
	if len(level.route_spline) >= 2 do state.progress = nearest_progress(level.route_spline, body.position, state.progress)
	touch_bounds(level, seat, car.hull, state, events)
	read_car(car.drivetrain, tyre^, state^, car_report)
}

@(private = "file")
wheels_touching :: proc(drive: Drive_Report) -> (touching: int) {
	for wheel in drive.wheels do if wheel.output.tyre != nil do touching += 1
	return
}

@(private = "file")
bar_travel_of :: proc(car: Car, state: ^Car_State, corner: Corner) -> Real {
	return bar_travel(car.wheels[corner].suspension, state.wheels[corner], state.corners[corner])
}

// The ground or prop under a wheel, the nearer: from the hub out along the strut, against the front of the faces, so
// a hub already under the ground finds none; car frame.
@(private = "file")
wheel_contact :: proc(level: Level, link: World_Link, slot: u32, tyre: Tyre, body: Body_State, pose: Wheel_Pose, wheel: Wheel_State) -> Maybe(Wheel_Contact) {
	hub := body.position + linalg.quaternion_mul_vector3(body.orientation, pose.hub)
	reach := hub + linalg.quaternion_mul_vector3(body.orientation, pose.strut_axis) * GROUND_SEARCH_REACH
	hit, ground_velocity, found := world_cast(level, link, slot, hub, reach)
	if !found do return nil
	surface_a, surface_b := level.materials[hit.surfaces[0]], level.materials[hit.surfaces[1]]
	point := hit.point
	_, soil := soil_height(surface_a, surface_b, hit.blend, point.xy)
	to_car := conj(body.orientation)
	wear := wheel.tyre.wear[tread_zone(wheel.angle)]
	return Wheel_Contact {
		normal = linalg.quaternion_mul_vector3(to_car, hit.normal),
		velocity = linalg.quaternion_mul_vector3(to_car, point_velocity(body, point) - ground_velocity),
		hub_height = max(hit.fraction * GROUND_SEARCH_REACH - soil, tyre.rim_floor), // along the search, as the original
		ground = blend_ground(tyre, wear, surface_a, surface_b, hit.blend),
		surface = hit.surfaces[0],
	}
}
