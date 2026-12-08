package tests

import "core:math"
import sim "../../rbr"

// A car made up for the step's tests, none of a game's values: a 1.25 t four wheel drive hatch with a 1.8 litre four.
// The suspension corners keep a real strut's proportions, so every link meets.

made_up_engine :: proc() -> sim.Engine {
	geometry := sim.Cylinder_Geometry {
		displacement = 0.00045,
		rod_ratio = 0.29,
		compression = 8.5,
		compression_exponent = 1.33,
		expansion_exponent = 1.34,
		burns = {
			.Fast = {heat = 25, ignition = -14 * math.RAD_PER_DEG, duration = 80 * math.RAD_PER_DEG, shape = 0.3},
			.Slow = {heat = 22, ignition = -6 * math.RAD_PER_DEG, duration = 85 * math.RAD_PER_DEG, shape = 1.5},
			.Late = {heat = 22, ignition = -1 * math.RAD_PER_DEG, duration = 115 * math.RAD_PER_DEG, shape = 3},
		},
	}
	engine := sim.Engine {
		geometry = geometry,
		volumetric_efficiency = {0.1, 0.55, 0.7, 0.8, 0.88, 0.93, 0.97, 1, 1, 0.98, 0.96, 0.93, 0.88, 0.75, 0.55, 0.2},
		idle_opening = 0.18,
		throttle_area = 0.0016,
		throttle_flow = 3.5,
		throttle_fill = {0.0001, 0.001, 0.004, 0.02, 0.08, 0.18, 0.32, 0.5, 0.68, 0.85, 0.93, 0.97, 0.99, 0.995, 0.997, 0.999, 1},
		rev_limit = 7500 * RPM,
		inertia = 0.12,
		backward_friction = 18,
		block = {
			mass = 22,
			heat_capacity = 460,
			strength = 400000,
			hot_strength = 60000,
			strong_below = 400,
			weak_above = 600,
			seize_temperature = 680,
			seize_friction = 2,
		},
		cooling = {
			block_to_coolant = 150,
			jacket = 1.5,
			radiator = 6.5,
			radiator_start = 5,
			radiator_full = 5.8,
			radiator_dry = 0.5,
			radiator_standing = 70,
			radiator_per_speed = 30,
			circulation = 2,
			thermostat = 358,
		},
		lubrication = {
			pump = 0.0002,
			sound_branch = 8e6,
			leaking_branch = 5e5,
			capacity = 3.5,
			starved_share = 0.2,
			starved_friction = 25,
		},
	}
	rpm := [16]sim.Real{0, 500, 1000, 1500, 2000, 2500, 3000, 3500, 4000, 4500, 5000, 5500, 6000, 7000, 8000, 9000}
	for value, index in rpm do engine.speed_axis[index] = value * RPM
	engine.work = sim.build_work_table(geometry)
	return engine
}

made_up_turbo_engine :: proc() -> sim.Engine {
	engine := made_up_engine()
	engine.turbo = made_up_turbo()
	return engine
}

// Compressor lines every 1500 rad/s of the shaft, their surge ratio growing with the square of its speed; turbine
// lines open as the shaft spins up.
made_up_turbo :: proc() -> sim.Turbo {
	turbo := sim.Turbo {
		inertia           = 0.001,
		friction          = 0.0005,
		manifold_volume   = 0.025,
		blow_off_start    = 20000,
		blow_off_full     = 40000,
		blow_off_opening  = 0.0001,
		wastegate_opening = 0.00005,
		leak_opening      = 0.005,
	}
	CHOKE_FLOW :: 0.23 // kg/s, where every compressor line ends
	efficiency := [sim.TURBO_POINTS - 1]sim.Real{0.6, 0.68, 0.74, 0.68, 0.5, 0.5}
	for &line, index in turbo.compressor {
		share := sim.Real(index) / sim.Real(len(turbo.compressor) - 1)
		line.speed = sim.Real(index) * 1500
		surge := 1 + 1.9 * share * share
		most_flow := 0.08 + 0.14 * share
		for &point, place in line.points[:sim.TURBO_POINTS - 1] {
			along := sim.Real(place) / sim.Real(sim.TURBO_POINTS - 2)
			point = {ratio = surge * (1 - 0.35 * along * along), flow = most_flow * along, efficiency = index == 0 ? 0.5 : efficiency[place]}
		}
		line.points[sim.TURBO_POINTS - 1] = {ratio = 0, flow = CHOKE_FLOW, efficiency = 0.5}
	}
	turbine_speeds := [3]sim.Real{0, 5000, 15000}
	turbine_ratios := [sim.TURBO_POINTS]sim.Real{0, 0.05, 0.3, 0.85, 1.65, 2.75, 3.6}
	turbine_flows := [sim.TURBO_POINTS]sim.Real{0, 0.035, 0.07, 0.09, 0.105, 0.115, 0.12}
	for &line, index in turbo.turbine {
		line.speed = turbine_speeds[index]
		for &point, place in line.points do point = {ratio = 1 + 0.25 * sim.Real(index) + turbine_ratios[place], flow = turbine_flows[place], efficiency = 0.7}
	}
	limit := [16]sim.Real{240000, 240000, 240000, 240000, 240000, 240000, 240000, 240000, 240000, 235000, 225000, 210000, 195000, 185000, 175000, 170000}
	for index in 0 ..< 16 {
		turbo.boost_speed_axis[index] = sim.Real(index + 1) * 500 * RPM
		turbo.boost_limit[index] = limit[index]
	}
	return turbo
}

// for gravel, dry
MADE_UP_TYRE :: sim.Tyre {
	cornering_stiffness = {5000, 17000, 23000, 28000, 32000, 35000, 40000, 43000},
	traction_stiffness = {1000, 30000, 58000, 85000, 115000, 135000, 140000, 140000},
	cornering_grip = {1, 1, 0.98, 0.95, 0.93, 0.9, 0.86, 0.72},
	traction_grip = {1.04, 1.04, 1.02, 1, 0.97, 0.95, 0.9, 0.8},
	cornering_peak_slip = {0.3, 0.31, 0.32, 0.33, 0.34, 0.36, 0.39, 0.45},
	traction_peak_slip = {0.24, 0.18, 0.16, 0.15, 0.14, 0.13, 0.125, 0.11},
	reference_friction = 1,
	lateral_stiffness = 250000,
	torsional_stiffness = 70000,
	pressure_stiffness = {1, 1, 1, 1},
	rubber_grip = {0.9, 0.96, 0.99, 1, 0.96, 0.9, 0.65, 0.5},
	rubber_wear = {0.5, 0.8, 1, 1.4, 2, 4, 9, 10},
	surface_grip = {.Rough = 1, .Gravel = 1, .Tarmac = 0.75, .Snow = 0.4, .Dirt = 0.85, .Grass = 0.7},
	wet_slope = {.Rough = -0.1, .Gravel = -0.1, .Tarmac = -0.2, .Snow = 0, .Dirt = -0.1, .Grass = -0.1},
	worn_grip = {.Rough = 0.9, .Gravel = 0.9, .Tarmac = 0.9, .Snow = 0.9, .Dirt = 0.9, .Grass = 0.9},
	wetness_design = 0,
	worn_wet_grip = 0.95,
	tread_width = 0.19,
	carcass_radius = 0.3,
	carcass_width = 0.21,
	carcass_thickness = 0.005,
	tread_depth = 0.009,
	tread_coverage = 0.6,
	tread_elasticity = 1.4e6,
	vertical_stiffness = 190000,
	pressure_ratio = 0.7,
	full_deflection = 0.06,
	hub_offset = 0,
	rim_floor = 0.2,
	rolling_radius = 0.31,
	tread_rubber = {mass = 0.025, specific_heat = 1900, coupling = 1},
	carcass = {mass = 1.4, specific_heat = 1900, coupling = 2},
	rim = {mass = 8.5, specific_heat = 900, coupling = 2},
}

// The car in the temp allocator, whole: its hulls are made there too.
made_up_car :: proc() -> ^sim.Car {
	car := new(sim.Car, context.temp_allocator)
	car.body = {inverse_mass = 0.0008, inverse_inertia = matrix[3, 3]sim.Real{0.0007, 0, 0, 0, 0.0022, 0, 0, 0, 0.00065}}
	car.drag_area = 0.9
	car.front_anti_roll = 18000
	car.rear_anti_roll = 25000
	car.steering = {lock = 1.5, rack_ratio = 0.04}
	car.wheels = {
		.Front_Left  = made_up_wheel(FRONT_CORNER, FRONT_SPRINGS, -1),
		.Front_Right = made_up_wheel(FRONT_CORNER, FRONT_SPRINGS, 1),
		.Rear_Left   = made_up_wheel(REAR_CORNER, REAR_SPRINGS, -1),
		.Rear_Right  = made_up_wheel(REAR_CORNER, REAR_SPRINGS, 1),
	}
	car.drivetrain = made_up_drivetrain()
	car.control_unit = made_up_control_unit()
	car.engine = made_up_engine()
	car.hinges = made_up_hinges()
	car.mounts = {
		.Front_Bumper = made_up_mount({0, -1.85, 0}, {0.8, 0.12, 0.15}),
		.Rear_Bumper  = made_up_mount({0, 2, 0.05}, {0.8, 0.12, 0.15}),
		.Wing         = made_up_mount({0, 1.95, 0.75}, {0.6, 0.15, 0.04}),
	}
	// a wedge: a long floor, the bonnet low at the front, the roof set back
	body := [?][3]sim.Real {
		{-0.85, -1.85, -0.15}, {0.85, -1.85, -0.15}, {-0.85, 2, -0.15}, {0.85, 2, -0.15},
		{-0.8, -1.85, 0.35}, {0.8, -1.85, 0.35}, {-0.8, 2, 0.6}, {0.8, 2, 0.6},
		{-0.6, -0.3, 0.95}, {0.6, -0.3, 0.95}, {-0.6, 1.2, 0.95}, {0.6, 1.2, 0.95},
	}
	car.hull = hull_of(body[:])
	return car
}

// The left corners; a right one is the same mirrored across the car.
FRONT_CORNER :: sim.Suspension {
	joint_mount         = {0.4, -1.2, -0.165},
	joint_axis          = {0, -1, 0},
	wishbone_length     = 0.33,
	wishbone_side       = -1,
	top_mount           = {0.56, -1.155, 0.485},
	top_mount_up        = {0, 0, 1},
	top_mount_side      = {-1, 0, 0},
	top_mount_up_give   = 0.05,
	top_mount_side_give = 0.05,
	strut_offset        = -0.09,
	strut_length        = 0.425,
	axle_inclination    = -0.07,
	bent_camber         = 0.3,
	top_mount_load      = {least = 30000, full = 65000},
	rod_load            = {least = 25000, full = 55000},
	bend_load           = {least = 8000, full = 55000},
	hub_point           = {0.075, 0, 0.11},
	rod_mount           = {0, 0.12, 0.04},
	rack_mount          = {0.39, -1.077, -0.135},
	rack_axis           = {1, 0, 0},
	rod_length          = 0.3358,
	rod_side            = -1,
	steered             = true,
	inverse_mass        = 0.045,
}
REAR_CORNER :: sim.Suspension {
	joint_mount         = {0.29, 1.3, -0.16},
	joint_axis          = {0, -1, 0},
	wishbone_length     = 0.45,
	wishbone_side       = -1,
	top_mount           = {0.57, 1.3, 0.525},
	top_mount_up        = {0, 0, 1},
	top_mount_side      = {-1, 0, 0},
	top_mount_up_give   = 0.05,
	top_mount_side_give = 0.05,
	strut_offset        = -0.13,
	strut_length        = 0.425,
	axle_inclination    = -0.03,
	bent_camber         = 0.3,
	top_mount_load      = {least = 30000, full = 65000},
	rod_load            = {least = 25000, full = 55000},
	bend_load           = {least = 8000, full = 55000},
	hub_point           = {0.065, 0, 0.11},
	rod_mount           = {0, 0.14, 0},
	rack_mount          = {0.29, 1.45, -0.16},
	rack_axis           = {1, 0, 0},
	rod_length          = 0.45032,
	rod_side            = -1,
	steered             = false,
	inverse_mass        = 0.045,
}
FRONT_SPRINGS :: sim.Spring_Damper {
	spring_length         = 0.31,
	spring_stiffness      = 45000,
	helper_minimum_length = 0.03,
	helper_length         = 0.07,
	helper_stiffness      = 14000,
	platform_height       = 0.01,
	inner_bump_rubber     = 0.17,
	outer_bump_rubber     = 0.41,
	bump_rubber_stiffness = 280000,
	droop_stiffness       = 550000,
	rubber_damping        = 18000,
	bump_damping          = 5000,
	rebound_damping       = 5500,
	fast_bump             = sim.Fast_Damping{break_speed = 1.5, damping = 7500},
}
REAR_SPRINGS :: sim.Spring_Damper {
	spring_length         = 0.31,
	spring_stiffness      = 40000,
	helper_minimum_length = 0.03,
	helper_length         = 0.07,
	helper_stiffness      = 14000,
	platform_height       = 0.03,
	inner_bump_rubber     = 0.19,
	outer_bump_rubber     = 0.455,
	bump_rubber_stiffness = 280000,
	droop_stiffness       = 550000,
	rubber_damping        = 18000,
	bump_damping          = 4300,
	rebound_damping       = 5000,
	fast_bump             = sim.Fast_Damping{break_speed = 1.5, damping = 6500},
}

// side: -1 the left corner as written, 1 the right, mirrored across the car
@(private = "file")
made_up_wheel :: proc(corner: sim.Suspension, springs: sim.Spring_Damper, side: sim.Real) -> sim.Wheel {
	suspension := corner
	if side > 0 {
		mirror :: proc(point: [3]sim.Real) -> [3]sim.Real {return {-point.x, point.y, point.z}}
		suspension.joint_mount = mirror(corner.joint_mount)
		suspension.joint_axis = mirror(corner.joint_axis)
		suspension.top_mount = mirror(corner.top_mount)
		suspension.top_mount_side = mirror(corner.top_mount_side)
		suspension.rack_mount = mirror(corner.rack_mount)
		suspension.rod_mount = {corner.rod_mount.x, -corner.rod_mount.y, corner.rod_mount.z}
		suspension.wishbone_side = side
		suspension.rod_side = side
	}
	return {suspension = suspension, spring_damper = springs, tyre_pressure = 210000}
}

@(private = "file")
made_up_drivetrain :: proc() -> sim.Drivetrain {
	front := sim.Brake{foot_pressure = 6e6, piston_area = 0.0025, radius = 0.17, friction = 0.4}
	rear := sim.Brake{foot_pressure = 5e6, handbrake_pressure = 1.4e7, piston_area = 0.0025, radius = 0.17, friction = 0.4}
	return {
		driven = {.Front = true, .Rear = true},
		reverse = -3,
		forward = {3.2, 2.2, 1.65, 1.3, 1.07, 0.9},
		forward_gears = 6,
		final_ratio = 4.5,
		input_inertia = 0.08,
		output_inertia = 0.01,
		carrier_inertia = 0.05,
		side_gear_inertia = 0.01,
		wheel_inertia = 1.1,
		clutch = 800,
		gear_torque_least = -7000,
		gear_torque_most = 9000,
		shift_out = 0.01,
		shift_in = 0.04,
		differentials = {
			.Centre = sim.Plate_Differential{max_torque = 600},
			.Front = sim.Plate_Differential{max_torque = 300},
			.Rear = sim.Plate_Differential{max_torque = 500},
		},
		brakes = {.Front_Left = front, .Front_Right = front, .Rear_Left = rear, .Rear_Right = rear},
		starter = 75,
	}
}

@(private = "file")
made_up_control_unit :: proc() -> sim.Control_Unit {
	up := sim.Real(6800) * RPM
	SPEEDS :: [sim.PEDAL_POINTS]sim.Real{0, 5, 10, 15, 20, 25, 30, 35, 40, 45, 50}
	RAMP :: [sim.PEDAL_POINTS]sim.Real{0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1}
	return {
		shift_points = {
			{up = up},
			{up = up, down = 3000 * RPM},
			{up = up, down = 3200 * RPM},
			{up = up, down = 3400 * RPM},
			{up = up, down = 3500 * RPM},
			{down = 3700 * RPM},
		},
		up_hold = 0.6,
		down_hold = 0.25,
		clutch_closing = 4,
		handbrake_release = 0.5,
		left_foot_threshold = 0.25,
		locks = {
			.Centre = {throttle = RAMP, brake = RAMP, speeds = SPEEDS, factors = {0, 0, 0.1, 0.2, 0.3, 0.45, 0.7, 1, 1, 1, 1}},
			.Front = {throttle = RAMP, brake = RAMP, speeds = SPEEDS, factors = {0, 0, 0, 0, 0, 0.1, 0.2, 0.3, 0.5, 0.7, 1}},
			.Rear = {throttle = RAMP, brake = RAMP, speeds = SPEEDS, factors = {1, 1, 1, 1, 0.9, 0.8, 0.65, 0.5, 0.4, 0.3, 0.2}},
		},
		left_foot_centre = {throttle = RAMP, brake = {0, 0, 0, 0.2, 0.4, 0.6, 0.8, 1, 1, 1, 1}, speeds = SPEEDS, factors = {0, 0, 0.1, 0.2, 0.3, 0.45, 0.7, 1, 1, 1, 1}},
	}
}

@(private = "file")
made_up_hinges :: proc() -> (hinges: [sim.Hinged_Part]sim.Hinge) {
	door_sleep := sim.Sleep_Rule{delay = 0.5, speed = 0.5, angular_speed = 6}
	slow_sleep := sim.Sleep_Rule{delay = 2, speed = 0.5, angular_speed = 1}
	door := sim.Hinge {
		axis        = {0, 0, 1},
		point       = {0.85, -0.75, 0.25},
		lever       = {0, 0.5, 0},
		rest        = 1,
		face_normal = {1, 0, 0},
		face_area   = 0.9,
		least       = -2,
		most        = 0.01,
		start       = 0.01,
		restitution = 0.05,
		inertia     = 4.5,
		mass        = 18,
		stop        = sim.Hinge_Stop{centre = -0.8, half_width = 0.75, stiffness = 4500, damping = 90, give = 0.05},
		hull        = box_hull({0.05, 0.5, 0.35}),
		sleep       = door_sleep,
	}
	hinges[.Door_Left] = door
	hinges[.Door_Right] = door
	hinges[.Door_Right].axis = {0, 0, -1}
	hinges[.Door_Right].point = {-0.85, -0.75, 0.25}
	hinges[.Door_Right].face_normal = {-1, 0, 0}
	hinges[.Bonnet] = {
		axis        = {1, 0, 0},
		point       = {0, -0.75, 0.5},
		lever       = {0, -0.45, 0},
		rest        = 1,
		face_normal = {0, -0.6, 0.8},
		face_area   = 1.8,
		least       = -1.5,
		most        = 0,
		start       = 0,
		restitution = 0.05,
		inertia     = 1.2,
		mass        = 6,
		stop        = sim.Hinge_Stop{centre = -1, half_width = 1, stiffness = 2000, damping = 20, give = 0.07},
		hull        = box_hull({0.6, 0.45, 0.03}),
		sleep       = slow_sleep,
	}
	// no face for the air
	hinges[.Exhaust] = {
		axis        = {1, 0, 0},
		point       = {0.3, 1.5, -0.1},
		lever       = {0, 0.3, 0},
		rest        = 1,
		least       = -0.8,
		most        = 0.2,
		start       = 0.1,
		restitution = 0.05,
		inertia     = 0.5,
		mass        = 4,
		stop        = sim.Hinge_Stop{centre = 0.05, half_width = 0.03, stiffness = 8000, damping = 150, give = 0.5},
		starts_free = true,
		break_chain = true,
		hull        = box_hull({0.04, 0.3, 0.04}),
		sleep       = slow_sleep,
	}
	return
}

@(private = "file")
made_up_mount :: proc(point, half_sizes: [3]sim.Real) -> sim.Mount {
	return {point = point, mass = 5, hull = box_hull(half_sizes), sleep = sim.Sleep_Rule{delay = 0.5, speed = 0.5, angular_speed = 6}}
}

// A box centred on its origin.
box_hull :: proc(half_sizes: [3]sim.Real) -> sim.Hull {
	corners: [8][3]sim.Real
	for &corner, index in corners {
		corner = half_sizes
		if index & 1 != 0 do corner.x = -corner.x
		if index & 2 != 0 do corner.y = -corner.y
		if index & 4 != 0 do corner.z = -corner.z
	}
	return hull_of(corners[:])
}

@(private = "file")
hull_of :: proc(corners: [][3]sim.Real) -> sim.Hull {
	hull, problem := sim.convex_hull(corners, context.temp_allocator)
	assert(problem == "", problem)
	return hull
}
