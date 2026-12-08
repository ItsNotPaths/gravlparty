package sim

import "core:math/linalg"

// (hole car :tags (physics vehicle) :sev unchecked :needs (rigid-body wheel drivetrain loose-parts car-dataset)) the car body, read; ported: steering, recovery and placement, air drag, gyroscopic torque; air drag and the bars checked against the original; the brake walls' push and their zones' drag were dropped, the walls being bounds the host decides on; the order its units run in is car-step's; ledger: ledger/car.txt

// (hole force-feedback :tags (physics vehicle) :sev unchecked :needs (car wheel)) no steering wheel force feedback: the steered wheels' steering axis moments, summed and smoothed by speed for the device; output only, the physics never reads it; ledger: ledger/car.txt

Steering :: struct {
	lock:       Real, // rad the steering wheel turns at full input
	rack_ratio: Real, // m of rack travel per rad of steering wheel; signed, as the car's rack geometry needs
}

Steering_State :: struct {
	turn:      Real, // -1 .. 1, the steering wheel's share of full lock
	rack:      Real, // m from centre
	rack_rate: Real, // m/s
}

// share of full lock per s the steering wheel follows the driver at, so a full sweep takes 0.1 s
// (hole car-tunables :tags (physics vehicle) :sev tune :needs (car-dataset)) move to the car's data
STEERING_RATE :: 20

update_steering :: proc(steering: Steering, state: ^Steering_State, wanted: Real, step: Real) {
	limit := STEERING_RATE * step
	state.turn += clamp(wanted - state.turn, -limit, limit)
	rack := state.turn * steering.lock * steering.rack_ratio
	state.rack_rate = (rack - state.rack) / step
	state.rack = rack
}

// rad, for the steering wheel on screen
steering_wheel_angle :: proc(steering: Steering, state: Steering_State) -> Real {
	return state.turn * steering.lock
}

// The original left out the air's density, so its drag is that of air at 1 kg/m3; the cars were tuned on it.
// (hole world-tunables :tags (physics world) :sev tune) move to the stage's weather
AIR_DENSITY :: 1.0 // kg/m3

// (hole car-tunables :tags (physics vehicle) :sev tune :needs (car-dataset)) move to the car's data
DRAG_CENTRE_HEIGHT :: 0.05 // m above the centre of mass, along the car's up axis
SPIN_DRAG_FROM :: 5.0 // rad/s
SPIN_DRAG :: 5.0 // N m per (rad/s)^2 of spin past SPIN_DRAG_FROM

// Air drag on the car and on its spin, world frame. No wind, lift or downforce.
air_drag :: proc(drag_area: Real, state: Body_State) -> (force, torque: [3]Real) {
	speed := linalg.length(state.velocity)
	force = -state.velocity * (0.5 * AIR_DENSITY * drag_area * speed)
	centre := linalg.quaternion_mul_vector3(state.orientation, [3]Real{0, 0, DRAG_CENTRE_HEIGHT})
	torque = linalg.cross(centre, force)
	spin := linalg.length(state.angular_velocity)
	if spin > SPIN_DRAG_FROM {
		over := spin - SPIN_DRAG_FROM
		torque -= state.angular_velocity * (SPIN_DRAG * over * over / spin)
	}
	return
}
