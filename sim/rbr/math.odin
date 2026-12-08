package sim

import "core:math/linalg"
import "../libm"

// (hole step-real-switch :tags (physics base) :needs (world-real-switch) :sev missing-system) Real is f32 alone and nothing names it: the step's reals are written f32 (about 765 places), and no #config define picks f64; snapshot packing, the binding's ABI types and drive-hash's pinned hashes follow the width
Real :: f32 // the step's real type

// (hole math :tags (physics base) :sev unchecked) curve lookup and gas, ported; the curve, gas volume and gas temperature checked against the original, the rest not yet; ledger: ledger/math.txt

// A piecewise linear curve over a fixed axis, flat past both ends. The axis rises strictly.
sample_curve :: proc(axis: [$Count]f32, values: [Count]f32, position: f32) -> f32 where Count >= 2 {
	if position <= axis[0] do return values[0]
	for index in 1 ..< Count {
		if position < axis[index] {
			fraction := (position - axis[index - 1]) / (axis[index] - axis[index - 1])
			return (1 - fraction) * values[index - 1] + fraction * values[index]
		}
	}
	return values[Count - 1]
}

AIR_GAS_CONSTANT :: 287 // J/(kg K)

// Air in a fixed volume, as an ideal gas: pressure * volume = mass * gas_constant * temperature.
Gas :: struct {
	mass:        f32, // kg
	temperature: f32, // K
	pressure:    f32, // Pa
	volume:      f32, // m3
}

// Air's index caps a vent's flow and fills the cylinders, as in the original.
ADIABATIC_INDEX :: 1.4
// The original's, not air's 1.4: a held gas squeezes and expands with it, and the turbo maps were tuned against it.
// So a vent does not settle exactly at the outside pressure.
SQUEEZE_INDEX :: 1.5

// what an emptied gas keeps, so pressure and temperature stay defined
GAS_TRACE :: 1e-5

gas_pressure :: proc(gas: Gas, gas_constant: f32) -> f32 {
	return gas.mass / gas.volume * gas.temperature * gas_constant
}

gas_temperature :: proc(gas: Gas, gas_constant: f32) -> f32 {
	return gas.volume * gas.pressure / (gas.mass * gas_constant)
}

gas_volume :: proc(gas: Gas, gas_constant: f32) -> f32 {
	return gas.temperature / gas.pressure * gas.mass * gas_constant
}

// heat at a fixed volume: the temperature rises, then the pressure follows
heat_gas :: proc(gas: ^Gas, heat: f32, heat_capacity: f32, gas_constant: f32) {
	gas.temperature += heat / heat_capacity
	gas.pressure = gas_pressure(gas^, gas_constant)
}

// takes mass out with no heat exchanged; the rest expands to fill the volume
remove_gas :: proc(gas: ^Gas, mass: f32, gas_constant: f32) {
	if mass >= gas.mass {
		gas^ = {mass = GAS_TRACE, temperature = GAS_TRACE, pressure = GAS_TRACE, volume = gas.volume}
		return
	}
	left := gas.mass - mass
	gas.pressure *= libm.pow(left / gas.mass, SQUEEZE_INDEX)
	gas.mass = left
	gas.temperature = gas_temperature(gas^, gas_constant)
}

// lets up to mass out toward a lower outside pressure, never so much that the gas left inside drops below it.
// Returns the mass that left.
vent_gas :: proc(gas: ^Gas, mass: f32, outside_pressure: f32, gas_constant: f32) -> f32 {
	if outside_pressure >= gas.pressure do return 0
	most := gas.mass * (1 - libm.pow(outside_pressure / gas.pressure, 1 / ADIABATIC_INDEX))
	moved := min(mass, most)
	remove_gas(gas, moved, gas_constant)
	return moved
}

// pours another gas in: the two mix at their mass weighted temperature, then squeeze into this volume with no heat
// exchanged
merge_gas :: proc(gas: ^Gas, other: Gas, gas_constant: f32) {
	total := gas.mass + other.mass
	mixed := (other.temperature * other.mass + gas.temperature * gas.mass) / total
	both_volumes := gas.volume + other.volume
	squeeze := libm.pow(both_volumes / gas.volume, SQUEEZE_INDEX)
	gas.pressure = squeeze * total * gas_constant * mixed / both_volumes
	gas.mass = total
	gas.temperature = gas_temperature(gas^, gas_constant)
}

// The next number in 0 to 1 from a seed kept in the sim's state, the same on every machine. The original used
// its own LCG with a modulus of 100001; this is the common Numerical Recipes one, read from its top 24 bits.
next_random :: proc(seed: ^u32) -> f32 {
	seed^ = seed^ * 1664525 + 1013904223
	return f32(seed^ >> 8) / (1 << 24)
}

// linalg.quaternion_angle_axis with libm's sin and cos, the same on every machine
quaternion_about_axis :: proc(angle: f32, axis: [3]f32) -> quaternion128 {
	half := angle * 0.5
	along := linalg.normalize(axis) * libm.sin(half)
	return quaternion(w = libm.cos(half), x = along.x, y = along.y, z = along.z)
}
