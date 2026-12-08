package sim

import "core:math"
import "../libm"

// (hole surface :tags (physics base) :sev unchecked :needs (math)) the material record, bumps and the ground a tyre sees; ported, not yet checked against the original. Level load maps surface codes to materials: an unknown code is a load error or an explicit stand-in, never a silent fallback; ledger: ledger/surface.txt

// One surface type, as the level's surface codes name them.
Material :: struct {
	kind:                  Surface_Kind,
	ground_offset:         Real, // m, the hard ground above the polygon; below it when negative
	static_friction:       Real, // hard ground
	kinetic_friction:      Real,
	soil_static_friction:  Real, // on the soil's top
	soil_kinetic_friction: Real,
	sink_factor:           Real, // m of sink per Pa of pressure
	soil_density:          Real, // kg/m3
	soil_thickness:        Real, // m of soft soil over the hard ground
	bumps:                 Maybe(Bumps),
	water:                 Real, // 0 dry to 1
	rolling_resistance:    Real,
	impact_friction_slow:  Real, // what a hit body meets: slow values for gentle contact, fast from 20 m/s of
	impact_friction_fast:  Real, // closing speed, blended between
	response:              Material_Response,
}

Material_Response :: union #no_nil {
	Bounce,
	Give,
}

// a solid surface: hits bounce off it
Bounce :: struct {
	restitution_slow: Real,
	restitution_fast: Real,
}

// A hit's bounce off a solid surface at closing speed (m/s): slow to fast by 20 m/s.
bounce_at :: proc(bounce: Bounce, closing: Real) -> Real {
	return math.lerp(bounce.restitution_slow, bounce.restitution_fast, clamp(closing / 20, 0, 1))
}

// a surface the car passes through, such as brush: a soft spring holds it back, it never bounces it. The
// original kept these two values in the restitution fields and told the cases apart by a flag.
Give :: struct {
	stiffness:   Real, // N/m
	force_limit: Real, // N
}

// The ground is not only its polygons: each surface lays a fixed field of sine bumps over the world, a few
// millimetres on tarmac up to 2 cm on grass. The original called the wavelength BumpFrequency and took 0 for
// no bumps.
Bumps :: struct {
	amplitude:  Real, // m
	wavelength: Real, // m
}

// the bumps' height at a horizontal position; fixed in the world, so every machine sees the same ground
bump_height :: proc(bumps: Bumps, position: [2]Real) -> Real {
	wave := 2 * math.PI / bumps.wavelength
	return bumps.amplitude * (libm.sin(wave * position.y) + libm.sin(wave * position.x))
}

// what a surface is, for the tyre's per-kind grip, wetness and wear numbers
Surface_Kind :: enum u8 {
	Rough,
	Gravel,
	Tarmac,
	Snow,
	Dirt,
	Grass,
}

// What the ground under a tyre gives it, once the wheel has blended the two surfaces it touches.
Ground :: struct {
	static_friction:       Real, // hard ground
	kinetic_friction:      Real,
	soil_static_friction:  Real, // on the soil's top
	soil_kinetic_friction: Real,
	sink_factor:           Real, // m of sink per Pa of pressure; next to none on hard ground
	soil_thickness:        Real, // m of soft soil over the hard ground
	soil_density:          Real, // kg/m3
	water:                 Real, // 0 dry to 1
	rolling_resistance:    Real,
}
