package sim

// What wears an engine: heat in the block and its coolant, the oil reaching each cylinder, and cylinders that
// crack when the charge pressure is more than a hot block can hold.

Engine_Block :: struct {
	mass:              Real, // kg
	heat_capacity:     Real, // J/(kg K)
	strength:          Real, // Pa of peak cylinder pressure it holds while cool
	hot_strength:      Real, // Pa it holds when hot
	strong_below:      Real, // K
	weak_above:        Real, // K
	seize_temperature: Real, // K above which it binds
	seize_friction:    Real, // N m per K over it
}

Cooling :: struct {
	block_to_coolant:   Real, // W/K
	jacket:             Real, // kg of coolant the engine holds
	radiator:           Real, // kg the radiator holds at most
	radiator_start:     Real, // kg in the radiator at the start
	radiator_full:      Real, // kg from which the radiator cools fully
	radiator_dry:       Real, // kg below which it no longer cools
	radiator_standing:  Real, // W/K with no air through it
	radiator_per_speed: Real, // W/K per m/s of air
	circulation:        Real, // kg/s the pump moves once the thermostat opens
	thermostat:         Real, // K
}

Lubrication :: struct {
	pump:             Real, // oil flow per rad/s of the crank
	sound_branch:     Real, // flow resistance of a whole branch to a cylinder or the turbo
	leaking_branch:   Real, // of a fully broken one
	capacity:         Real, // pump flow seconds of oil in a full sump
	starved_share:    Real, // a cylinder getting less than this share of the pump's flow starves
	starved_friction: Real, // N m from a fully starved cylinder
}

Coolant :: struct {
	mass:        Real, // kg
	temperature: Real, // K
}

Oil_Flow :: struct {
	pump:      Real,
	cylinders: [CYLINDERS]Real,
}

WATER_HEAT_CAPACITY :: 4180.0 // J/(kg K)
WATER_LATENT_HEAT :: 2.5e6 // J/kg
COOLANT_BOILING :: 413.0 // K, under the cap's pressure
// a tank this light no longer takes part
COOLANT_TRACE :: 0.001 // kg
// share of what flows back to the radiator lost out of a fully holed one
HOLE_LOSS :: 0.1

// fuel burned per kg of air, and the heat of it that goes into the block
FUEL_PER_AIR :: 0.1
BLOCK_HEAT_PER_FUEL :: 2215000.0 // J/kg

// the share of a cylinder's charge pressure that peaks on a fast burn, and on none
FAST_PEAK_SHARE :: 0.6
BASE_PEAK_SHARE :: 0.4
// a cylinder this damaged counts as broken
CYLINDER_BROKEN :: 0.7
// above this speed an engine keeps itself running whatever its state
SELF_RUNNING_SPEED :: 40.0 // rad/s
// below these an engine cannot start or idle
LEAST_OIL :: 0.1
LEAST_PUMP :: 0.1

REST_BLOCK_TEMPERATURE :: 423.0 // K, a warm engine at the start line
REST_COOLANT_TEMPERATURE :: 373.0 // K

rest_engine_health :: proc(engine: Engine, state: ^Engine_State) {
	state.block_temperature = REST_BLOCK_TEMPERATURE
	state.jacket = {engine.cooling.jacket, REST_COOLANT_TEMPERATURE}
	state.radiator = {engine.cooling.radiator_start, REST_COOLANT_TEMPERATURE}
	state.oil = 1
}

// Oil from a pump the crank drives, shared over the branches to each cylinder and the turbo by their resistance.
// A leaking branch, a worn pump and a leaking line drain the sump.
pump_oil :: proc(lubrication: Lubrication, state: ^Engine_State, health: Engine_Health, turbocharged: bool, step: Real) -> Oil_Flow {
	// the crank turns the pump whatever reaches the cylinders: dry or turning backwards, every cylinder starves
	flow := Oil_Flow{pump = lubrication.pump * abs(state.smoothed_speed)}
	if state.oil <= 0 || state.smoothed_speed <= 0 do return flow
	delivered := health.oil_pump * flow.pump

	conductance: Real
	for cylinder in health.cylinders do conductance += 1 / oil_branch(lubrication, cylinder.oil_leak)
	if turbocharged do conductance += 1 / oil_branch(lubrication, health.turbo_oil_leak)
	pressure := delivered / conductance

	lost := flow.pump - (1 - health.oil_line_leak) * delivered
	for cylinder, index in health.cylinders {
		flow.cylinders[index] = pressure / oil_branch(lubrication, cylinder.oil_leak)
		lost += flow.cylinders[index] * cylinder.oil_leak
	}
	if turbocharged do lost += pressure / oil_branch(lubrication, health.turbo_oil_leak) * health.turbo_oil_leak
	if lost > 0 do state.oil = max(state.oil - lost * step / lubrication.capacity, 0)
	return flow
}

oil_branch :: proc(lubrication: Lubrication, leak: Real) -> Real {
	return lubrication.sound_branch + (lubrication.leaking_branch - lubrication.sound_branch) * leak
}

// N m against the crank's turning: starved cylinders, a seizing block, and turning backwards. A pump at a stand
// starves nothing, as in the original.
engine_friction :: proc(engine: Engine, state: Engine_State, flow: Oil_Flow) -> Real {
	friction: Real
	if flow.pump > 0 {
		lubrication := engine.lubrication
		for share in flow.cylinders {
			friction += lubrication.starved_friction * (1 - clamp(share / flow.pump / lubrication.starved_share, 0, 1))
		}
	}
	friction += engine.block.seize_friction * max(state.block_temperature - engine.block.seize_temperature, 0)
	if state.speed < 0 do friction += engine.backward_friction * -state.speed
	return friction
}

// Heat from the burns and the friction goes into the block, from the block to the jacket's coolant, and once the
// thermostat opens the pump trades it with the radiator, which the air cools. Coolant past boiling steams off.
cool_engine :: proc(cooling: Cooling, block: Engine_Block, state: ^Engine_State, health: Engine_Health, heat: Real, airflow: Real, step: Real) {
	to_jacket: Real
	if state.jacket.mass > COOLANT_TRACE {
		to_jacket = (state.block_temperature - state.jacket.temperature) * cooling.block_to_coolant * step
		state.jacket.temperature += to_jacket / (WATER_HEAT_CAPACITY * state.jacket.mass)
	}
	state.block_temperature += (heat - to_jacket) / (block.mass * block.heat_capacity)

	if state.radiator.mass > COOLANT_TRACE {
		filled := clamp((state.radiator.mass - cooling.radiator_dry) / (cooling.radiator_full - cooling.radiator_dry), 0, 1)
		conductance := (cooling.radiator_standing + cooling.radiator_per_speed * max(airflow, 0)) * filled
		to_air := (state.radiator.temperature - AMBIENT_AIR_TEMPERATURE) * conductance * step
		state.radiator.temperature -= to_air / (WATER_HEAT_CAPACITY * state.radiator.mass)
	}

	if health.coolant_flows && state.jacket.temperature > cooling.thermostat {
		circulate(cooling, state, health.radiator_hole, step)
	}
	boil(&state.radiator)
	boil(&state.jacket)
}

// The pump moves coolant from the radiator into the jacket and the jacket's overflow back. A holed radiator loses
// some of what comes back, while it is filled above a level that falls as the hole grows.
circulate :: proc(cooling: Cooling, state: ^Engine_State, hole: Real, step: Real) {
	from_radiator := Coolant{min(cooling.circulation * step, state.radiator.mass), state.radiator.temperature}
	from_jacket := Coolant{0, state.jacket.temperature}
	from_jacket.mass = clamp(from_radiator.mass - (cooling.jacket - state.jacket.mass), 0, from_radiator.mass)
	state.radiator.mass -= from_radiator.mass
	state.jacket.mass -= from_jacket.mass

	leaking_above := cooling.radiator_dry + (cooling.radiator_full - cooling.radiator_dry) * (1 - hole)
	if hole > 0 && state.radiator.mass > leaking_above do from_jacket.mass *= 1 - HOLE_LOSS * clamp(hole, 0, 1)

	pour(&state.jacket, from_radiator)
	pour(&state.radiator, from_jacket)
	state.jacket.mass = min(state.jacket.mass, cooling.jacket)
	state.radiator.mass = min(state.radiator.mass, cooling.radiator)
}

pour :: proc(into: ^Coolant, poured: Coolant) {
	total := into.mass + poured.mass
	if total > 0 do into.temperature = (into.mass * into.temperature + poured.mass * poured.temperature) / total
	into.mass = total
}

boil :: proc(coolant: ^Coolant) {
	if coolant.temperature <= COOLANT_BOILING do return
	steam := (coolant.temperature - COOLANT_BOILING) * WATER_HEAT_CAPACITY * coolant.mass / WATER_LATENT_HEAT
	coolant.mass = max(coolant.mass - steam, 0)
	coolant.temperature = COOLANT_BOILING
}

// A peak pressure over what the block holds at its temperature may crack the cylinder; one already cracked
// cracks again far more easily.
crack_cylinder :: proc(block: Engine_Block, cylinder: ^Cylinder, block_temperature: Real, random: ^u32) {
	fast: Real
	if weights, fired := cylinder.burn.?; fired do fast = weights[.Fast]
	peak := (FAST_PEAK_SHARE * fast + BASE_PEAK_SHARE) * cylinder.charge
	cool := clamp((block.weak_above - block_temperature) / (block.weak_above - block.strong_below), 0, 1)
	strength := block.hot_strength + (block.strength - block.hot_strength) * cool
	weakened := min(10 * cylinder.damage, 1)
	chance := clamp((peak - strength) / ((100 * (1 - weakened) + 3) * strength), 0, 1)
	roll := next_random(random)
	if roll < chance * chance && cylinder.damage < 1 do cylinder.damage = min(cylinder.damage + roll + 0.01, 1)
}

// Below a fast idle an engine starts and keeps running only with oil, a pump, and two whole cylinders.
engine_can_run :: proc(state: Engine_State, health: Engine_Health) -> bool {
	if state.smoothed_speed > SELF_RUNNING_SPEED do return true
	if health.oil_pump < LEAST_PUMP || state.oil < LEAST_OIL do return false
	broken := 0
	for cylinder in state.cylinders do if cylinder.damage > CYLINDER_BROKEN do broken += 1
	return broken < 3
}
