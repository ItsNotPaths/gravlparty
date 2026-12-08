package sim

// (hole damage :tags (physics vehicle) :sev unchecked :needs (car)) settings, the zone table and its effects on the engine, clutch, gears, brakes, starter and corners, ported; latches, hinges and mounts of the loose parts, ported; a wheel's drive coming off breaks its half shaft in the drivetrain; a hit's zones come from the car's own hull, by a ray from the centre out 10 m through the hit point; the hit report, the zone table and the part rules checked against the original by what breaks, the amounts not (the random generators differ); dents, window cracks and broken lamps are rbr-native's host's, from the zone hits each step lists (departure: they draw their own scatter, so the mechanical entries see other draws than the original's one sequence); ledger: ledger/damage.txt

// The game's damage setting. Off is no damage at all; the original still dented the body then.
Damage_Mode :: enum {
	Off,
	Light,
	Medium,
	Full,
}

Damage_Setting :: struct {
	hit_scale:          Real, // of every hit's impulse
	mechanical:         bool, // hits reach the engine, clutch, starter and cooling
	radiator_hole_most: Real,
	gears_least:        Real, // the gears' health wears no lower
	engine_fire:        bool, // a hard enough hit kills the electrics
	cylinders_break:    bool, // for the engine's health
	corner_sensitivity: Real, // to the corner's own loads
	damper_sensitivity: Real, // to the damper's own loads
	drivetrain_wear:    Real,
}

DAMAGE_SETTINGS := [Damage_Mode]Damage_Setting {
	.Off = {},
	.Light = {hit_scale = 0.2, corner_sensitivity = 0.5, damper_sensitivity = 0.5, drivetrain_wear = 0.2},
	.Medium = {
		hit_scale = 0.7,
		mechanical = true,
		radiator_hole_most = 0.6,
		gears_least = 0.4,
		corner_sensitivity = 0.8,
		damper_sensitivity = 0.95,
		drivetrain_wear = 0.6,
	},
	.Full = {
		hit_scale = 1,
		mechanical = true,
		radiator_hole_most = 0.9,
		engine_fire = true,
		cylinders_break = true,
		corner_sensitivity = 1,
		damper_sensitivity = 1,
		drivetrain_wear = 1,
	},
}

Damage_Effect :: enum u8 {
	Radiator_Hole, // grows with the hit past the threshold
	Intake_Leak, // grows
	Oil_Line_Leak, // grows
	Oil_Pump, // wears
	Coolant_Circuit, // broken outright
	Starter,
	Brakes,
	Clutch, // slips at CLUTCH_DAMAGED of its grip
	Gears, // hold less torque before they jump out, wears
	Gearbox, // breaks: no more shifting
	Half_Shaft, // the corner's wheel rolls free of the drivetrain
	Corner_Side, // the corner's top mount pushed sideways, grows
	Latch, // a hinged part comes unlatched and swings
	Hard_Latch, // the same, only to mechanical damage (the bonnet's)
	Hinge, // a swinging part is torn off
	Mount, // a fixed part comes loose, or off from twice the threshold; a loose one comes off
}

Damage_Target :: union {
	Corner,
	Hinged_Part,
	Mounted_Part,
}

Damage_Entry :: struct {
	effect:    Damage_Effect,
	threshold: Real, // N s of hit
	gain:      Real, // per N s past the threshold, for the effects that grow or wear
	target:    Damage_Target,
}

Damage_Link :: struct {
	zone:   u8,
	weight: Real,
}

// A zone of the body, as the car's hull numbers it. A hit names two: the part it struck and the body around it. How
// the body looks after a hit (dents, cracks, lamps) is the host's, from the step's zone hits.
Damage_Zone :: struct {
	entries:     [4]Damage_Entry, // set off when the zone is the part struck
	entry_count: int,
	reaches:     [4]Damage_Link, // zones whose entries a hit on this body zone also sets off, weighted
	reach_count: int,
	fire_share:  Real, // of the hit that counts toward an engine fire
}

// Every byte a hull can name; the shipped cars use the first 64.
Damage_Table :: [256]Damage_Zone

// The run's setting and draws.
Damage_State :: struct {
	mode:           Damage_Mode, // the game's setting, fixed for the run
	electrics_dead: bool, // a fire killed them: no lamp lights
	seed:           u32,
}

// An undamaged car; the original's reset started its draws at 1.
rest_damage :: proc(mode: Damage_Mode) -> Damage_State {
	return {mode = mode, seed = 1}
}

Damage_Targets :: struct {
	engine:     ^Engine_Health,
	drivetrain: ^Drivetrain_Health,
	corners:    ^[Corner]Corner_Damage,
	hinges:     ^[Hinged_Part]Hinge_State,
	mounts:     ^[Mounted_Part]Mount_State,
}

HIT_SCATTER :: 0.1 // each entry takes the hit up to this share stronger or weaker
ENGINE_FIRE_IMPULSE :: 11000.0 // N s
CLUTCH_DAMAGED :: 0.3

// One hit on the body, with the impulse of the collision, N s.
report_hit :: proc(
	table: Damage_Table,
	state: ^Damage_State,
	targets: Damage_Targets,
	part_zone, body_zone: u8,
	impulse: Real,
) {
	if state.mode == .Off do return
	setting := DAMAGE_SETTINGS[state.mode]
	strength := setting.hit_scale * impulse
	if counts_as_zone(part_zone) do set_off(table[part_zone], setting, state, targets, strength)
	zone := table[body_zone]
	for link in zone.reaches[:zone.reach_count] do set_off(table[link.zone], setting, state, targets, link.weight * strength)
	if setting.engine_fire && zone.fire_share * strength > ENGINE_FIRE_IMPULSE {
		for &cylinder in targets.engine.cylinders do cylinder.spark = false
		targets.drivetrain.starter = false
		state.electrics_dead = true
	}
}

// Zone 0 is a hit the hull named no zone for; the original kept 63 zones above it and let any other number pass
// without a dent or a part set off.
DAMAGE_ZONES :: 64

counts_as_zone :: proc(zone: u8) -> bool {
	return zone > 0 && zone < DAMAGE_ZONES
}

set_off :: proc(zone: Damage_Zone, setting: Damage_Setting, state: ^Damage_State, targets: Damage_Targets, strength: Real) {
	entries := zone.entries
	for entry in entries[:zone.entry_count] {
		hit := strength * (1 - HIT_SCATTER + 2 * HIT_SCATTER * next_random(&state.seed))
		apply_damage(entry, setting, state, targets, hit)
	}
}

apply_damage :: proc(entry: Damage_Entry, setting: Damage_Setting, state: ^Damage_State, targets: Damage_Targets, hit: Real) {
	engine, drivetrain := targets.engine, targets.drivetrain
	// latches and mounts see the hit before the setting scaled it
	reached := hit / setting.hit_scale if entry.effect == .Latch || entry.effect == .Hard_Latch || entry.effect == .Mount else hit
	if reached <= entry.threshold do return
	grown := (hit - entry.threshold) * entry.gain
	switch entry.effect {
	case .Radiator_Hole:
		if setting.mechanical do engine.radiator_hole = min(engine.radiator_hole + grown, setting.radiator_hole_most)
	case .Intake_Leak:
		engine.intake_leak = min(engine.intake_leak + grown, 1)
	case .Oil_Line_Leak:
		if setting.mechanical do engine.oil_line_leak = min(engine.oil_line_leak + grown, 1)
	case .Oil_Pump:
		if setting.mechanical do engine.oil_pump = max(engine.oil_pump - grown, 0)
	case .Coolant_Circuit:
		if setting.mechanical do engine.coolant_flows = false
	case .Starter:
		if setting.mechanical do drivetrain.starter = false
	case .Brakes:
		drivetrain.brakes = false
	case .Clutch:
		if setting.mechanical do drivetrain.clutch = min(drivetrain.clutch, CLUTCH_DAMAGED)
	case .Gears:
		// at 0 every gear jumps out at once and the car cannot drive
		if setting.mechanical do drivetrain.gears = clamp(drivetrain.gears - grown, setting.gears_least, 1)
	case .Gearbox:
		if setting.mechanical do drivetrain.gearbox = false
	case .Half_Shaft:
		corner, named := entry.target.(Corner)
		if !named do return
		drivetrain.broken_half_shafts += {corner}
	case .Corner_Side:
		corner, named := entry.target.(Corner)
		if !named do return
		side := &targets.corners[corner].top_mount_side
		side^ = min(side^ + grown, 1)
	case .Latch, .Hard_Latch:
		part, named := entry.target.(Hinged_Part)
		if !named || (entry.effect == .Hard_Latch && !setting.mechanical) do return
		hinge := &targets.hinges[part]
		if hinge.phase == .Latched do hinge.phase = .Swinging
	case .Hinge:
		part, named := entry.target.(Hinged_Part)
		if !named do return
		hinge := &targets.hinges[part]
		if hinge.phase == .Swinging do hinge.phase = .Torn_Off
	case .Mount:
		part, named := entry.target.(Mounted_Part)
		if !named do return
		mount := &targets.mounts[part]
		switch mount.phase {
		case .Fixed:
			mount.phase = .Gone if reached > 2 * entry.threshold else .Loose
		case .Loose:
			mount.phase = .Gone
		case .Gone:
		}
	}
}

// An impulse on the body at a world point; contacts that only touched do nothing.
hit :: proc(car: Car, state: ^Car_State, point: [3]Real, impulse: Real, zone_hits: ^Zone_Hit_List) {
	if impulse <= 0 do return
	damage_car(car, state, unplace(pose_of(state.body), point), impulse, zone_hits)
}

// A hit on the car at a point in the car frame damages it at the zones of the hull there, and is listed by them.
damage_car :: proc(car: Car, state: ^Car_State, point: [3]Real, impulse: Real, zone_hits: ^Zone_Hit_List) {
	part_zone, body_zone := hull_zones_at(car.hull, point)
	list_zone_hit(zone_hits, {part_zone, body_zone, impulse})
	targets := Damage_Targets{&state.engine_health, &state.drivetrain_health, &state.corners, &state.hinges, &state.mounts}
	report_hit(car.damage, &state.damage, targets, part_zone, body_zone, impulse)
}
