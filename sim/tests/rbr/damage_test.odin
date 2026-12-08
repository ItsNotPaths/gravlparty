package tests

import "core:testing"
import sim "../../rbr"

Damaged :: struct {
	engine:     sim.Engine_Health,
	drivetrain: sim.Drivetrain_Health,
	corners:    [sim.Corner]sim.Corner_Damage,
	hinges:     [sim.Hinged_Part]sim.Hinge_State,
	mounts:     [sim.Mounted_Part]sim.Mount_State,
}

sound_car :: proc() -> Damaged {
	return {engine = HEALTHY, drivetrain = SOUND_DRIVETRAIN}
}

targets_of :: proc(damaged: ^Damaged) -> sim.Damage_Targets {
	return {
		engine = &damaged.engine,
		drivetrain = &damaged.drivetrain,
		corners = &damaged.corners,
		hinges = &damaged.hinges,
		mounts = &damaged.mounts,
	}
}

// zone 6: the radiator and the brakes; zone 7: the starter; zone 8: the gears; zone 1: the body around it, reaching zone 6 at 0.5 and denting 2 and 3 a little
damage_table :: proc() -> ^sim.Damage_Table {
	table := new(sim.Damage_Table)
	table[6] = {
		entries = {0 = {effect = .Radiator_Hole, threshold = 2000, gain = 0.0002}, 1 = {effect = .Brakes, threshold = 3000}},
		entry_count = 2,
	}
	table[7] = {entries = {0 = {effect = .Starter, threshold = 100}}, entry_count = 1}
	table[8] = {entries = {0 = {effect = .Gears, threshold = 1000, gain = 0.0001}}, entry_count = 1}
	table[1] = {reaches = {0 = {zone = 6, weight = 0.5}}, reach_count = 1, fire_share = 1}
	return table
}

// One hit on a fresh damage state at a setting.
hit_at_setting :: proc(table: ^sim.Damage_Table, mode: sim.Damage_Mode, damaged: ^Damaged, part_zone, body_zone: u8, impulse: sim.Real) -> sim.Damage_State {
	state := sim.rest_damage(mode)
	sim.report_hit(table^, &state, targets_of(damaged), part_zone, body_zone, impulse)
	return state
}

@(test)
damage_off_does_nothing :: proc(test: ^testing.T) {
	table := damage_table()
	defer free(table)
	car := sound_car()
	hit_at_setting(table, .Off, &car, 6, 1, 50000)
	testing.expect_value(test, car, sound_car())
}

// a hit the hull named no zone for, or past the original's 63, sets none of its own parts off
@(test)
hit_outside_the_zones_does_nothing :: proc(test: ^testing.T) {
	table := damage_table()
	defer free(table)
	table[0] = table[1]
	table[0].entries = table[6].entries
	table[0].entry_count = table[6].entry_count
	table[0].reach_count = 0
	table[64] = table[0]
	for zone in ([?]u8{0, 64}) {
		car := sound_car()
		hit_at_setting(table, .Full, &car, zone, zone, 50000)
		testing.expect_value(test, car.drivetrain.brakes, true)
	}
}

@(test)
hit_past_the_threshold_sets_off_the_part :: proc(test: ^testing.T) {
	table := damage_table()
	defer free(table)
	car := sound_car()
	hit_at_setting(table, .Full, &car, 6, 0, 1500)
	testing.expect_value(test, car, sound_car())

	hit_at_setting(table, .Full, &car, 6, 0, 2500)
	testing.expect(test, car.engine.radiator_hole > 0 && car.engine.radiator_hole < 0.2)
	testing.expect(test, car.drivetrain.brakes)
	hit_at_setting(table, .Full, &car, 6, 0, 4000)
	testing.expect(test, !car.drivetrain.brakes)
}

@(test)
light_damage_spares_the_mechanicals :: proc(test: ^testing.T) {
	table := damage_table()
	defer free(table)
	car := sound_car()
	hit_at_setting(table, .Light, &car, 6, 0, 50000)
	hit_at_setting(table, .Light, &car, 7, 0, 50000)
	testing.expect_value(test, car.engine.radiator_hole, 0)
	testing.expect(test, car.drivetrain.starter)
	testing.expect(test, !car.drivetrain.brakes)
}

@(test)
radiator_hole_has_a_most_per_setting :: proc(test: ^testing.T) {
	table := damage_table()
	defer free(table)
	medium, full := sound_car(), sound_car()
	hit_at_setting(table, .Medium, &medium, 6, 0, 50000)
	hit_at_setting(table, .Full, &full, 6, 0, 50000)
	testing.expect_value(test, medium.engine.radiator_hole, 0.6)
	testing.expect_value(test, full.engine.radiator_hole, 0.9)
}

@(test)
body_zone_reaches_other_parts :: proc(test: ^testing.T) {
	table := damage_table()
	defer free(table)
	car := sound_car()
	// half of 4900 reaches zone 6: past its radiator threshold, short of its brakes
	hit_at_setting(table, .Full, &car, 0, 1, 4900)
	testing.expect(test, car.engine.radiator_hole > 0)
	testing.expect(test, car.drivetrain.brakes)
}

@(test)
hard_hit_sets_the_engine_on_fire :: proc(test: ^testing.T) {
	table := damage_table()
	defer free(table)
	medium, full := sound_car(), sound_car()
	hit_at_setting(table, .Medium, &medium, 0, 1, 20000)
	hit_at_setting(table, .Full, &full, 0, 1, 20000)
	testing.expect(test, medium.engine.cylinders[0].spark && medium.drivetrain.starter)
	for cylinder in full.engine.cylinders do testing.expect(test, !cylinder.spark)
	testing.expect(test, !full.drivetrain.starter)
}

@(test)
gears_wear_down_to_a_least_per_setting :: proc(test: ^testing.T) {
	table := damage_table()
	defer free(table)
	medium, full := sound_car(), sound_car()
	hit_at_setting(table, .Medium, &medium, 8, 0, 50000)
	hit_at_setting(table, .Full, &full, 8, 0, 50000)
	testing.expect_value(test, medium.drivetrain.gears, 0.4)
	testing.expect_value(test, full.drivetrain.gears, 0)
}

// A hit on cells no part is painted in still runs the fire check, with zone 0's share.
@(test)
unpainted_hit_can_still_set_the_engine_on_fire :: proc(test: ^testing.T) {
	table := damage_table()
	defer free(table)
	table[0].fire_share = 0.5
	glancing, hard := sound_car(), sound_car()
	hit_at_setting(table, .Full, &glancing, 0, 0, 20000)
	hit_at_setting(table, .Full, &hard, 0, 0, 23000)
	testing.expect(test, glancing.engine.cylinders[0].spark)
	for cylinder in hard.engine.cylinders do testing.expect(test, !cylinder.spark)
}

@(test)
engine_fire_kills_the_electrics :: proc(test: ^testing.T) {
	table := damage_table()
	defer free(table)
	car := sound_car()
	testing.expect(test, !hit_at_setting(table, .Full, &car, 0, 1, 10000).electrics_dead)
	testing.expect(test, hit_at_setting(table, .Full, &car, 0, 1, 12000).electrics_dead)
}

// a hit on a wheel's zone breaks that wheel's half shaft, under light damage too
@(test)
half_shaft_breaks_on_its_corner :: proc(test: ^testing.T) {
	table := damage_table()
	defer free(table)
	table[9] = {entries = {0 = {effect = .Half_Shaft, target = sim.Corner.Rear_Left, threshold = 2000}}, entry_count = 1}
	car := sound_car()
	hit_at_setting(table, .Full, &car, 9, 0, 1500)
	testing.expect_value(test, car.drivetrain.broken_half_shafts, bit_set[sim.Corner]{})
	hit_at_setting(table, .Light, &car, 9, 0, 50000)
	testing.expect_value(test, car.drivetrain.broken_half_shafts, bit_set[sim.Corner]{.Rear_Left})
}
