package tests

import "base:runtime"
import "core:testing"
import "core:thread"
import sim "../../rbr"
import "../../rbr/gravlparty"

// A cast in the world reads the ground triangle it struck, though one with no area before it stays out of the world.
@(test)
a_world_cast_reads_the_surface_of_the_triangle_it_struck :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	ground := [?]sim.Ground_Triangle {
		{corners = {{0, 0, 0}, {1, 1, 0}, {2, 2, 0}}}, // a line: no area
		{corners = {{-200, -200, 0}, {200, -200, 0}, {200, 200, 0}}, maps = {0, 0}},
		{corners = {{-200, -200, 0}, {200, 200, 0}, {-200, 200, 0}}, maps = {1, 1}},
	}
	maps := make([]sim.Surface_Map, 2, context.temp_allocator)
	for &cell in maps[1] do cell = 1
	materials := [2]sim.Material{{kind = .Gravel, response = sim.Bounce{}}, {kind = .Tarmac, response = sim.Bounce{}}}
	level := sim.Level{ground = ground[:], ground_grid = sim.build_ground_grid(ground[:], context.temp_allocator), surface_maps = maps, materials = materials[:]}
	hull := cube_hull(test, {0.5, 0, 2})
	car := sim.Car{body = {inverse_mass = 1.0 / 1000, inverse_inertia = matrix[3, 3]sim.Real{0.001, 0, 0, 0, 0.001, 0, 0, 0, 0.001}}, hull = hull}
	world, started := seat_car(test, level, car, sim.Car_State{body = sim.Body_State{position = {0, 0, 50}, orientation = 1}})
	testing.expect(test, started)
	if !started do return
	defer sim.end_sim(world, context.temp_allocator)
	for check in ([2]struct {
			x, y:    sim.Real,
			surface: u8,
		}{{50, -100, 0}, {-50, 100, 1}}) {
		hit, velocity, found := sim.world_cast(level, world.world, 0, {check.x, check.y, 1}, {check.x, check.y, -1})
		testing.expect(test, found)
		testing.expectf(test, hit.surfaces == {check.surface, check.surface}, "at %v, %v: surfaces %v", check.x, check.y, hit.surfaces)
		testing.expect(test, abs(hit.fraction - 0.5) < 1e-5 && velocity == {})
	}
	_, _, under := sim.world_cast(level, world.world, 0, {50, -100, -1}, {50, -100, 1})
	testing.expect(test, !under) // the ground's back
}

// A door torn off this step goes into the world once, where it hung on the car; the parts still on stay held, and a
// part with no hull is gone.
@(test)
a_torn_off_door_becomes_a_body_of_its_own :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	ground := [?]sim.Ground_Triangle {
		{corners = {{-200, -200, 0}, {200, -200, 0}, {200, 200, 0}}},
		{corners = {{-200, -200, 0}, {200, 200, 0}, {-200, 200, 0}}},
	}
	maps := make([]sim.Surface_Map, 1, context.temp_allocator)
	materials := [1]sim.Material{{kind = .Gravel, response = sim.Bounce{}}}
	level := sim.Level{ground = ground[:], ground_grid = sim.build_ground_grid(ground[:], context.temp_allocator), surface_maps = maps, materials = materials[:]}
	car := sim.Car{body = {inverse_mass = 1.0 / 1000, inverse_inertia = matrix[3, 3]sim.Real{0.001, 0, 0, 0, 0.001, 0, 0, 0, 0.001}}, hull = cube_hull(test, {})}
	car.hinges[.Door_Left] = {axis = {0, 0, 1}, point = {-3, 0, 0}, lever = {0, -0.5, 0}, rest = 1, mass = 20, hull = cube_hull(test, {})}
	state := sim.Car_State{body = {position = {0, 0, 50}, orientation = 1}}
	world, started := seat_car(test, level, car, state)
	testing.expect(test, started)
	if !started do return
	defer sim.end_sim(world, context.temp_allocator)

	entry := seat_of(world, 0)
	entry.state.hinges[.Door_Left].phase = .Torn_Off
	entry.state.hinges[.Bonnet].phase = .Torn_Off
	sim.throw_torn_parts(&world.world, entry)
	door, held := entry.hinge_props[.Door_Left].?
	if !testing.expect(test, held && entry.state.thrown_hinges[.Door_Left]) do return
	testing.expect_value(test, sim.prop_pose(world.world, int(door)).position, [3]sim.Real{-3, -0.5, 50})
	sim.throw_torn_parts(&world.world, entry)
	testing.expect(test, entry.state.thrown_hinges[.Door_Left])
	testing.expect_value(test, entry.hinge_props[.Bonnet], nil)
	testing.expect(test, !entry.state.thrown_hinges[.Bonnet])
}

// A torn off part that has come to rest on the ground sleeps by its rule and moves no more, as in the original, and
// hands its slot back.
@(test)
a_torn_off_part_at_rest_sleeps :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	ground := [?]sim.Ground_Triangle {
		{corners = {{-200, -200, 0}, {200, -200, 0}, {200, 200, 0}}},
		{corners = {{-200, -200, 0}, {200, 200, 0}, {-200, 200, 0}}},
	}
	maps := make([]sim.Surface_Map, 1, context.temp_allocator)
	materials := [1]sim.Material{{kind = .Gravel, response = sim.Bounce{}}}
	level := sim.Level{ground = ground[:], ground_grid = sim.build_ground_grid(ground[:], context.temp_allocator), surface_maps = maps, materials = materials[:]}
	car := sim.Car{body = {inverse_mass = 1.0 / 1000, inverse_inertia = matrix[3, 3]sim.Real{0.001, 0, 0, 0, 0.001, 0, 0, 0, 0.001}}, hull = cube_hull(test, {})}
	car.hinges[.Door_Left] = {axis = {0, 0, 1}, point = {-3, 0, 0}, lever = {0, -0.5, 0}, rest = 1, mass = 20, hull = cube_hull(test, {}), sleep = sim.Sleep_Rule{0.5, 0.5, 6}}
	state := sim.Car_State{body = {position = {0, 0, 3}, orientation = 1}}
	world, started := seat_car(test, level, car, state)
	testing.expect(test, started)
	if !started do return
	defer sim.end_sim(world, context.temp_allocator)
	entry := seat_of(world, 0)
	entry.state.hinges[.Door_Left].phase = .Torn_Off
	sim.throw_torn_parts(&world.world, entry)
	door, held := entry.hinge_props[.Door_Left].?
	if !testing.expect(test, held && entry.state.thrown_hinges[.Door_Left]) do return

	for _ in 0 ..< 1000 do sim.solve_world(&world.world, &world.seats, 1.0 / 128)
	lying := sim.prop_pose(world.world, int(door))
	testing.expectf(test, abs(lying.position.z - 1) < 0.1, "the door lies at %v", lying.position)
	for _ in 0 ..< 200 do sim.solve_world(&world.world, &world.seats, 1.0 / 128)
	testing.expect_value(test, sim.prop_pose(world.world, int(door)), lying)
	for slot in u32(sim.MOST_CARS) ..< sim.WORLD_SLOTS {
		prop: u32
		testing.expect(test, !gravlparty.world_slot_prop(world.world.world, slot, &prop))
	}
}

// A swinging door meets the ground under it, and tears off when the car drops it on the ground hard; its own car's
// hull, around it, is never in its way.
@(test)
a_swinging_door_meets_the_ground_never_its_own_car :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	ground := [?]sim.Ground_Triangle {
		{corners = {{-200, -200, 0}, {200, -200, 0}, {200, 200, 0}}},
		{corners = {{-200, -200, 0}, {200, 200, 0}, {-200, 200, 0}}},
	}
	maps := make([]sim.Surface_Map, 1, context.temp_allocator)
	materials := [1]sim.Material{{kind = .Gravel, response = sim.Bounce{}}}
	level := sim.Level{ground = ground[:], ground_grid = sim.build_ground_grid(ground[:], context.temp_allocator), surface_maps = maps, materials = materials[:]}
	car := sim.Car{body = {inverse_mass = 1.0 / 1000, inverse_inertia = matrix[3, 3]sim.Real{0.0002, 0, 0, 0, 0.0002, 0, 0, 0, 0.0002}}, hull = cube_hull(test, {})}
	car.hinges[.Door_Left] = {axis = {0, 0, 1}, point = {-1, 0, 0}, lever = {0, -0.5, 0}, rest = 1, inertia = 2, mass = 20, hull = cube_hull(test, {})}
	for check in ([3]struct {
			height, fall: sim.Real,
			torn:         bool,
		}{{50, 6, false}, {0.99, 0, false}, {0.99, 6, true}}) {
		state := sim.Car_State{body = {position = {0, 0, check.height}, orientation = 1, velocity = {0, 0, -check.fall}}}
		state.hinges[.Door_Left] = {phase = .Swinging, speed = 1}
		world, started := seat_car(test, level, car, state)
		if !testing.expect(test, started) do return
		sim.touch_hinges(world.world, level, 0, car, &state, 1.0 / 128)
		door := state.hinges[.Door_Left]
		testing.expectf(test, (door.phase == .Torn_Off) == check.torn, "%v: %v", check, door)
		testing.expectf(test, check.torn || door.speed == 1, "%v: the door's swing along the ground changed: %v", check, door)
		sim.end_sim(world, context.temp_allocator)
	}
}

// A wheel's cast that lands on a torn off part reads the level's body material: the part has no surface of its own.
@(test)
a_cast_on_a_torn_off_part_reads_the_body_material :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	ground := [?]sim.Ground_Triangle {
		{corners = {{-200, -200, 0}, {200, -200, 0}, {200, 200, 0}}},
		{corners = {{-200, -200, 0}, {200, 200, 0}, {-200, 200, 0}}},
	}
	maps := make([]sim.Surface_Map, 1, context.temp_allocator)
	materials := [2]sim.Material{{kind = .Gravel, response = sim.Bounce{}}, {kind = .Tarmac, response = sim.Bounce{}}}
	level := sim.Level{ground = ground[:], ground_grid = sim.build_ground_grid(ground[:], context.temp_allocator), surface_maps = maps, materials = materials[:], body_material = 1}
	car := sim.Car{body = {inverse_mass = 1.0 / 1000, inverse_inertia = matrix[3, 3]sim.Real{0.001, 0, 0, 0, 0.001, 0, 0, 0, 0.001}}, hull = cube_hull(test, {})}
	car.hinges[.Door_Left] = {axis = {0, 0, 1}, point = {-3, 0, 0}, lever = {0, -0.5, 0}, rest = 1, mass = 20, hull = cube_hull(test, {})}
	state := sim.Car_State{body = {position = {0, 0, 50}, orientation = 1}}
	world, started := seat_car(test, level, car, state)
	if !testing.expect(test, started) do return
	defer sim.end_sim(world, context.temp_allocator)
	entry := seat_of(world, 0)
	entry.state.hinges[.Door_Left].phase = .Torn_Off
	sim.throw_torn_parts(&world.world, entry)

	hit, _, found := sim.world_cast(level, world.world, 0, {-3, -0.5, 60}, {-3, -0.5, 40})
	testing.expect(test, found)
	testing.expectf(test, hit.surfaces == {1, 1} && hit.point.z > 45, "met %v at %v", hit.surfaces, hit.point)
}

// A level swapped in between steps keeps the seated car and its world: casts meet the new ground, not the old, and
// the car's overlaps, which named the old level's bounds, are cleared.
@(test)
a_replaced_level_keeps_the_seat_and_swaps_the_ground :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	world, seated := seat_car(test, flat_gravel(), made_up_car()^, sim.Car_State{body = {position = {0, 0, 50}, orientation = 1}})
	if !testing.expect(test, seated) do return
	defer sim.end_sim(world, context.temp_allocator)
	seat_of(world, 0).state.bounds_overlapped = {list = {0 = 3}, count = 1}

	raised := [?]sim.Ground_Triangle {
		{corners = {{-200, -200, 10}, {200, -200, 10}, {200, 200, 10}}},
		{corners = {{-200, -200, 10}, {200, 200, 10}, {-200, 200, 10}}},
	}
	level := flat_gravel()
	level.ground = raised[:]
	level.ground_grid = sim.build_ground_grid(raised[:], context.temp_allocator)
	if !testing.expect(test, sim.replace_level(world, level, context.temp_allocator)) do return
	hit, _, found := sim.world_cast(world.level, world.world, 0, {50, 50, 20}, {50, 50, -20})
	testing.expect(test, found && abs(hit.fraction - 0.25) < 1e-5)
	testing.expect(test, world.seats[0] != nil)
	testing.expect_value(test, seat_of(world, 0).state.bounds_overlapped.count, 0)
}

// A level with moving props is refused, as setting the world's props would drop the cars' held parts; the old ground
// stays.
@(test)
a_level_with_props_is_not_swapped_in :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	world, seated := seat_car(test, flat_gravel(), made_up_car()^, sim.Car_State{body = {position = {0, 0, 50}, orientation = 1}})
	if !testing.expect(test, seated) do return
	defer sim.end_sim(world, context.temp_allocator)
	level := flat_gravel()
	props := [1]sim.Level_Prop{}
	level.props = props[:]
	testing.expect(test, !sim.replace_level(world, level, context.temp_allocator))
	hit, _, found := sim.world_cast(world.level, world.world, 0, {50, 50, 20}, {50, 50, -20})
	testing.expect(test, found && abs(hit.fraction - 0.5) < 1e-5)
}

// A level prepared on another thread while the sim stands installs between steps as replace_level would: casts meet
// its ground, and the seat stays.
@(test)
a_level_prepared_on_another_thread_installs :: proc(test: ^testing.T) {
	defer free_all(context.temp_allocator)
	world, seated := seat_car(test, flat_gravel(), made_up_car()^, sim.Car_State{body = {position = {0, 0, 50}, orientation = 1}})
	if !testing.expect(test, seated) do return
	defer sim.end_sim(world, context.temp_allocator)
	Job :: struct {
		level:     sim.Level,
		allocator: runtime.Allocator, // outlives the worker, whose temp allocator goes with it
		prepared:  sim.Prepared_Level,
		ready:     bool,
	}
	raised := [?]sim.Ground_Triangle {
		{corners = {{-200, -200, 10}, {200, -200, 10}, {200, 200, 10}}},
		{corners = {{-200, -200, 10}, {200, 200, 10}, {-200, 200, 10}}},
	}
	job := Job{level = flat_gravel(), allocator = context.temp_allocator}
	job.level.ground = raised[:]
	job.level.ground_grid = sim.build_ground_grid(raised[:], context.temp_allocator)
	worker := thread.create_and_start_with_poly_data(&job, proc(job: ^Job) {
		job.prepared, job.ready = sim.prepare_level(job.level, job.allocator)
	})
	thread.join(worker)
	thread.destroy(worker)
	if !testing.expect(test, job.ready) do return
	if !testing.expect(test, sim.install_level(world, job.prepared, context.temp_allocator)) do return
	hit, _, found := sim.world_cast(world.level, world.world, 0, {50, 50, 20}, {50, 50, -20})
	testing.expect(test, found && abs(hit.fraction - 0.25) < 1e-5)
	testing.expect(test, world.seats[0] != nil)
}
