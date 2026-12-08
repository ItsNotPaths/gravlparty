package sim

import "core:math"
import "core:math/linalg"
import "gravlparty"

// (hole collision :tags (physics base) :sev unchecked :needs (math rigid-body surface)) every body meets every other through gravlparty's world (its ws.md, workstream W): the ground, the props and the car's hull in one solve each step, its hits damaging the car. The original's own response (impacts, contact springs, push out, a pass every 4th step rewound to each contact's time) is archived at f4cc706 (user: the world in its place); ledger: ledger/collision.txt

// (hole car-hull :tags (physics vehicle) :sev missing-system :needs (car-step)) the body's hull in the world, one convex piece; each hit damages the car at the hull's zones there. The part hulls (doors, bonnet, exhaust, bumpers, wing) come with the parts and meet the world once torn off

// The stage in gravlparty's world: the ground with the fixed props as triangles, the moving props asleep where placed,
// and each seated car in its seat's slot, stepped by this sim.
World_Link :: struct {
	world:     ^gravlparty.World,
	ground_of: []int, // per triangle the world holds, into Level.ground; one with no area stays out
}

WORLD_SLOTS :: 64 // the cars' seats first, then the props awake: the level's and the parts torn off
MOST_WORLD_HITS :: 256 // read back a step; the rest do no damage
// (hole world-hull-values :tags (physics world) :sev tune :needs (car-hull)) the hulls' margin and softness in the world are gravlparty's made-up hatch's, not RBR's. Every hull takes friction 1 and every surface its slow hit friction squared (the original rose to the fast one with closing speed: departure, see world_surface), so a hull meets the surface's slow friction (the world's is the geometric mean of the two sides'); the car against a prop meets 1, not the prop's material. A surface that gives (brush) is a soft surface of its stiffness over a step, with no force limit. Every hull's crush speed is one value, tuned on the Xsara
WORLD_HULL_MARGIN :: 0.03 // m
WORLD_HULL_SOFTNESS :: 50000.0 // N s/m
WORLD_HULL_FRICTION :: 1.0
// past this closing speed a hull's friction falls as a crumpling front's would: a hard glancing hit slides along the
// wall rather than pinning a corner (departure: the original's rose with closing speed). Tuned on the 45 degree crash
WORLD_HULL_CRUSH_SPEED :: 5.0 // m/s

// The level in a new world with every seat empty; false, and nothing kept, when the world refuses it.
start_sim :: proc(sim: ^Sim, level: Level, allocator := context.allocator) -> bool {
	world := gravlparty.world_create(WORLD_SLOTS)
	if world == nil do return false
	link := World_Link{world, make([]int, len(level.ground), allocator)}
	if gravlparty.world_keep_car_slots(world, MOST_CARS) && hand_over_ground(&link, level) && hand_over_props(world, level) {
		sim^ = {level = level, world = link}
		return true
	}
	end_world(link, allocator)
	return false
}

// (hole level-replace-props :tags (level world) :sev missing-system) replace_level refuses a level with moving props, or one replacing a level that had them: the world's props are set whole, which would drop the cars' held parts; a swap that keeps the held parts and the props awake is undecided
// A new level between steps, every seat and its car kept: prepare_level, then install_level. false, and nothing
// changed, as either refuses it. The caller owns both levels; the last one is the caller's to free. Only between
// steps, on a step every peer has.
replace_level :: proc(sim: ^Sim, level: Level, allocator := context.allocator) -> bool {
	prepared, ready := prepare_level(level, allocator)
	if !ready do return false
	if install_level(sim, prepared, allocator) do return true
	drop_prepared_level(prepared, allocator)
	return false
}

// A level's ground built for the world apart from any sim: the long part of a replace, so it can run on another
// thread while the sim steps.
Prepared_Level :: struct {
	level:     Level,
	ground_of: []int, // as World_Link's
	build:     ^gravlparty.Level_Build,
}

// The level's ground built for install_level, on any thread; not ready, and nothing kept, for a level with moving props
// or when the world refuses the ground.
prepare_level :: proc(level: Level, allocator := context.allocator) -> (prepared: Prepared_Level, ready: bool) {
	if len(level.props) > 0 do return
	prepared = {level = level, ground_of = make([]int, len(level.ground), allocator)}
	triangles, surfaces := ground_triangles(level, &prepared.ground_of)
	if len(triangles) > 0 do prepared.build = gravlparty.world_build_level(raw_data(triangles), u32(len(triangles)), raw_data(surfaces), u32(len(surfaces)))
	if prepared.build == nil {
		delete(prepared.ground_of, allocator)
		return {}, false
	}
	return prepared, true
}

// A prepared level never installed: its build freed.
drop_prepared_level :: proc(prepared: Prepared_Level, allocator := context.allocator) {
	gravlparty.world_free_level(prepared.build)
	delete(prepared.ground_of, allocator)
}

// The prepared level in place of the sim's between steps, every seat and its car kept: the world's ground swapped,
// each car's overlaps cleared, as they index the last level's triggers and bounds, and its progress found again on the
// new route. false, and nothing changed, when the sim's level has moving props: the world's props are set whole,
// which would drop the cars' held parts. allocator: the one the sim's last ground_of came from.
install_level :: proc(sim: ^Sim, prepared: Prepared_Level, allocator := context.allocator) -> bool {
	if len(sim.level.props) > 0 || !gravlparty.world_install_level(sim.world.world, prepared.build) do return false
	delete(sim.world.ground_of, allocator)
	sim.world.ground_of, sim.level = prepared.ground_of, prepared.level
	for &held in sim.seats {
		seat, seated := &held.?
		if !seated do continue
		seat.state.triggers_overlapped, seat.state.bounds_overlapped = {}, {}
		seat.state.progress = 0
		if len(sim.level.route_spline) >= 2 do seat.state.progress = nearest_progress(sim.level.route_spline, seat.state.body.position, 0)
	}
	return true
}

end_sim :: proc(sim: ^Sim, allocator := context.allocator) {
	end_world(sim.world, allocator)
	sim.world = {}
	sim.seats = {}
}

// A car into an empty seat, standing as state; each of its parts with a hull a prop the world holds off the level
// until it tears off. false, and nothing changed, when the seat is taken or the world refuses one. Only between
// steps, on a step every peer has.
join :: proc(sim: ^Sim, seat: int, car: Car, tyre: Tyre, assists: Assists, state: Car_State) -> bool {
	if seat < 0 || seat >= MOST_CARS || sim.seats[seat] != nil do return false
	world := sim.world.world
	body := free_body(car.body, car.hull.points)
	pose := world_state(state.body)
	if !gravlparty.world_add_hosted_car(world, u32(seat), &body, &pose) do return false
	entry := Car_Seat{car = car, tyre = tyre, assists = assists, state = state}
	models: [len(Hinged_Part) + len(Mounted_Part)]gravlparty.Prop_Model
	count: u32
	for hinge, part in car.hinges do if len(hinge.hull.points) > 0 {
		models[count] = part_model(hinge.mass, hinge.hull, hinge.sleep)
		entry.hinge_props[part] = count
		count += 1
	}
	for mount, part in car.mounts do if len(mount.hull.points) > 0 {
		models[count] = part_model(mount.mass, mount.hull, mount.sleep)
		entry.mount_props[part] = count
		count += 1
	}
	first: u32
	if count > 0 && !gravlparty.world_add_held_props(world, &models[0], count, &first) {
		removed := gravlparty.world_remove(world, u32(seat))
		assert(removed)
		return false
	}
	for &prop in entry.hinge_props do if held, has := &prop.?; has do held^ += first
	for &prop in entry.mount_props do if held, has := &prop.?; has do held^ += first
	sim.seats[seat] = entry
	return true
}

// The car out of its seat; the parts it threw stay in the world, the ones still on it stay held. false: the seat was
// empty. Only between steps.
leave :: proc(sim: ^Sim, seat: int) -> bool {
	if seat < 0 || seat >= MOST_CARS || sim.seats[seat] == nil do return false
	removed := gravlparty.world_remove(sim.world.world, u32(seat))
	assert(removed)
	sim.seats[seat] = nil
	return true
}

// The original gave a part torn off 1 kg m2 about every axis. The wheels stand on it.
@(private = "file")
part_model :: proc(mass: Real, hull: Hull, sleep: Maybe(Sleep_Rule)) -> gravlparty.Prop_Model {
	return {free_body_of(mass, 1, hull.points), settle_rule(sleep), true, false}
}

@(private = "file")
end_world :: proc(link: World_Link, allocator := context.allocator) {
	gravlparty.world_destroy(link.world)
	delete(link.ground_of, allocator)
}

// A prop that fell off the level: gone, its slot freed; it has no pose.
prop_lost :: proc(link: World_Link, prop: int) -> bool {
	lost: bool
	read := gravlparty.world_prop_lost(link.world, u32(prop), &lost)
	assert(read)
	return lost
}

// Where a prop is now; never one lost.
prop_pose :: proc(link: World_Link, prop: int) -> Body_Pose {
	state: gravlparty.State
	read := gravlparty.world_get_prop_state(link.world, u32(prop), &state)
	assert(read)
	return {state.position, orientation_of(state.axes)}
}

// One world step with every seated car where its own step left it: the solve of the cars, the ground and the props,
// then the loose bodies. A host that rolls back would step the loose ones only on real steps.
solve_world :: proc(link: ^World_Link, seats: ^[MOST_CARS]Maybe(Car_Seat), step: Real) {
	for &held, seat in seats {
		entry, joined := &held.?
		if !joined do continue
		given := world_state(entry.state.body)
		set := gravlparty.world_set_hosted_state(link.world, u32(seat), &given)
		assert(set)
	}
	stepped := gravlparty.world_step(link.world, step)
	stepped_loose := gravlparty.world_step_loose(link.world, step)
	assert(stepped && stepped_loose)
}

// A seat's car as the world solved it.
take_solved :: proc(link: World_Link, slot: u32, body: ^Body_State) {
	solved: gravlparty.State
	read := gravlparty.world_get_state(link.world, slot, &solved)
	assert(read)
	body.position = solved.position
	body.orientation = orientation_of(solved.axes)
	body.velocity = solved.velocity
	body.angular_velocity = solved.angular_velocity
}

// The last world step's hits, read once for every seat.
World_Hits :: struct {
	level:       [MOST_WORLD_HITS]gravlparty.Level_Hit,
	level_count: u32,
	props:       [MOST_WORLD_HITS]gravlparty.Prop_Hit,
	prop_count:  u32,
	pairs:       [MOST_WORLD_HITS]gravlparty.Hit,
	pair_count:  u32,
}

read_world_hits :: proc(link: World_Link) -> (hits: World_Hits) {
	read := gravlparty.world_level_hits(link.world, &hits.level[0], MOST_WORLD_HITS, &hits.level_count)
	read_props := gravlparty.world_prop_hits(link.world, &hits.props[0], MOST_WORLD_HITS, &hits.prop_count)
	read_pairs := gravlparty.world_hits(link.world, &hits.pairs[0], MOST_WORLD_HITS, &hits.pair_count)
	assert(read && read_props && read_pairs)
	return
}

// The face under a wheel in the world, from start to end, front side only: the ground with its surfaces, or a prop
// with its material; and how fast the face moves.
world_cast :: proc(level: Level, link: World_Link, slot: u32, start, end: [3]Real) -> (nearest: Ground_Cast, velocity: [3]Real, found: bool) {
	from, to := start, end
	face: gravlparty.Cast
	cast_ok := gravlparty.world_cast_for_slot(link.world, slot, &from, &to, &face, &found)
	assert(cast_ok)
	if !found do return
	surfaces, blend := face_surfaces(level, link, face.on, face.index, face.point)
	return {face.fraction, face.point, face.normal, surfaces, blend}, face.velocity, true
}

// The surfaces of what a cast or a touch met, at point: the ground's with their blend, a level prop's material, or the
// level's body material for any other body, a car or a part torn off (the car's own slot is never met).
@(private = "file")
face_surfaces :: proc(level: Level, link: World_Link, on: gravlparty.Cast_On, index: u32, point: [3]Real) -> (surfaces: [2]u8, blend: Real) {
	prop := index
	switch on {
	case .Level:
		return ground_surfaces_at(level, level.ground[link.ground_of[index]], point)
	case .Slot:
		if !gravlparty.world_slot_prop(link.world, index, &prop) do return {level.body_material, level.body_material}, 0
	case .Prop:
	}
	if int(prop) >= len(level.props) do return {level.body_material, level.body_material}, 0
	material := level.prop_shapes[level.props[prop].shape].material
	return {material, material}, 0
}

@(private = "file")
hand_over_ground :: proc(link: ^World_Link, level: Level) -> bool {
	triangles, surfaces := ground_triangles(level, &link.ground_of)
	if len(triangles) == 0 do return false
	return gravlparty.world_set_triangles(link.world, raw_data(triangles), u32(len(triangles)), raw_data(surfaces), u32(len(surfaces)))
}

// The level's ground as the world takes it, from the temp allocator; ground_of cut to the triangles kept, each's
// index into Level.ground. One with no area stays out.
@(private = "file")
ground_triangles :: proc(level: Level, ground_of: ^[]int) -> (triangles: []gravlparty.Level_Triangle, surfaces: []gravlparty.Level_Surface) {
	surfaces = make([]gravlparty.Level_Surface, len(level.materials), context.temp_allocator)
	for material, index in level.materials do surfaces[index] = world_surface(material)
	kept := make([dynamic]gravlparty.Level_Triangle, 0, len(level.ground), context.temp_allocator)
	for triangle, index in level.ground {
		area := linalg.cross(triangle.corners[1] - triangle.corners[0], triangle.corners[2] - triangle.corners[0])
		if !(linalg.dot(area, area) > 0) do continue
		centre := (triangle.corners[0] + triangle.corners[1] + triangle.corners[2]) / 3
		surfaces_here, blend := ground_surfaces_at(level, triangle, centre)
		ground_of[len(kept)] = index
		append(&kept, gravlparty.Level_Triangle{triangle.corners, u32(surfaces_here[blend >= 0.5 ? 1 : 0])})
	}
	ground_of^ = ground_of[:len(kept)]
	return kept[:], surfaces
}

// A material as the world's hulls meet it: its slow hit friction squared against their friction of 1; rigid, or soft
// by its stiffness over a step when it gives. The original's friction rose to its fast value with the closing speed,
// which held a car's nose to a wall and spun the car round it at any angle; a body sliding on a hard face meets
// about 0.3 to 0.4, so a glancing hit turns the car along the wall, as barrier crash tests do.
@(private = "file")
world_surface :: proc(material: Material) -> gravlparty.Level_Surface {
	friction := material.impact_friction_slow
	softness := Real(math.inf_f64(1)) // rigid
	if give, gives := material.response.(Give); gives do softness = give.stiffness * STEP_TIME
	return {friction * friction, softness}
}

// Every moving prop as its own kind, its hull scaled to its placement. The ones the wheels go through (cones and
// signs) are loose: out of rollback, so they never push or damage the car.
@(private = "file")
hand_over_props :: proc(world: ^gravlparty.World, level: Level) -> bool {
	if len(level.props) == 0 do return true
	models := make([]gravlparty.Prop_Model, len(level.props), context.temp_allocator)
	placements := make([]gravlparty.Prop_Placement, len(level.props), context.temp_allocator)
	for placed, index in level.props {
		points := level.prop_shapes[placed.shape].hull.points
		corners := make([][3]Real, len(points), context.temp_allocator)
		for point, corner in points do corners[corner] = placed.scale * point
		prop_body := level.prop_bodies[placed.body]
		models[index] = {free_body(prop_body.body, corners), settle_rule(prop_body.sleep), !prop_body.wheels_pass, prop_body.wheels_pass}
		placements[index] = {u32(index), placed.rest.position, axes_of(placed.rest.orientation)}
	}
	return gravlparty.world_set_props(world, raw_data(models), u32(len(models)), raw_data(placements), u32(len(placements)))
}

@(private = "file")
free_body :: proc(body: Body, corners: [][3]Real) -> gravlparty.Free_Body {
	inertia := [3]Real{1 / body.inverse_inertia[0, 0], 1 / body.inverse_inertia[1, 1], 1 / body.inverse_inertia[2, 2]}
	return free_body_of(1 / body.inverse_mass, inertia, corners)
}

// One convex piece of the corners; the world copies it.
@(private = "file")
free_body_of :: proc(mass: Real, inertia: [3]Real, corners: [][3]Real) -> gravlparty.Free_Body {
	piece := new(gravlparty.Piece, context.temp_allocator)
	piece^ = {raw_data(corners), u32(len(corners))}
	return {mass, inertia, WORLD_HULL_MARGIN, WORLD_HULL_FRICTION, WORLD_HULL_SOFTNESS, WORLD_HULL_CRUSH_SPEED, piece, 1}
}

// A part torn off this step is released from the world's hold into an open slot, a body of its own where it was on
// the car, with the car's velocity and spin and a hinged part's own swing. The original gave it no turn about the
// car's centre. It sleeps by its own rule once it rests on something nothing moves, as the original's did, and hands
// its slot back. One that finds no open slot tries again the next step. A part with no hull has no body: torn off, it
// is gone.
throw_torn_parts :: proc(link: ^World_Link, entry: ^Car_Seat) {
	state := &entry.state
	body := state.body
	for hinge, part in entry.car.hinges {
		swing := state.hinges[part]
		prop, has := entry.hinge_props[part].?
		if swing.phase != .Torn_Off || state.thrown_hinges[part] || !has do continue
		position, orientation := hinge_pose(hinge, swing)
		spin := linalg.quaternion_mul_vector3(body.orientation, hinge.axis * swing.speed)
		state.thrown_hinges[part] = throw_part(link.world, prop, body, position, orientation, spin)
	}
	for mount, part in entry.car.mounts {
		held := state.mounts[part]
		prop, has := entry.mount_props[part].?
		if held.phase != .Gone || state.thrown_mounts[part] || !has do continue
		state.thrown_mounts[part] = throw_part(link.world, prop, body, mount.point + held.offset, 1, 0)
	}
}

MOST_PART_TOUCHES :: 32 // a step, per part; the rest are not felt

// Each swinging part meets the world where it hangs on the car: the ground, the props and the other bodies, never
// its own car; its hinge takes each touch.
touch_hinges :: proc(link: World_Link, level: Level, slot: u32, car: Car, state: ^Car_State, step: Real) {
	body := state.body
	for hinge, part in car.hinges {
		swing := &state.hinges[part]
		if swing.phase != .Swinging do continue
		position, orientation := hinge_pose(hinge, swing^)
		centre := body.position + linalg.quaternion_mul_vector3(body.orientation, position)
		hinge_point := body.position + linalg.quaternion_mul_vector3(body.orientation, hinge.point)
		spin := linalg.quaternion_mul_vector3(body.orientation, hinge.axis * swing.speed)
		moving := Body_State {
			position         = centre,
			orientation      = body.orientation * orientation,
			velocity         = point_velocity(body, centre) + linalg.cross(spin, centre - hinge_point),
			angular_velocity = body.angular_velocity + spin,
		}
		pose := world_state(moving)
		part_body := free_body_of(hinge.mass, 1, hinge.hull.points)
		touches: [MOST_PART_TOUCHES]gravlparty.Touch
		count: u32
		found := gravlparty.world_touches(link.world, slot, &part_body, &pose, step, &touches[0], MOST_PART_TOUCHES, &count)
		assert(found)
		for touch in touches[:count] {
			bounce, solid := touch_bounce(level, link, touch)
			if solid do hinge_touch(hinge, swing, car.body, body, {touch.point, touch.normal, touch.depth, touch.velocity, bounce}, step)
		}
	}
}

// What a touch met bounces it as its surface does; a surface that gives, as brush, is passed through.
@(private = "file")
touch_bounce :: proc(level: Level, link: World_Link, touch: gravlparty.Touch) -> (bounce: Bounce, solid: bool) {
	surfaces, blend := face_surfaces(level, link, touch.on, touch.index, touch.point)
	return level.materials[surfaces[blend >= 0.5 ? 1 : 0]].response.(Bounce)
}

// Where a world slot's body is now: a part torn off.
slot_pose :: proc(link: World_Link, slot: u32) -> Body_Pose {
	state: gravlparty.State
	read := gravlparty.world_get_state(link.world, slot, &state)
	assert(read)
	return {state.position, orientation_of(state.axes)}
}

// position and orientation in the car frame; spin in the world, besides the car's. false: no slot open
@(private = "file")
throw_part :: proc(world: ^gravlparty.World, prop: u32, car: Body_State, position: [3]Real, orientation: Quaternion, spin: [3]Real) -> bool {
	thrown := Body_State {
		position         = car.position + linalg.quaternion_mul_vector3(car.orientation, position),
		orientation      = car.orientation * orientation,
		velocity         = car.velocity,
		angular_velocity = car.angular_velocity + spin,
	}
	pose := world_state(thrown)
	return gravlparty.world_release_prop(world, prop, &pose)
}

@(private = "file")
settle_rule :: proc(sleep: Maybe(Sleep_Rule)) -> gravlparty.Settle_Rule {
	rule, sleeps := sleep.?
	if !sleeps do return {settle = .Never}
	return {.After, rule.delay, rule.speed, rule.angular_speed}
}

// Each world hit on the seat's car damages it where it struck; a hit between two cars damages each of them.
damage_from_world :: proc(level: Level, hits: ^World_Hits, slot: u32, car: Car, state: ^Car_State, listed: ^Hit_List, zone_hits: ^Zone_Hit_List) {
	for struck in hits.level[:hits.level_count] do if struck.slot == slot {
		hit(car, state, struck.point, struck.impulse, zone_hits)
		list_hit(listed, {Struck_Level{}, struck.impulse, struck.speed, struck.point, struck.normal})
	}
	for struck in hits.props[:hits.prop_count] do if struck.slot == slot {
		hit(car, state, struck.point, struck.impulse, zone_hits)
		struck_what: Struck = Struck_Prop{struck.prop} if int(struck.prop) < len(level.props) else Struck_Part{struck.prop}
		list_hit(listed, {struck_what, struck.impulse, struck.speed, struck.point, struck.normal})
	}
	for struck in hits.pairs[:hits.pair_count] {
		other: u32
		if struck.first == slot {
			other = struck.second
		} else if struck.second == slot {
			other = struck.first
		} else {
			continue
		}
		hit(car, state, struck.point, struck.impulse, zone_hits)
		list_hit(listed, {Struck_Body{other}, struck.impulse, struck.speed, struck.point, struck.normal})
	}
}

@(private = "file")
world_state :: proc(body: Body_State) -> gravlparty.State {
	return {body.position, axes_of(body.orientation), body.velocity, body.angular_velocity}
}

// The body's axes in the world, as rows: left, back, up.
@(private = "file")
axes_of :: proc(orientation: Quaternion) -> [3][3]Real {
	return {
		linalg.quaternion_mul_vector3(orientation, [3]Real{1, 0, 0}),
		linalg.quaternion_mul_vector3(orientation, [3]Real{0, 1, 0}),
		linalg.quaternion_mul_vector3(orientation, [3]Real{0, 0, 1}),
	}
}

@(private = "file")
orientation_of :: proc(axes: [3][3]Real) -> Quaternion {
	turn := matrix[3, 3]Real{
		axes[0].x, axes[1].x, axes[2].x,
		axes[0].y, axes[1].y, axes[2].y,
		axes[0].z, axes[1].z, axes[2].z,
	}
	return linalg.normalize(linalg.quaternion_from_matrix3(turn))
}
