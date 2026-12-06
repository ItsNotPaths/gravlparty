package sim

import "core:math"
import "core:math/linalg"
import "gravlparty"

// (hole collision :tags (physics base) :sev unchecked :needs (math rigid-body surface)) every body meets every other through gravlparty's world (its ws.md, workstream W): the ground, the props and the car's hull in one solve each step, its hits damaging the car. The original's own response (impacts, contact springs, push out, a pass every 4th step rewound to each contact's time) is archived at f4cc706 (user: the world in its place); ledger: ledger/collision.txt

// (hole car-hull :tags (physics vehicle) :sev missing-system :needs (car-step)) the body's hull in the world, one convex piece; each hit damages the car at the hull's zones there. The part hulls (doors, bonnet, exhaust, bumpers, wing) come with the parts and meet the world once torn off

// The stage in gravlparty's world: the ground with the fixed props as triangles, the moving props asleep where placed,
// and the car in a slot of its own that this sim steps.
World_Link :: struct {
	world:     ^gravlparty.World,
	ground_of: []int, // per triangle the world holds, into Level.ground; one with no area stays out
}

WORLD_SLOTS :: 64 // the car and the props awake at once
CAR_SLOT :: 0
MOST_WORLD_HITS :: 256 // read back a step; the rest do no damage
// (hole world-hull-values :tags (physics world) :sev tune :needs (car-hull)) the hulls' margin and softness in the world are gravlparty's made-up hatch's, not RBR's. Every hull takes friction 1 and every surface its slow hit friction squared (the original rose to the fast one with closing speed: departure, see world_surface), so a hull meets the surface's slow friction (the world's is the geometric mean of the two sides'); the car against a prop meets 1, not the prop's material. A surface that gives (brush) is a soft surface of its stiffness over a step, with no force limit. Every hull's crush speed is one value, tuned on the Xsara
WORLD_HULL_MARGIN :: 0.03 // m
WORLD_HULL_SOFTNESS :: 50000.0 // N s/m
WORLD_HULL_FRICTION :: 1.0
// past this closing speed a hull's friction falls as a crumpling front's would: a hard glancing hit slides along the
// wall rather than pinning a corner (departure: the original's rose with closing speed). Tuned on the 45 degree crash
WORLD_HULL_CRUSH_SPEED :: 5.0 // m/s

// The level's ground, props and the car at its state, in a new world; false, and nothing kept, when the world refuses
// them.
start_world :: proc(car: Car, level: Level, state: Body_State, allocator := context.allocator) -> (link: World_Link, started: bool) {
	world := gravlparty.world_create(WORLD_SLOTS)
	if world == nil do return
	link = {world, make([]int, len(level.ground), allocator)}
	if hand_over_ground(&link, level) && hand_over_props(world, level) && add_car(world, car, state) do return link, true
	gravlparty.world_destroy(world)
	delete(link.ground_of, allocator)
	return {}, false
}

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

// The car's step in the world, between its new velocity and its move: the world solves its contacts with the ground
// and the props, and steps the props; each hit damages the car where it struck.
solve_in_world :: proc(link: ^World_Link, car: Car, state: ^Car_State, step: f32, hits: ^Hit_List) {
	step_world(link, state.body, step)
	solved: gravlparty.State
	read := gravlparty.world_get_state(link.world, CAR_SLOT, &solved)
	assert(read)
	state.body.position = solved.position
	state.body.orientation = orientation_of(solved.axes)
	state.body.velocity = solved.velocity
	state.body.angular_velocity = solved.angular_velocity
	damage_from_world(link.world, car, state, hits)
}

// One world step with the car where it is: the props go on, then the loose ones. A host that rolls back would step
// the loose ones only on real steps.
step_world :: proc(link: ^World_Link, body: Body_State, step: f32) {
	given := world_state(body)
	inputs: [WORLD_SLOTS]gravlparty.Input // the world's own cars read them; this car is the sim's
	set := gravlparty.world_set_hosted_state(link.world, CAR_SLOT, &given)
	stepped := gravlparty.world_step(link.world, &inputs[0], WORLD_SLOTS, step)
	stepped_loose := gravlparty.world_step_loose(link.world, step)
	assert(set && stepped && stepped_loose)
}

// The face under a wheel in the world, from start to end, front side only: the ground with its surfaces, or a prop
// with its material; and how fast the face moves.
world_cast :: proc(level: Level, link: World_Link, start, end: [3]f32) -> (nearest: Ground_Cast, velocity: [3]f32, found: bool) {
	from, to := start, end
	face: gravlparty.Cast
	cast_ok := gravlparty.world_cast_for_slot(link.world, CAR_SLOT, &from, &to, &face, &found)
	assert(cast_ok)
	if !found do return
	surfaces, blend := face_surfaces(level, link, face.on, face.index, face.point)
	return {face.fraction, face.point, face.normal, surfaces, blend}, face.velocity, true
}

// The surfaces of what a cast or a touch met, at point: the ground's with their blend, a prop's material, or the
// level's body material for a slot's body that is no prop (the car's own slot is never met).
@(private = "file")
face_surfaces :: proc(level: Level, link: World_Link, on: gravlparty.Cast_On, index: u32, point: [3]f32) -> (surfaces: [2]u8, blend: f32) {
	prop := index
	switch on {
	case .Level:
		return ground_surfaces_at(level, level.ground[link.ground_of[index]], point)
	case .Slot:
		if !gravlparty.world_slot_prop(link.world, index, &prop) do return {level.body_material, level.body_material}, 0
	case .Prop:
	}
	material := level.prop_shapes[level.props[prop].shape].material
	return {material, material}, 0
}

@(private = "file")
hand_over_ground :: proc(link: ^World_Link, level: Level) -> bool {
	surfaces := make([]gravlparty.Level_Surface, len(level.materials), context.temp_allocator)
	for material, index in level.materials do surfaces[index] = world_surface(material)
	triangles := make([dynamic]gravlparty.Level_Triangle, 0, len(level.ground), context.temp_allocator)
	for triangle, index in level.ground {
		area := linalg.cross(triangle.corners[1] - triangle.corners[0], triangle.corners[2] - triangle.corners[0])
		if !(linalg.dot(area, area) > 0) do continue
		centre := (triangle.corners[0] + triangle.corners[1] + triangle.corners[2]) / 3
		surfaces_here, blend := ground_surfaces_at(level, triangle, centre)
		link.ground_of[len(triangles)] = index
		append(&triangles, gravlparty.Level_Triangle{triangle.corners, u32(surfaces_here[blend >= 0.5 ? 1 : 0])})
	}
	link.ground_of = link.ground_of[:len(triangles)]
	if len(triangles) == 0 do return false
	return gravlparty.world_set_triangles(link.world, raw_data(triangles), u32(len(triangles)), raw_data(surfaces), u32(len(surfaces)))
}

// A material as the world's hulls meet it: its slow hit friction squared against their friction of 1; rigid, or soft
// by its stiffness over a step when it gives. The original's friction rose to its fast value with the closing speed,
// which held a car's nose to a wall and spun the car round it at any angle; a body sliding on a hard face meets
// about 0.3 to 0.4, so a glancing hit turns the car along the wall, as barrier crash tests do.
@(private = "file")
world_surface :: proc(material: Material) -> gravlparty.Level_Surface {
	friction := material.impact_friction_slow
	softness := math.inf_f32(1) // rigid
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
		corners := make([][3]f32, len(points), context.temp_allocator)
		for point, corner in points do corners[corner] = placed.scale * point
		prop_body := level.prop_bodies[placed.body]
		models[index] = {free_body(prop_body.body, corners), settle_rule(prop_body.sleep), !prop_body.wheels_pass, prop_body.wheels_pass}
		placements[index] = {u32(index), placed.rest.position, axes_of(placed.rest.orientation)}
	}
	return gravlparty.world_set_props(world, raw_data(models), u32(len(models)), raw_data(placements), u32(len(placements)))
}

@(private = "file")
add_car :: proc(world: ^gravlparty.World, car: Car, state: Body_State) -> bool {
	corners := car.hull.points
	body := free_body(car.body, corners)
	pose := world_state(state)
	return gravlparty.world_add_hosted_car(world, CAR_SLOT, &body, &pose)
}

@(private = "file")
free_body :: proc(body: Body, corners: [][3]f32) -> gravlparty.Free_Body {
	inertia := [3]f32{1 / body.inverse_inertia[0, 0], 1 / body.inverse_inertia[1, 1], 1 / body.inverse_inertia[2, 2]}
	return free_body_of(1 / body.inverse_mass, inertia, corners)
}

// One convex piece of the corners; the world copies it.
@(private = "file")
free_body_of :: proc(mass: f32, inertia: [3]f32, corners: [][3]f32) -> gravlparty.Free_Body {
	piece := new(gravlparty.Piece, context.temp_allocator)
	piece^ = {raw_data(corners), u32(len(corners))}
	return {mass, inertia, WORLD_HULL_MARGIN, WORLD_HULL_FRICTION, WORLD_HULL_SOFTNESS, WORLD_HULL_CRUSH_SPEED, piece, 1}
}

// A part torn off this step goes into an open slot of the world as a body of its own, where it was on the car, with
// the car's velocity and spin and a hinged part's own swing. The original gave it no turn about the car's centre,
// and 1 kg m2 about every axis. A part that finds no open slot tries again the next step.
// It sleeps in its slot by its own rule once it rests on something nothing moves, as the original's did.
throw_torn_parts :: proc(link: ^World_Link, car: Car, state: ^Car_State) {
	body := state.body
	for hinge, part in car.hinges {
		swing := state.hinges[part]
		if swing.phase != .Torn_Off || state.thrown_hinges[part] != nil do continue
		position, orientation := hinge_pose(hinge, swing)
		spin := linalg.quaternion_mul_vector3(body.orientation, hinge.axis * swing.speed)
		state.thrown_hinges[part] = throw_part(link.world, body, free_body_of(hinge.mass, 1, hinge.hull.points), hinge.sleep, position, orientation, spin)
	}
	for mount, part in car.mounts {
		held := state.mounts[part]
		if held.phase != .Gone || state.thrown_mounts[part] != nil do continue
		state.thrown_mounts[part] = throw_part(link.world, body, free_body_of(mount.mass, 1, mount.hull.points), mount.sleep, mount.point + held.offset, 1, 0)
	}
}

MOST_PART_TOUCHES :: 32 // a step, per part; the rest are not felt

// Each swinging part meets the world where it hangs on the car: the ground, the props and the other bodies, never
// its own car; its hinge takes each touch.
touch_hinges :: proc(link: World_Link, level: Level, car: Car, state: ^Car_State, step: f32) {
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
		found := gravlparty.world_touches(link.world, CAR_SLOT, &part_body, &pose, step, &touches[0], MOST_PART_TOUCHES, &count)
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

// position and orientation in the car frame; spin in the world, besides the car's
@(private = "file")
throw_part :: proc(world: ^gravlparty.World, car: Body_State, part: gravlparty.Free_Body, sleep: Maybe(Sleep_Rule), position: [3]f32, orientation: quaternion128, spin: [3]f32) -> Maybe(u32) {
	thrown := Body_State {
		position         = car.position + linalg.quaternion_mul_vector3(car.orientation, position),
		orientation      = car.orientation * orientation,
		velocity         = car.velocity,
		angular_velocity = car.angular_velocity + spin,
	}
	pose := world_state(thrown)
	body := part
	rule := settle_rule(sleep)
	unused: gravlparty.State
	for slot in u32(CAR_SLOT + 1) ..< WORLD_SLOTS {
		if gravlparty.world_get_state(world, slot, &unused) do continue
		return slot if gravlparty.world_add_settling_body(world, slot, &body, &pose, &rule) else nil
	}
	return nil
}

@(private = "file")
settle_rule :: proc(sleep: Maybe(Sleep_Rule)) -> gravlparty.Settle_Rule {
	rule, sleeps := sleep.?
	if !sleeps do return {settle = .Never}
	return {.After, rule.delay, rule.speed, rule.angular_speed}
}

@(private = "file")
damage_from_world :: proc(world: ^gravlparty.World, car: Car, state: ^Car_State, hits: ^Hit_List) {
	level_hits: [MOST_WORLD_HITS]gravlparty.Level_Hit
	count: u32
	read := gravlparty.world_level_hits(world, &level_hits[0], MOST_WORLD_HITS, &count)
	for struck in level_hits[:count] do if struck.slot == CAR_SLOT {
		hit(car, state, struck.point, struck.impulse)
		list_hit(hits, {Struck_Level{}, struck.impulse, struck.speed, struck.point, struck.normal})
	}
	prop_hits: [MOST_WORLD_HITS]gravlparty.Prop_Hit
	read_props := gravlparty.world_prop_hits(world, &prop_hits[0], MOST_WORLD_HITS, &count)
	for struck in prop_hits[:count] do if struck.slot == CAR_SLOT {
		hit(car, state, struck.point, struck.impulse)
		list_hit(hits, {Struck_Prop{struck.prop}, struck.impulse, struck.speed, struck.point, struck.normal})
	}
	pair_hits: [MOST_WORLD_HITS]gravlparty.Hit
	read_pairs := gravlparty.world_hits(world, &pair_hits[0], MOST_WORLD_HITS, &count)
	for struck in pair_hits[:count] {
		other: u32
		if struck.first == CAR_SLOT {
			other = struck.second
		} else if struck.second == CAR_SLOT {
			other = struck.first
		} else {
			continue
		}
		hit(car, state, struck.point, struck.impulse)
		list_hit(hits, {Struck_Body{other}, struck.impulse, struck.speed, struck.point, struck.normal})
	}
	assert(read && read_props && read_pairs)
}

@(private = "file")
world_state :: proc(body: Body_State) -> gravlparty.State {
	return {body.position, axes_of(body.orientation), body.velocity, body.angular_velocity}
}

// The body's axes in the world, as rows: left, back, up.
@(private = "file")
axes_of :: proc(orientation: quaternion128) -> [3][3]f32 {
	return {
		linalg.quaternion_mul_vector3(orientation, [3]f32{1, 0, 0}),
		linalg.quaternion_mul_vector3(orientation, [3]f32{0, 1, 0}),
		linalg.quaternion_mul_vector3(orientation, [3]f32{0, 0, 1}),
	}
}

@(private = "file")
orientation_of :: proc(axes: [3][3]f32) -> quaternion128 {
	turn := matrix[3, 3]f32{
		axes[0].x, axes[1].x, axes[2].x,
		axes[0].y, axes[1].y, axes[2].y,
		axes[0].z, axes[1].z, axes[2].z,
	}
	return linalg.normalize(linalg.quaternion_from_matrix3(turn))
}
