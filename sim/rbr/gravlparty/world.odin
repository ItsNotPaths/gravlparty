// gravlparty's world through its C ABI (../../world/src/exports.zig, built by ../../world/build.zig): the level, the
// props and the car's hull meet there. Every call checks its pointers and slots; false: nothing changed.
package gravlparty

when ODIN_OS == .Windows {
	foreign import world_library {"../../world/zig-out/lib/world.lib", "system:ntdll.lib"} // zig's std calls ntdll directly
} else {
	foreign import world_library "../../world/zig-out/lib/libworld.a"
}

// the world's real type, which the step takes as its own: -define:GRAVLPARTY_REAL=f64 with a world built by
// zig build -Dreal=f64
REAL :: #config(GRAVLPARTY_REAL, "f32")
#assert(REAL == "f32" || REAL == "f64")
Real :: f64 when REAL == "f64" else f32

World :: struct {}

// a body's pose and motion; axes are its rows in the world: left, back, up
State :: struct {
	position:         [3]Real,
	axes:             [3][3]Real,
	velocity:         [3]Real,
	angular_velocity: [3]Real, // world frame
}

// a convex shape's corners in the body frame
Piece :: struct {
	corners:      [^][3]Real,
	corner_count: u32,
}

Free_Body :: struct {
	mass:        Real, // kg
	inertia:     [3]Real, // body frame diagonal, kg m2
	margin:      Real, // m the shape reaches past its corners
	friction:    Real, // a contact's is the geometric mean of its two sides'
	softness:    Real, // N s/m, the normal impulse per m of depth a contact may give
	crush_speed: Real, // m/s closing past which it gives way and slides; infinite: rigid
	pieces:      [^]Piece,
	piece_count: u32,
}

Level_Triangle :: struct {
	corners: [3][3]Real,
	surface: u32, // into the surfaces given with it
}

Level_Surface :: struct {
	friction: Real,
	softness: Real, // N s/m; infinite: rigid
}

Settle :: enum u32 {
	Never = 0, // delay, speed and spin are not read
	After = 1,
}

// when a woken body sleeps again: after delay s still, under speed m/s and spin rad/s, resting on something nothing
// moves; or never
Settle_Rule :: struct {
	settle: Settle,
	delay:  Real, // s
	speed:  Real, // m/s
	spin:   Real, // rad/s
}

// a kind of prop: its body, when a woken one sleeps again, and whether casts stand on it
Prop_Model :: struct {
	body:   Free_Body,
	settle: Settle_Rule,
	ground: bool, // false: the wheels go through it
	loose:  bool, // out of rollback: pushed by the car, never pushing it, never damaging it
}

Prop_Placement :: struct {
	model:    u32, // into the models given with it
	position: [3]Real,
	axes:     [3][3]Real,
}

Cast_On :: enum u32 {
	Level = 0, // index: the triangle, as given
	Slot  = 1,
	Prop  = 2, // a sleeping one
}

Cast :: struct {
	fraction: Real, // along the segment
	point:    [3]Real,
	normal:   [3]Real, // out of the face
	velocity: [3]Real, // the face's, at point
	on:       Cast_On,
	index:    u32,
}

// a body's touch: normal the way out for it; depth < 0 a gap its motion can close in the step; velocity the other
// side's, at point; on and index as a cast's
Touch :: struct {
	point:    [3]Real,
	normal:   [3]Real,
	depth:    Real, // m
	velocity: [3]Real,
	on:       Cast_On,
	index:    u32,
}

// two slots the last step pushed apart; normal: the way out for first
Hit :: struct {
	first:   u32,
	second:  u32,
	impulse: Real, // N s
	speed:   Real, // m/s closing
	point:   [3]Real,
	normal:  [3]Real,
}

// a slot's body the last step pushed off the level; normal: the way out for it
Level_Hit :: struct {
	slot:    u32,
	impulse: Real, // N s
	speed:   Real, // m/s closing
	point:   [3]Real,
	normal:  [3]Real,
}

// as Level_Hit, against a solid prop asleep
Prop_Hit :: struct {
	slot:    u32,
	prop:    u32,
	impulse: Real, // N s
	speed:   Real, // m/s closing
	point:   [3]Real,
	normal:  [3]Real,
}

Kind :: enum u32 {
	Car   = 0,
	Free  = 1,
	Level = 2,
	Prop  = 3,
}

when Real == f32 {
	#assert(size_of(State) == 72 && size_of(Piece) == 16 && size_of(Free_Body) == 48)
	#assert(size_of(Level_Triangle) == 40 && size_of(Prop_Model) == 72 && size_of(Prop_Placement) == 52)
	#assert(size_of(Cast) == 48 && size_of(Touch) == 48 && size_of(Hit) == 40 && size_of(Level_Hit) == 36)
} else {
	#assert(size_of(State) == 144 && size_of(Piece) == 16 && size_of(Free_Body) == 80)
	#assert(size_of(Level_Triangle) == 80 && size_of(Prop_Model) == 120 && size_of(Prop_Placement) == 104)
	#assert(size_of(Cast) == 88 && size_of(Touch) == 88 && size_of(Hit) == 72 && size_of(Level_Hit) == 72)
}

// a world library of the other real type would read every value wrong: stop at load, before any call
@(init)
check_real_size :: proc "contextless" () {
	if world_real_size() != size_of(Real) do panic_contextless("gravlparty: the world library has another real type (zig build -Dreal)")
}

Level_Build :: struct {} // the world's, opaque

@(default_calling_convention = "c")
foreign world_library {
	world_real_size :: proc() -> u32 ---
	world_create :: proc(slot_count: u32) -> ^World ---
	world_destroy :: proc(world: ^World) ---
	world_set_triangles :: proc(world: ^World, triangles: [^]Level_Triangle, count: u32, surfaces: [^]Level_Surface, surface_count: u32) -> bool ---
	// as world_set_triangles takes them, built apart from any world, on any thread; nil: what it refuses
	world_build_level :: proc(triangles: [^]Level_Triangle, count: u32, surfaces: [^]Level_Surface, surface_count: u32) -> ^Level_Build ---
	// the build in place of the world's level; the world's after
	world_install_level :: proc(world: ^World, build: ^Level_Build) -> bool ---
	// a build never installed
	world_free_level :: proc(build: ^Level_Build) ---
	world_set_props :: proc(world: ^World, models: [^]Prop_Model, model_count: u32, placements: [^]Prop_Placement, count: u32) -> bool ---
	world_set_kinds_meet :: proc(world: ^World, first, second: Kind, meet: bool) -> bool ---
	world_keep_car_slots :: proc(world: ^World, count: u32) -> bool ---
	// props held off the level, one per model, after the props there are, until released into an open slot; a
	// restore puts one the snapshot does not name back held. first: the first one's index
	world_add_held_props :: proc(world: ^World, models: [^]Prop_Model, count: u32, first: ^u32) -> bool ---
	world_release_prop :: proc(world: ^World, index: u32, pose: ^State) -> bool ---
	world_add_body :: proc(world: ^World, slot: u32, body: ^Free_Body, pose: ^State) -> bool ---
	// as world_add_body, sleeping by the rule in its own slot: asleep it does not move and is fixed to every body
	world_add_settling_body :: proc(world: ^World, slot: u32, body: ^Free_Body, pose: ^State, rule: ^Settle_Rule) -> bool ---
	world_add_hosted_car :: proc(world: ^World, slot: u32, body: ^Free_Body, pose: ^State) -> bool ---
	world_set_hosted_state :: proc(world: ^World, slot: u32, state: ^State) -> bool ---
	world_remove :: proc(world: ^World, slot: u32) -> bool ---
	world_step :: proc(world: ^World, step: Real) -> bool ---
	world_step_loose :: proc(world: ^World, step: Real) -> bool ---
	world_get_state :: proc(world: ^World, slot: u32, out: ^State) -> bool ---
	world_get_prop_state :: proc(world: ^World, index: u32, out: ^State) -> bool ---
	world_prop_lost :: proc(world: ^World, index: u32, lost: ^bool) -> bool ---
	world_slot_prop :: proc(world: ^World, slot: u32, index: ^u32) -> bool ---
	// the nearest face along from -> to: the level's triangles, the slots' bodies and the sleeping props
	world_cast :: proc(world: ^World, from, to: ^[3]Real, out: ^Cast, found: ^bool) -> bool ---
	world_cast_for_slot :: proc(world: ^World, slot: u32, from, to: ^[3]Real, out: ^Cast, found: ^bool) -> bool ---
	world_touches :: proc(world: ^World, slot: u32, body: ^Free_Body, pose: ^State, step: Real, out: [^]Touch, limit: u32, count: ^u32) -> bool ---
	world_hits :: proc(world: ^World, out: [^]Hit, limit: u32, count: ^u32) -> bool ---
	world_level_hits :: proc(world: ^World, out: [^]Level_Hit, limit: u32, count: ^u32) -> bool ---
	world_prop_hits :: proc(world: ^World, out: [^]Prop_Hit, limit: u32, count: ^u32) -> bool ---
	world_snapshot_size :: proc(world: ^World, out: ^u32) -> bool ---
	world_snapshot :: proc(world: ^World, out: [^]u8, size: u32) -> bool ---
	// false, and nothing changed: not one whole snapshot, or a car or body's slot taken or open otherwise than in it
	world_restore :: proc(world: ^World, source: [^]u8, size: u32) -> bool ---
	world_hash :: proc(world: ^World, out: ^u64) -> bool ---
}
