package sim

// (hole prop-bodies :tags (physics world) :sev missing-system :needs (car-hull)) props that move: cones, signs, fences, logs, concrete pigs, as gravlparty's world holds them (world_contacts.odin): each rests where the stage put it, static to the car, until a hit wakes it into a slot; awake it falls, meets the ground, the car and the other props, and sleeps again by its body's rule where it settled. The wheels ride on props as on the ground, all but cones and signs (the original's wheel dropped those hits); those are loose, out of rollback: the car knocks them away and they never push or damage it. A hit on a prop that stays asleep damages the car as one on the ground. One that falls 50 m under the ground's lowest corner is lost, gone, its slot freed (ours: the world's rule). The original's own pass is archived at f4cc706

// How a kind of prop moves.
Prop_Body :: struct {
	body:        Body,
	sleep:       Maybe(Sleep_Rule),
	wheels_pass: bool, // a wheel goes through it, as through a cone
}

// A body sleeps once both speeds stay under these for the delay while it rests on something nothing moves: a prop,
// or a part torn off the car.
Sleep_Rule :: struct {
	delay:         f32, // s
	speed:         f32, // m/s
	angular_speed: f32, // rad/s
}

// A prop's shape in its own frame, unscaled: a convex hull of one surface.
Prop_Shape :: struct {
	hull:     Hull,
	material: u8, // into Level.materials
}

// A prop where the stage puts it.
Level_Prop :: struct {
	shape:  int, // into Level.prop_shapes
	body:   int, // into Level.prop_bodies
	rest:   Body_Pose,
	scale:  [3]f32, // never mirrored
	handle: u32, // the render object that moves with it
}
