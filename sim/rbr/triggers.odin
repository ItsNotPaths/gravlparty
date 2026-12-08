package sim

import "core:math/linalg"

// (hole triggers :tags (physics world) :sev unchecked :needs (prop-bodies)) the level's trigger volumes (boxes and spheres) and bounds quads against the car's box every step, at most 8 of each. The step reports the car starting to overlap one and the host decides what follows (the original froze the car in a spectator area and put it back on the road after 0.5 s; its brake walls were solid). A trigger may also push and drag the car softly (snow walls, bushes): a touch pushes out from the volume's centre by how near the centres are, and drags against the touch point's own velocity; both act at the touch point, so they turn the car too

SOFT_DRAG_SPEED :: 10 // m/s, faster counts as this
MOST_OVERLAPS :: 8 // triggers, and bounds quads, the car meets in a step; past them a step neither pushes nor reports

Oriented_Box :: struct {
	centre:     [3]Real, // world
	axes:       [3][3]Real, // unit, world
	half_sizes: [3]Real, // m along each axis
}

// A volume the car only meets: it is reported, and it may push and drag the car softly.
Trigger :: struct {
	shape: Trigger_Shape,
	soft:  Maybe(Soft_Push),
	name:  string, // the host's, to tell what an entry means; the step never reads it
}

Trigger_Sphere :: struct {
	centre: [3]Real,
	radius: Real,
}
Trigger_Shape :: union #no_nil {
	Oriented_Box,
	Trigger_Sphere,
}

Soft_Push :: struct {
	push: Real, // N at full weight, out from the volume's centre
	drag: Real, // N per m/s of the touch point
}

// An area seen from above, reaching up and down without end.
Bounds_Quad :: struct {
	corners: [4][2]Real, // round the quad, either way; a wall is a line, its ends twice: from, to, to, from
	name:    string, // the host's
}

// What the car overlapped at the last step, by index.
Overlaps :: struct {
	list:  [MOST_OVERLAPS]u32,
	count: int,
}

// The hull's box, which the triggers and bounds meet. Departure: the original met them with one box for every car,
// 2 x 4.4 x 1.5 m at the centre of gravity.
hull_box :: proc(hull: Hull, body: Body_State) -> (box: Oriented_Box) {
	low, high: [3]Real // the centre of gravity is inside the car
	for point in hull.points do low, high = linalg.min(low, point), linalg.max(high, point)
	box.centre = body.position + linalg.quaternion_mul_vector3(body.orientation, (low + high) / 2)
	box.half_sizes = (high - low) / 2
	for &axis, index in box.axes {
		unit: [3]Real
		unit[index] = 1
		axis = linalg.quaternion_mul_vector3(body.orientation, unit)
	}
	return
}

// The trigger seen from above, as far as it reaches.
trigger_box :: proc(trigger: Trigger) -> [2][2]Real {
	switch shape in trigger.shape {
	case Oriented_Box:
		reach := box_reach_from_above(shape)
		return {shape.centre.xy - reach, shape.centre.xy + reach}
	case Trigger_Sphere:
		return {shape.centre.xy - shape.radius, shape.centre.xy + shape.radius}
	}
	return {}
}

bounds_box :: proc(quad: Bounds_Quad) -> [2][2]Real {
	corner := quad.corners
	return {linalg.min(linalg.min(corner[0], corner[1]), linalg.min(corner[2], corner[3])), linalg.max(linalg.max(corner[0], corner[1]), linalg.max(corner[2], corner[3]))}
}

// The push and drag of the soft triggers the car's box touches, at their touch points; each trigger it starts to
// overlap is reported.
touch_triggers :: proc(level: Level, seat: int, hull: Hull, state: ^Car_State, events: ^Events) -> (force, torque: [3]Real) {
	car := hull_box(hull, state.body)
	now := overlapped(level, level.trigger_grid, car, trigger_overlaps)
	for entry in now.list[:now.count] {
		trigger := level.triggers[entry]
		soft := trigger.soft.? or_continue
		touch, _ := soft_touch(car, trigger.shape)
		push := clamp(0.5 * 4 * car.half_sizes.x * car.half_sizes.y * car.half_sizes.z * touch.fraction, 0, 1) * soft.push * unit_or_up(car.centre - shape_centre(trigger.shape))
		velocity := point_velocity(state.body, touch.point)
		speed := linalg.length(velocity)
		if speed > 1e-4 do push -= soft.drag * min(speed, SOFT_DRAG_SPEED) * min(5 * touch.fraction, 1) * velocity / speed
		force += push
		torque += linalg.cross(touch.point - state.body.position, push)
	}
	entered := note_entries(&state.triggers_overlapped, now)
	for entry in entered.list[:entered.count] do report(events, Trigger_Entered{seat, int(entry)})
	return
}

// Reports each bounds quad the car's box starts to overlap.
touch_bounds :: proc(level: Level, seat: int, hull: Hull, state: ^Car_State, events: ^Events) {
	now := overlapped(level, level.bounds_grid, hull_box(hull, state.body), bounds_overlaps)
	entered := note_entries(&state.bounds_overlapped, now)
	for entry in entered.list[:entered.count] do report(events, Bounds_Entered{seat, int(entry)})
}

// What the car's box overlaps among the grid's entries, in the grid's order. Departure: the original searched only
// the cells at the car's centre, so a volume filed elsewhere that reached into the car was missed.
@(private = "file")
overlapped :: proc(level: Level, grid: Box_Grid, car: Oriented_Box, overlaps: proc(level: Level, entry: u32, car: Oriented_Box) -> bool) -> (found: Overlaps) {
	reach := box_reach_from_above(car)
	first, last, inside := grid_cells(grid, {car.centre.xy - reach, car.centre.xy + reach})
	if !inside do return
	for row in first.y ..= last.y {
		for column in first.x ..= last.x {
			cell := row * grid.columns + column
			for entry in grid.entries[grid.starts[cell]:grid.starts[cell + 1]] {
				if found.count == MOST_OVERLAPS do return
				if holds(found, entry) || !overlaps(level, entry, car) do continue
				found.list[found.count] = entry
				found.count += 1
			}
		}
	}
	return
}

@(private = "file")
trigger_overlaps :: proc(level: Level, entry: u32, car: Oriented_Box) -> bool {
	_, touches := soft_touch(car, level.triggers[entry].shape)
	return touches
}

// Seen from above, by separating axes: the quad's edges and the box's outline, whose edges run along its axes.
@(private = "file")
bounds_overlaps :: proc(level: Level, entry: u32, car: Oriented_Box) -> bool {
	quad := level.bounds[entry].corners
	corners: [8][2]Real
	for &corner, index in corners {
		point := car.centre
		for axis, which in car.axes do point += axis * car.half_sizes[which] * (index >> uint(which) & 1 == 1 ? 1 : -1)
		corner = point.xy
	}
	across: [7][2]Real
	for index in 0 ..< 4 {
		edge := quad[(index + 1) % 4] - quad[index]
		across[index] = {-edge.y, edge.x}
	}
	for axis, index in car.axes do across[4 + index] = {-axis.y, axis.x}
	for direction in across {
		quad_low, quad_high := max(Real), min(Real)
		for corner in quad do quad_low, quad_high = min(quad_low, linalg.dot(corner, direction)), max(quad_high, linalg.dot(corner, direction))
		car_low, car_high := max(Real), min(Real)
		for corner in corners do car_low, car_high = min(car_low, linalg.dot(corner, direction)), max(car_high, linalg.dot(corner, direction))
		if quad_high < car_low || car_high < quad_low do return false
	}
	return true
}

// The ones in now that were not overlapped at the last step; now becomes the last.
@(private = "file")
note_entries :: proc(last: ^Overlaps, now: Overlaps) -> (entered: Overlaps) {
	now := now
	for entry in now.list[:now.count] {
		if holds(last^, entry) do continue
		entered.list[entered.count] = entry
		entered.count += 1
	}
	last^ = now
	return
}

@(private = "file")
holds :: proc(overlaps: Overlaps, entry: u32) -> bool {
	overlaps := overlaps
	for held in overlaps.list[:overlaps.count] do if held == entry do return true
	return false
}

@(private = "file")
Soft_Touch :: struct {
	point:    [3]Real, // world, where the forces act
	fraction: Real, // how near, 0 to 1
}

@(private = "file")
soft_touch :: proc(car: Oriented_Box, shape: Trigger_Shape) -> (touch: Soft_Touch, touches: bool) {
	switch volume in shape {
	case Oriented_Box:
		boxes_overlap(car, volume) or_return
		// by how near the centres are against the two boxes' reach, not by any depth
		reach := linalg.length(car.half_sizes + volume.half_sizes)
		touch.fraction = reach > 0 ? 1 - min(linalg.length(volume.centre - car.centre) / reach, 1) : 0.5
		touch.point = car.centre + touch.fraction * (volume.centre - car.centre)
	case Trigger_Sphere:
		// the car's box grown by the radius, without rounded corners. How near is the nearest axis's share: the
		// original took the largest, so a bush level with the car on one axis was fully deep however far off it sat on
		// the others
		offset := volume.centre - car.centre
		along: [3]Real
		deep := true
		farthest := 0
		touch.fraction = 1
		for axis, index in car.axes {
			along[index] = abs(linalg.dot(offset, axis))
			room := car.half_sizes[index] + volume.radius
			if along[index] >= room do return
			deep &&= car.half_sizes[index] - along[index] > volume.radius
			touch.fraction = min(touch.fraction, 1 - along[index] / room)
			if along[index] > along[farthest] do farthest = index
		}
		if deep {
			touch.fraction = 1
			touch.point = volume.centre
		} else {
			touch.point = car.centre + unit_or_up(offset) * car.half_sizes[farthest]
		}
	}
	return touch, true
}

@(private = "file")
shape_centre :: proc(shape: Trigger_Shape) -> [3]Real {
	switch volume in shape {
	case Oriented_Box:
		return volume.centre
	case Trigger_Sphere:
		return volume.centre
	}
	return {}
}

@(private = "file")
unit_or_up :: proc(direction: [3]Real) -> [3]Real {
	length := linalg.length(direction)
	return length > 1e-6 ? direction / length : {0, 0, 1}
}

// Separating axes: both boxes' faces, then the crossings of their axes unless two of them run parallel.
@(private = "file")
boxes_overlap :: proc(car, other: Oriented_Box) -> bool {
	apart :: proc(car, other: Oriented_Box, axis: [3]Real) -> bool {
		return abs(linalg.dot(other.centre - car.centre, axis)) > reach_along(car, axis) + reach_along(other, axis)
	}
	for axis in car.axes do if apart(car, other, axis) do return false
	for axis in other.axes do if apart(car, other, axis) do return false
	parallel := false
	for one in car.axes do for two in other.axes do parallel ||= abs(linalg.dot(one, two)) > 0.999999
	if parallel do return true
	for one in car.axes do for two in other.axes do if apart(car, other, linalg.normalize(linalg.cross(one, two))) do return false
	return true
}

@(private = "file")
reach_along :: proc(box: Oriented_Box, axis: [3]Real) -> (reach: Real) {
	for direction, index in box.axes do reach += box.half_sizes[index] * abs(linalg.dot(direction, axis))
	return
}

@(private = "file")
box_reach_from_above :: proc(box: Oriented_Box) -> (reach: [2]Real) {
	for direction, index in box.axes do reach += box.half_sizes[index] * linalg.abs(direction.xy)
	return
}
