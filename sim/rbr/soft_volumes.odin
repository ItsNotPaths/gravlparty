package sim

import "core:math/linalg"

// (hole soft-volumes :tags (physics world) :sev unchecked :needs (prop-bodies)) the stage's soft boxes and spheres (snow walls, bushes, the spectator areas) against the car's probe box every step, at most 8 touches. A box touch pushes at a point between the two centres, by how near the centres are; a sphere only drags; every touch drags against the touch point's own velocity, and both act at that point, so they turn the car too. A spectator area the car enters is reported and the host decides (the original froze the car and put it back on the road after 0.5 s)

// m along the car's x, y and z from its centre of gravity: the original's one probe box for every car
// (hole car-tunables :tags (physics vehicle) :sev tune :needs (car-dataset)) move to the car's data
SOFT_PROBE_HALF_SIZES :: [3]f32{1, 2.2, 0.75}
SOFT_PUSH :: 5000 // N at full weight
SOFT_DRAG :: 50 // N per m/s of the touch point
SOFT_DRAG_SPEED :: 10 // m/s, faster counts as this
MOST_SOFT_TOUCHES :: 8 // per step

// A volume only the car meets, and only softly.
Soft_Volume :: struct {
	shape:      Soft_Shape,
	spectators: bool, // a spectator area: entering it is reported
}

Soft_Box :: struct {
	centre:     [3]f32, // world
	axes:       [3][3]f32, // unit, world
	half_sizes: [3]f32, // m along each axis
}
Soft_Sphere :: struct {
	centre: [3]f32,
	radius: f32,
}
Soft_Shape :: union #no_nil {
	Soft_Box,
	Soft_Sphere,
}

// The volume seen from above, as far as it reaches.
soft_volume_box :: proc(volume: Soft_Volume) -> [2][2]f32 {
	switch shape in volume.shape {
	case Soft_Box:
		reach := box_reach_from_above(shape)
		return {shape.centre.xy - reach, shape.centre.xy + reach}
	case Soft_Sphere:
		return {shape.centre.xy - shape.radius, shape.centre.xy + shape.radius}
	}
	return {}
}

// The push and drag of the soft volumes the car's probe box touches, at their touch points; a spectator area it enters
// is reported.
soft_push :: proc(level: Level, state: ^Car_State, events: ^Events) -> (force, torque: [3]f32) {
	if len(level.soft_volumes) == 0 do return
	body := state.body
	probe := Soft_Box {
		centre     = body.position,
		axes       = {
			linalg.quaternion_mul_vector3(body.orientation, [3]f32{1, 0, 0}),
			linalg.quaternion_mul_vector3(body.orientation, [3]f32{0, 1, 0}),
			linalg.quaternion_mul_vector3(body.orientation, [3]f32{0, 0, 1}),
		},
		half_sizes = SOFT_PROBE_HALF_SIZES,
	}
	// departure: the original searched only the grid cells at the probe's centre, so a volume filed elsewhere that
	// reached into the probe was missed
	reach := box_reach_from_above(probe)
	search := [2][2]f32{probe.centre.xy - reach, probe.centre.xy + reach}
	grid := level.soft_grid
	first, last, overlaps := grid_cells(grid, search)
	entered: Maybe(int)
	in_spectator_area := false
	touches := 0
	cells: for row in first.y ..= last.y {
		if !overlaps do break
		for column in first.x ..= last.x {
			cell := row * grid.columns + column
			for entry in grid.entries[grid.starts[cell]:grid.starts[cell + 1]] {
				if touches == MOST_SOFT_TOUCHES do break cells
				volume := level.soft_volumes[entry]
				if !first_cell(grid, soft_volume_box(volume), first, row, column) do continue
				touch := soft_touch(probe, volume.shape) or_continue
				touches += 1
				push := touch.push
				velocity := point_velocity(body, touch.point)
				speed := linalg.length(velocity)
				if speed > 1e-4 do push -= SOFT_DRAG * min(speed, SOFT_DRAG_SPEED) * min(5 * touch.fraction, 1) * velocity / speed
				force += push
				torque += linalg.cross(touch.point - body.position, push)
				if !volume.spectators do continue
				in_spectator_area = true
				if entered == nil do entered = int(entry)
			}
		}
	}
	if volume, has := entered.?; has && !state.in_spectator_area do report(events, Spectator_Area_Entered{volume})
	state.in_spectator_area = in_spectator_area
	return
}

@(private = "file")
Soft_Touch :: struct {
	point:    [3]f32, // world, where the forces act
	fraction: f32, // how near, 0 to 1
	push:     [3]f32, // N, world
}

@(private = "file")
soft_touch :: proc(probe: Soft_Box, shape: Soft_Shape) -> (touch: Soft_Touch, touches: bool) {
	switch volume in shape {
	case Soft_Box:
		boxes_overlap(probe, volume) or_return
		// by how near the centres are against the two boxes' reach, not by any depth
		reach := linalg.length(probe.half_sizes + volume.half_sizes)
		touch.fraction = reach > 0 ? 1 - min(linalg.length(volume.centre - probe.centre) / reach, 1) : 0.5
		touch.point = probe.centre + touch.fraction * (volume.centre - probe.centre)
		weight := 4 * probe.half_sizes.x * probe.half_sizes.y * probe.half_sizes.z * touch.fraction
		// the original took the touch point less the box's centre: the same way unless the centres meet
		touch.push = clamp(0.5 * weight, 0, 1) * SOFT_PUSH * unit_or_up(probe.centre - volume.centre)
	case Soft_Sphere:
		// the probe grown by the radius, without rounded corners; no push, only the drag. How near is the nearest
		// axis's share: the original took the largest, so a bush level with the car on one axis was fully deep however
		// far off it sat on the others
		offset := volume.centre - probe.centre
		along: [3]f32
		deep := true
		farthest := 0
		touch.fraction = 1
		for axis, index in probe.axes {
			along[index] = abs(linalg.dot(offset, axis))
			room := probe.half_sizes[index] + volume.radius
			if along[index] >= room do return
			deep &&= probe.half_sizes[index] - along[index] > volume.radius
			touch.fraction = min(touch.fraction, 1 - along[index] / room)
			if along[index] > along[farthest] do farthest = index
		}
		if deep {
			touch.fraction = 1
			touch.point = volume.centre
		} else {
			touch.point = probe.centre + unit_or_up(offset) * probe.half_sizes[farthest]
		}
	}
	return touch, true
}

@(private = "file")
unit_or_up :: proc(direction: [3]f32) -> [3]f32 {
	length := linalg.length(direction)
	return length > 1e-6 ? direction / length : {0, 0, 1}
}

// Separating axes: both boxes' faces, then the crossings of their axes unless two of them run parallel.
@(private = "file")
boxes_overlap :: proc(probe, other: Soft_Box) -> bool {
	apart :: proc(probe, other: Soft_Box, axis: [3]f32) -> bool {
		return abs(linalg.dot(other.centre - probe.centre, axis)) > reach_along(probe, axis) + reach_along(other, axis)
	}
	for axis in probe.axes do if apart(probe, other, axis) do return false
	for axis in other.axes do if apart(probe, other, axis) do return false
	parallel := false
	for one in probe.axes do for two in other.axes do parallel ||= abs(linalg.dot(one, two)) > 0.999999
	if parallel do return true
	for one in probe.axes do for two in other.axes do if apart(probe, other, linalg.normalize(linalg.cross(one, two))) do return false
	return true
}

@(private = "file")
reach_along :: proc(box: Soft_Box, axis: [3]f32) -> (reach: f32) {
	for direction, index in box.axes do reach += box.half_sizes[index] * abs(linalg.dot(direction, axis))
	return
}

@(private = "file")
box_reach_from_above :: proc(box: Soft_Box) -> (reach: [2]f32) {
	for direction, index in box.axes do reach += box.half_sizes[index] * linalg.abs(direction.xy)
	return
}
