package sim

import "core:math/linalg"

// (hole stage :tags (physics world) :sev unchecked) route spline and progress, ported; the stage clock and stuck sampling are rbr-native's host; the brake walls are bounds quads (triggers.odin); ledger: ledger/stage.txt

// The road's centre line as control points one progress unit apart. A progress is the index of the control point
// at or behind the car plus the Hermite parameter into the next segment. The level gives at least 2 points.
Route_Point :: struct {
	position:  [3]Real,
	direction: [3]Real, // Hermite tangent, per progress unit
	distance:  Real, // m along the road (guess: metres)
}

// The original read past the last point, gave the first point's distance outside the spline and ran a progress
// just below 0 backwards off the curve.
route_segment :: proc(route: []Route_Point, progress: Real) -> (index: int, along: Real) {
	clamped := clamp(progress, 0, Real(len(route) - 1))
	index = min(int(clamped), len(route) - 2)
	along = clamped - Real(index)
	return
}

hermite :: proc(from, to: Route_Point, along: Real) -> [3]Real {
	cubic := 2 * from.position - 2 * to.position + from.direction + to.direction
	square := -3 * from.position + 3 * to.position - 2 * from.direction - to.direction
	return from.position + along * (from.direction + along * (square + along * cubic))
}

route_position :: proc(route: []Route_Point, progress: Real) -> [3]Real {
	index, along := route_segment(route, progress)
	return hermite(route[index], route[index + 1], along)
}

route_direction :: proc(route: []Route_Point, progress: Real) -> [3]Real {
	index, along := route_segment(route, progress)
	return route[index].direction + (route[index + 1].direction - route[index].direction) * along
}

route_distance :: proc(route: []Route_Point, progress: Real) -> Real {
	index, along := route_segment(route, progress)
	return route[index].distance + (route[index + 1].distance - route[index].distance) * along
}

// The progress at a distance along the road, the inverse of route_distance; clamped to the route's ends.
progress_at_distance :: proc(route: []Route_Point, distance: Real) -> Real {
	for index in 0 ..< len(route) - 1 {
		from, to := route[index].distance, route[index + 1].distance
		if distance < to || index == len(route) - 2 do return Real(index) + clamp((distance - from) / (to - from), 0, 1)
	}
	return 0
}

NEAREST_REACH_FROM :: 6.0 // m from its last point before the search looks past the neighbours
NEAREST_REACH_SPACING :: 2.0 // m per control point the search widens by; guess: points are about that far apart
NEAREST_TOLERANCE :: 0.01 // of the tangent along the miss
NEAREST_TRIES :: 10

// The progress nearest a point, searched around the last one: the nearest control point, then halving the segment.
nearest_progress :: proc(route: []Route_Point, position: [3]Real, last: Real) -> Real {
	stray := linalg.length(route_position(route, last) - position)
	reach := max(1, int((stray - NEAREST_REACH_FROM) / NEAREST_REACH_SPACING))
	centre := int(clamp(last, 0, Real(len(route) - 1)))
	best := max(centre - reach, 0)
	for index in best + 1 ..= min(centre + reach, len(route) - 1) {
		if linalg.length2(route[index].position - position) < linalg.length2(route[best].position - position) do best = index
	}
	behind := best > 0 && linalg.dot(route[best].direction, position - route[best].position) < 0
	if best == len(route) - 1 || behind do best -= 1

	from, to := route[best], route[best + 1]
	low, high, middle: Real = 0, 1, 0
	for _ in 0 ..< NEAREST_TRIES {
		middle = (low + high) / 2
		direction := from.direction + (to.direction - from.direction) * middle
		ahead := linalg.dot(direction, position - hermite(from, to, middle))
		if abs(ahead) <= NEAREST_TOLERANCE do break
		if ahead > 0 do low = middle
		else do high = middle
	}
	return Real(best) + middle
}

MAX_SPLITS :: 16 // the original dropped split lines past this many

// The stage's timing lines, m along the route spline.
Stage_Lines :: struct {
	start:       Real,
	finish:      Real,
	splits:      [MAX_SPLITS]Real,
	split_count: int,
}
