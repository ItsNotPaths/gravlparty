package sim

import "core:math/linalg"

// (hole stage :tags (physics world) :sev unchecked) route spline, stage clock and stuck sampling, ported; the brake walls are bounds quads (triggers.odin); the go comes 15 s after the world starts unless the host sets it; ledger: ledger/stage.txt

// The road's centre line as control points one progress unit apart. A progress is the index of the control point
// at or behind the car plus the Hermite parameter into the next segment. The level gives at least 2 points.
Route_Point :: struct {
	position:  [3]f32,
	direction: [3]f32, // Hermite tangent, per progress unit
	distance:  f32, // m along the road (guess: metres)
}

// The original read past the last point, gave the first point's distance outside the spline and ran a progress
// just below 0 backwards off the curve.
route_segment :: proc(route: []Route_Point, progress: f32) -> (index: int, along: f32) {
	clamped := clamp(progress, 0, f32(len(route) - 1))
	index = min(int(clamped), len(route) - 2)
	along = clamped - f32(index)
	return
}

hermite :: proc(from, to: Route_Point, along: f32) -> [3]f32 {
	cubic := 2 * from.position - 2 * to.position + from.direction + to.direction
	square := -3 * from.position + 3 * to.position - 2 * from.direction - to.direction
	return from.position + along * (from.direction + along * (square + along * cubic))
}

route_position :: proc(route: []Route_Point, progress: f32) -> [3]f32 {
	index, along := route_segment(route, progress)
	return hermite(route[index], route[index + 1], along)
}

route_direction :: proc(route: []Route_Point, progress: f32) -> [3]f32 {
	index, along := route_segment(route, progress)
	return route[index].direction + (route[index + 1].direction - route[index].direction) * along
}

route_distance :: proc(route: []Route_Point, progress: f32) -> f32 {
	index, along := route_segment(route, progress)
	return route[index].distance + (route[index + 1].distance - route[index].distance) * along
}

// The progress at a distance along the road, the inverse of route_distance; clamped to the route's ends.
progress_at_distance :: proc(route: []Route_Point, distance: f32) -> f32 {
	for index in 0 ..< len(route) - 1 {
		from, to := route[index].distance, route[index + 1].distance
		if distance < to || index == len(route) - 2 do return f32(index) + clamp((distance - from) / (to - from), 0, 1)
	}
	return 0
}

NEAREST_REACH_FROM :: 6.0 // m from its last point before the search looks past the neighbours
NEAREST_REACH_SPACING :: 2.0 // m per control point the search widens by; guess: points are about that far apart
NEAREST_TOLERANCE :: 0.01 // of the tangent along the miss
NEAREST_TRIES :: 10

// The progress nearest a point, searched around the last one: the nearest control point, then halving the segment.
nearest_progress :: proc(route: []Route_Point, position: [3]f32, last: f32) -> f32 {
	stray := linalg.length(route_position(route, last) - position)
	reach := max(1, int((stray - NEAREST_REACH_FROM) / NEAREST_REACH_SPACING))
	centre := int(clamp(last, 0, f32(len(route) - 1)))
	best := max(centre - reach, 0)
	for index in best + 1 ..= min(centre + reach, len(route) - 1) {
		if linalg.length2(route[index].position - position) < linalg.length2(route[best].position - position) do best = index
	}
	behind := best > 0 && linalg.dot(route[best].direction, position - route[best].position) < 0
	if best == len(route) - 1 || behind do best -= 1

	from, to := route[best], route[best + 1]
	low, high, middle: f32 = 0, 1, 0
	for _ in 0 ..< NEAREST_TRIES {
		middle = (low + high) / 2
		direction := from.direction + (to.direction - from.direction) * middle
		ahead := linalg.dot(direction, position - hermite(from, to, middle))
		if abs(ahead) <= NEAREST_TOLERANCE do break
		if ahead > 0 do low = middle
		else do high = middle
	}
	return f32(best) + middle
}

MAX_SPLITS :: 16 // the original dropped split lines past this many

// The stage's timing lines, m along the route spline.
Stage_Lines :: struct {
	start:       f32,
	finish:      f32,
	splits:      [MAX_SPLITS]f32,
	split_count: int,
}

Stage_Phase :: enum {
	Waiting,
	Running,
	Finished,
}

// Times are s on the world clock.
Stage_Clock :: struct {
	go:            f64, // when the start is given
	phase:         Stage_Phase,
	false_start:   bool,
	start_time:    f64,
	split_times:   [MAX_SPLITS]f64,
	splits_passed: int,
	finish_time:   f64,
	last_distance: f32,
}

Stage_Start :: struct {
	false_start: bool,
	from_go:     f32, // s, negative before the go
}
Stage_Split :: struct {
	index: int,
	time:  f32, // s since the start
}
Stage_Finish :: struct {
	time: f32, // s since the start
}
Stage_Event :: union {
	Stage_Start,
	Stage_Split,
	Stage_Finish,
}

// s from the world's start to the go: the original's world clock started at 11:59:45 and a stage at noon
COUNTDOWN :: 15.0

rest_stage_clock :: proc() -> Stage_Clock {
	return {go = COUNTDOWN}
}

JUMP_START_WINDOW :: 1.5 // s before the go in which rolling counts as a start
JUMP_START_SPEED :: 0.5 // m/s along the road

// After the car moves, with its distance along the road. At most one line per step. The clock starts at the go
// wherever the car is; crossing the start line or rolling in the last moments before it is a false start that
// starts the clock there and then.
tick_stage :: proc(lines: Stage_Lines, clock: ^Stage_Clock, distance: f32, now: f64, step: f32) -> Stage_Event {
	defer clock.last_distance = distance
	switch clock.phase {
	case .Waiting:
		from_go := f32(now - clock.go)
		rolling := from_go > -JUMP_START_WINDOW && (distance - clock.last_distance) / step > JUMP_START_SPEED
		if from_go < 0 && distance < lines.start && !rolling do return nil
		clock.phase = .Running
		clock.start_time = now
		clock.false_start = from_go < 0
		return Stage_Start{false_start = clock.false_start, from_go = from_go}
	case .Running:
		if clock.splits_passed < lines.split_count {
			if distance < lines.splits[clock.splits_passed] do return nil
			clock.split_times[clock.splits_passed] = now
			clock.splits_passed += 1
			return Stage_Split{index = clock.splits_passed - 1, time = f32(now - clock.start_time)}
		}
		if distance < lines.finish do return nil
		clock.phase = .Finished
		clock.finish_time = now
		return Stage_Finish{time = f32(now - clock.start_time)}
	case .Finished:
	}
	return nil
}

// s since the start; before it, negative to the go.
stage_time :: proc(clock: Stage_Clock, now: f64) -> f32 {
	switch clock.phase {
	case .Waiting:
		return f32(now - clock.go)
	case .Running:
		return f32(now - clock.start_time)
	case .Finished:
		return f32(clock.finish_time - clock.start_time)
	}
	return 0
}

STUCK_SAMPLE_STEPS :: 100
STUCK_DISTANCE :: 4.0 // m along the road, either way, a car must cover between samples not to count as stuck

Stuck_Sampler :: struct {
	steps:         int,
	last_distance: f32,
	count:         int, // samples in a row the car moved less
}

// Samples while the clock runs, every STUCK_SAMPLE_STEPS steps; nil between samples. The original kept sampling
// after the finish, where the distance it read stood still.
sample_stuck :: proc(sampler: ^Stuck_Sampler, clock: Stage_Clock, distance: f32) -> Maybe(int) {
	if clock.phase != .Running do return nil
	sampler.steps += 1
	if sampler.steps % STUCK_SAMPLE_STEPS != 0 do return nil
	moved := abs(distance - sampler.last_distance)
	sampler.last_distance = distance
	sampler.count = sampler.count + 1 if moved < STUCK_DISTANCE else 0
	return sampler.count
}
