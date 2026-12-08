package tests

import "core:testing"
import sim "../../rbr"

// a straight road along x, a control point every 2 m
straight_route :: proc() -> [11]sim.Route_Point {
	line: [11]sim.Route_Point
	for &point, index in line {
		point = {position = {2 * sim.Real(index), 0, 0}, direction = {2, 0, 0}, distance = 2 * sim.Real(index)}
	}
	return line
}

@(test)
route_stays_on_the_road_past_its_ends :: proc(test: ^testing.T) {
	line := straight_route()
	testing.expect_value(test, sim.route_distance(line[:], 3.5), 7)
	testing.expect_value(test, sim.route_distance(line[:], 12), 20)
	testing.expect_value(test, sim.route_distance(line[:], -0.5), 0)
	testing.expect_value(test, sim.route_position(line[:], 12), [3]sim.Real{20, 0, 0})
	testing.expect_value(test, sim.route_position(line[:], -0.5), [3]sim.Real{0, 0, 0})
}

@(test)
nearest_progress_finds_the_car_beside_the_road :: proc(test: ^testing.T) {
	line := straight_route()
	testing.expect(test, abs(sim.nearest_progress(line[:], {7.3, 1, 0}, 3) - 3.65) < 0.01)
	// just behind a control point the search steps back a segment
	testing.expect(test, abs(sim.nearest_progress(line[:], {5.9, -1, 0}, 3) - 2.95) < 0.01)
}

@(test)
progress_at_distance_undoes_route_distance :: proc(test: ^testing.T) {
	route := []sim.Route_Point{{distance = 0}, {distance = 18}, {distance = 44}, {distance = 63.5}}
	for distance in ([]sim.Real{0, 9, 18, 30, 63.5}) {
		back := sim.route_distance(route, sim.progress_at_distance(route, distance))
		testing.expectf(test, close(back, distance), "%v came back as %v", distance, back)
	}
	testing.expect_value(test, sim.progress_at_distance(route, -5), 0)
	testing.expect_value(test, sim.progress_at_distance(route, 100), 3)
}
