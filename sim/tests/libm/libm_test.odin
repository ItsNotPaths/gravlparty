package tests

import "core:strconv"
import "core:strings"
import "core:testing"
import "../../libm"

// musl 1.2.5's own answers: "function input input output" in hex bits, the second input unused by one argument
// functions. Edges (0, -0, subnormals, the largest, inf, NaN, the branch limits) in pairs, then random values. sin and
// cos are the world's, whose Zig port tests against them too.
VECTORS :: #load("musl_vectors.txt", string) + #load("../../world/tests/musl_sine_cosine.txt", string)

@(test)
every_function_gives_musls_bits :: proc(test: ^testing.T) {
	lines := VECTORS
	count := 0
	for line in strings.split_lines_iterator(&lines) {
		fields := strings.fields(line, context.temp_allocator)
		if !testing.expectf(test, len(fields) == 4, "malformed vector line %q", line) do continue
		first, _ := strconv.parse_u64_of_base(fields[1], 16)
		second, _ := strconv.parse_u64_of_base(fields[2], 16)
		want, _ := strconv.parse_u64_of_base(fields[3], 16)
		got, wide, known := run(fields[0], first, second)
		if !testing.expectf(test, known, "no function %q", fields[0]) do continue
		testing.expectf(test, same(got, want, wide), "%s %s %s: got %x, musl %x", fields[0], fields[1], fields[2], got, want)
		count += 1
	}
	testing.expect(test, count > 4000)
}

// NaN payloads follow the platform, so any NaN matches any NaN
@(private = "file")
same :: proc(got, want: u64, wide: bool) -> bool {
	if got == want do return true
	if wide do return got & 0x7fffffffffffffff > 0x7ff0000000000000 && want & 0x7fffffffffffffff > 0x7ff0000000000000
	return got & 0x7fffffff > 0x7f800000 && want & 0x7fffffff > 0x7f800000
}

@(private = "file")
run :: proc(name: string, first, second: u64) -> (result: u64, wide: bool, known: bool) {
	narrow_first, narrow_second := transmute(f32)u32(first), transmute(f32)u32(second)
	wide_first, wide_second := transmute(f64)first, transmute(f64)second
	switch name {
	case "sin_f32":
		return u64(transmute(u32)libm.sin_f32(narrow_first)), false, true
	case "cos_f32":
		return u64(transmute(u32)libm.cos_f32(narrow_first)), false, true
	case "exp_f32":
		return u64(transmute(u32)libm.exp_f32(narrow_first)), false, true
	case "atan_f32":
		return u64(transmute(u32)libm.atan_f32(narrow_first)), false, true
	case "pow_f32":
		return u64(transmute(u32)libm.pow_f32(narrow_first, narrow_second)), false, true
	case "atan2_f32":
		return u64(transmute(u32)libm.atan2_f32(narrow_first, narrow_second)), false, true
	case "sin_f64":
		return transmute(u64)libm.sin_f64(wide_first), true, true
	case "cos_f64":
		return transmute(u64)libm.cos_f64(wide_first), true, true
	case "exp_f64":
		return transmute(u64)libm.exp_f64(wide_first), true, true
	case "atan_f64":
		return transmute(u64)libm.atan_f64(wide_first), true, true
	case "pow_f64":
		return transmute(u64)libm.pow_f64(wide_first, wide_second), true, true
	case "atan2_f64":
		return transmute(u64)libm.atan2_f64(wide_first, wide_second), true, true
	}
	return 0, false, false
}
