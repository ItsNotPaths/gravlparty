package libm

import "core:math"

// Angle reduction: angle = quadrant pi/2 + remainder, remainder in [-pi/4, pi/4]. The callers take inf and NaN first.

@(private = "file")
TO_INTEGER :: 0h4338000000000000 // 1.5 / epsilon: adding and taking it away rounds to an integer
@(private = "file")
INVERSE_HALF_PI :: 0h3FE45F306DC9C883
@(private = "file")
TWO_TO_24 :: 0h4170000000000000
@(private = "file")
TWO_TO_MINUS_24 :: 0h3E70000000000000

reduce_quadrant_f32 :: proc "contextless" (value: f32) -> (quadrant: i32, remainder: f64) {
	QUARTER_PI :: 0h3FE921FB60000000
	HALF_PI_HEAD :: 0h3FF921FB50000000 // 25 bits of pi/2
	HALF_PI_TAIL :: 0h3E5110B4611A6263

	magnitude := bits_f32(value) & 0x7fffffff
	if magnitude < 0x4dc90fdb { 	// |value| < 2^28 pi/2
		wide := f64(value)
		count := wide * INVERSE_HALF_PI + TO_INTEGER - TO_INTEGER
		quadrant = i32(count)
		remainder = wide - count * HALF_PI_HEAD - count * HALF_PI_TAIL
		if remainder < -QUARTER_PI {
			quadrant -= 1
			count -= 1
			remainder = wide - count * HALF_PI_HEAD - count * HALF_PI_TAIL
		} else if remainder > QUARTER_PI {
			quadrant += 1
			count += 1
			remainder = wide - count * HALF_PI_HEAD - count * HALF_PI_TAIL
		}
		return
	}

	exponent := int(magnitude >> 23) - (0x7f + 23)
	digits := [3]f64{f64(from_bits_f32(magnitude - u32(exponent) << 23)), 0, 0}
	reduction := reduce_large(digits, 1, exponent, 3)
	remainder = 0
	for index := reduction.top; index >= 0; index -= 1 do remainder += reduction.products[index]
	if reduction.above_half do remainder = -remainder
	if bits_f32(value) >> 31 != 0 do return -reduction.quadrant, -remainder
	return reduction.quadrant, remainder
}

// pi/2 in three 33 bit pieces, each with the rest of pi/2 past it
@(private = "file")
HALF_PI_FIRST :: 0h3FF921FB54400000
@(private = "file")
HALF_PI_FIRST_TAIL :: 0h3DD0B4611A626331
@(private = "file")
HALF_PI_SECOND :: 0h3DD0B4611A600000
@(private = "file")
HALF_PI_SECOND_TAIL :: 0h3BA3198A2E037073
@(private = "file")
HALF_PI_THIRD :: 0h3BA3198A2E000000
@(private = "file")
HALF_PI_THIRD_TAIL :: 0h397B839A252049C1

// remainder = head + tail
reduce_quadrant_f64 :: proc "contextless" (value: f64) -> (quadrant: i32, head, tail: f64) {
	negative := bits_f64(value) >> 63 != 0
	magnitude := high_word(value) & 0x7fffffff

	// near pi/2, pi, 3pi/2 and 2pi the short form cancels too much
	switch {
	case magnitude <= 0x400f6a7a: // 5 pi/4
		if magnitude & 0xfffff == 0x921fb do return reduce_medium(value, magnitude)
		return reduce_near(value, negative, magnitude <= 0x4002d97c ? 1 : 2) // 3 pi/4
	case magnitude <= 0x401c463b: // 9 pi/4
		if magnitude <= 0x4015fdbc { 	// 7 pi/4
			if magnitude == 0x4012d97c do return reduce_medium(value, magnitude)
			return reduce_near(value, negative, 3)
		}
		if magnitude == 0x401921fb do return reduce_medium(value, magnitude)
		return reduce_near(value, negative, 4)
	case magnitude < 0x413921fb: // 2^20 pi/2
		return reduce_medium(value, magnitude)
	}

	// |value| scaled into [2^23, 2^24), cut into 24 bit digits
	scaled := from_bits_f64(bits_f64(value) & (max(u64) >> 12) | u64(0x3ff + 23) << 52)
	digits: [3]f64
	for index in 0 ..< 2 {
		digits[index] = f64(i32(scaled))
		scaled = (scaled - digits[index]) * TWO_TO_24
	}
	digits[2] = scaled
	digit_count := 3
	for digits[digit_count - 1] == 0 do digit_count -= 1

	reduction := reduce_large(digits, digit_count, int(magnitude >> 20) - (0x3ff + 23), 4)
	sum := 0.0
	for index := reduction.top; index >= 0; index -= 1 do sum += reduction.products[index]
	rest := reduction.products[0] - sum
	for index in 1 ..= reduction.top do rest += reduction.products[index]
	head, tail = sum, rest
	if reduction.above_half {
		head, tail = -head, -tail
	}
	if negative do return -reduction.quadrant, -head, -tail
	return reduction.quadrant, head, tail
}

@(private = "file")
Near_Multiple :: struct {
	head, tail: f64,
}

// multiple times HALF_PI_FIRST and HALF_PI_FIRST_TAIL, each rounded once
@(private = "file", rodata)
near_multiples := [5]Near_Multiple {
	1 = {0h3FF921FB54400000, 0h3DD0B4611A626331},
	2 = {0h400921FB54400000, 0h3DE0B4611A626331},
	3 = {0h4012D97C7F300000, 0h3DE90E91A79394CA},
	4 = {0h401921FB54400000, 0h3DF0B4611A626331},
}

@(private = "file")
reduce_near :: proc "contextless" (value: f64, negative: bool, multiple: i32) -> (quadrant: i32, head, tail: f64) {
	near := near_multiples[multiple]
	if negative {
		rest := value + near.head
		head = rest + near.tail
		tail = (rest - head) + near.tail
		return -multiple, head, tail
	}
	rest := value - near.head
	head = rest - near.tail
	tail = (rest - head) - near.tail
	return multiple, head, tail
}

@(private = "file")
reduce_medium :: proc "contextless" (value: f64, magnitude: u32) -> (quadrant: i32, head, tail: f64) {
	QUARTER_PI :: 0h3FE921FB54442D18

	count := value * INVERSE_HALF_PI + TO_INTEGER - TO_INTEGER
	quadrant = i32(count)
	rest := value - count * HALF_PI_FIRST
	correction := count * HALF_PI_FIRST_TAIL
	if rest - correction < -QUARTER_PI {
		quadrant -= 1
		count -= 1
		rest = value - count * HALF_PI_FIRST
		correction = count * HALF_PI_FIRST_TAIL
	} else if rest - correction > QUARTER_PI {
		quadrant += 1
		count += 1
		rest = value - count * HALF_PI_FIRST
		correction = count * HALF_PI_FIRST_TAIL
	}
	head = rest - correction

	// a second and third piece when the first cancelled more than 16, then 49 bits
	value_exponent := int(magnitude >> 20)
	if value_exponent - int(bits_f64(head) >> 52 & 0x7ff) > 16 {
		previous := rest
		correction = count * HALF_PI_SECOND
		rest = previous - correction
		correction = count * HALF_PI_SECOND_TAIL - ((previous - rest) - correction)
		head = rest - correction
		if value_exponent - int(bits_f64(head) >> 52 & 0x7ff) > 49 {
			previous = rest
			correction = count * HALF_PI_THIRD
			rest = previous - correction
			correction = count * HALF_PI_THIRD_TAIL - ((previous - rest) - correction)
			head = rest - correction
		}
	}
	tail = (rest - head) - correction
	return
}

// 2/pi in 24 bit chunks: chunk i is bits 24 i to 24 i + 23 past the point
@(private = "file", rodata)
two_over_pi_chunks := [66]i32 {
	0xA2F983, 0x6E4E44, 0x1529FC, 0x2757D1, 0xF534DD, 0xC0DB62,
	0x95993C, 0x439041, 0xFE5163, 0xABDEBB, 0xC561B7, 0x246E3A,
	0x424DD2, 0xE00649, 0x2EEA09, 0xD1921C, 0xFE1DEB, 0x1CB129,
	0xA73EE8, 0x8235F5, 0x2EBB44, 0x84E99C, 0x7026B4, 0x5F7E41,
	0x3991D6, 0x398353, 0x39F49C, 0x845F8B, 0xBDF928, 0x3B1FF8,
	0x97FFDE, 0x05980F, 0xEF2F11, 0x8B5A0A, 0x6D1F6D, 0x367ECF,
	0x27CB09, 0xB74F46, 0x3F669E, 0x5FEA2D, 0x7527BA, 0xC7EBE5,
	0xF17B3D, 0x0739F7, 0x8A5292, 0xEA6BFB, 0x5FB11F, 0x8D5D08,
	0x560330, 0x46FC7B, 0x6BABF0, 0xCFBC20, 0x9AF436, 0x1DA9E3,
	0x91615E, 0xE61B08, 0x659985, 0x5F14A0, 0x68408D, 0xFFD880,
	0x4D7327, 0x310606, 0x1556CA, 0x73A8C9, 0x60E27B, 0xC08C6B,
}

// pi/2 in 24 bit pieces
@(private = "file", rodata)
half_pi_pieces := [8]f64 {
	0h3FF921FB40000000, 0h3E74442D00000000, 0h3CF8469880000000, 0h3B78CC5160000000,
	0h39F01B8380000000, 0h387A252040000000, 0h36E3822280000000, 0h3569F31D00000000,
}

@(private = "file")
Large_Reduction :: struct {
	quadrant:   i32,
	above_half: bool, // the products hold pi/2 less the remainder
	products:   [20]f64, // the remainder, largest first
	top:        int,
}

// Payne and Hanek's reduction (fdlibm's k_rem_pio2): digits times 2/pi, only the bits that reach the result.
// digits are 24 bit wide, the angle = sum digits[i] 2^(exponent - 24 i); terms sets the precision.
@(private = "file")
reduce_large :: proc "contextless" (digits: [3]f64, digit_count, exponent, terms: int) -> (result: Large_Reduction) {
	last_digit := digit_count - 1
	table_start := max((exponent - 3) / 24, 0)
	scale_exponent := exponent - 24 * (table_start + 1)

	chunk_values: [20]f64
	for index in 0 ..= last_digit + terms {
		source := table_start - last_digit + index
		chunk_values[index] = source < 0 ? 0 : f64(two_over_pi_chunks[source])
	}
	partial: [20]f64
	for index in 0 ..= terms {
		sum := 0.0
		for digit in 0 ..= last_digit do sum += digits[digit] * chunk_values[last_digit + index - digit]
		partial[index] = sum
	}

	top := terms
	chunks: [20]i32
	quadrant: i32
	fraction: f64
	above_half: bool
	for {
		// partial sums into 24 bit chunks, lowest first
		fraction = partial[top]
		for source := top; source > 0; source -= 1 {
			high := f64(i32(TWO_TO_MINUS_24 * fraction))
			chunks[top - source] = i32(fraction - TWO_TO_24 * high)
			fraction = partial[source - 1] + high
		}

		fraction = scale_by_power_of_two(fraction, scale_exponent)
		fraction -= 8 * math.floor(fraction * 0.125)
		quadrant = i32(fraction)
		fraction -= f64(quadrant)

		above_half = false
		half_from_fraction := false // the fraction alone sits below the chunks
		if scale_exponent > 0 {
			shift := u32(24 - scale_exponent)
			carried := chunks[top - 1] >> shift
			quadrant += carried
			chunks[top - 1] -= carried << shift
			above_half = chunks[top - 1] >> u32(23 - scale_exponent) > 0
		} else if scale_exponent == 0 {
			above_half = chunks[top - 1] >> 23 > 0
		} else if fraction >= 0.5 {
			above_half = true
			half_from_fraction = true
		}

		if above_half {
			// one less the chunks
			quadrant += 1
			borrowed := false
			for index in 0 ..< top {
				chunk := chunks[index]
				if borrowed {
					chunks[index] = 0xffffff - chunk
				} else if chunk != 0 {
					borrowed = true
					chunks[index] = 0x1000000 - chunk
				}
			}
			switch scale_exponent {
			case 1:
				chunks[top - 1] &= 0x7fffff
			case 2:
				chunks[top - 1] &= 0x3fffff
			}
			if half_from_fraction {
				fraction = 1 - fraction
				if borrowed do fraction -= scale_by_power_of_two(1, scale_exponent)
			}
		}

		if fraction != 0 do break
		gathered: i32 = 0
		for index := top - 1; index >= terms; index -= 1 do gathered |= chunks[index]
		if gathered != 0 do break

		// every chunk past the first terms cancelled: take more of 2/pi and distil again
		extra := 1
		for chunks[terms - extra] == 0 do extra += 1
		for index in top + 1 ..= top + extra {
			chunk_values[last_digit + index] = f64(two_over_pi_chunks[table_start + index])
			sum := 0.0
			for digit in 0 ..= last_digit do sum += digits[digit] * chunk_values[last_digit + index - digit]
			partial[index] = sum
		}
		top += extra
	}

	// drop zero chunks, or cut the fraction into the last ones
	if fraction == 0 {
		top -= 1
		scale_exponent -= 24
		for chunks[top] == 0 {
			top -= 1
			scale_exponent -= 24
		}
	} else {
		fraction = scale_by_power_of_two(fraction, -scale_exponent)
		if fraction >= TWO_TO_24 {
			high := f64(i32(TWO_TO_MINUS_24 * fraction))
			chunks[top] = i32(fraction - TWO_TO_24 * high)
			top += 1
			scale_exponent += 24
			chunks[top] = i32(high)
		} else {
			chunks[top] = i32(fraction)
		}
	}

	weight := scale_by_power_of_two(1, scale_exponent)
	for index := top; index >= 0; index -= 1 {
		partial[index] = weight * f64(chunks[index])
		weight *= TWO_TO_MINUS_24
	}
	for index := top; index >= 0; index -= 1 {
		sum := 0.0
		for piece := 0; piece <= terms && piece <= top - index; piece += 1 {
			sum += half_pi_pieces[piece] * partial[index + piece]
		}
		result.products[top - index] = sum
	}
	result.quadrant = quadrant & 7
	result.above_half = above_half
	result.top = top
	return
}
