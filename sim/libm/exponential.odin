package libm

// adding and taking it away rounds to an integer, which then sits in the low bits
@(private = "file")
TO_INTEGER :: 0h4338000000000000

exp_f32 :: proc "contextless" (value: f32) -> f32 {
	INVERSE_LN2_SCALED :: 0h40471547652B82FE // 32 / ln 2

	bits := bits_f32(value)
	if bits >> 20 & 0x7ff >= 0x42b { 	// |value| >= 88 or NaN
		if bits == 0xff800000 do return 0
		if bits >> 20 & 0x7ff >= 0x7f8 do return value + value
		if value > from_bits_f32(0x42B17217) do return overflow_f32(false) // ln 2^128
		if value < from_bits_f32(0xC2CFF1B4) do return underflow_f32(false) // ln 2^-150
	}

	// value 32 / ln 2 = whole + reduced, reduced in [-1/2, 1/2]
	scaled := INVERSE_LN2_SCALED * f64(value)
	whole := scaled + TO_INTEGER
	whole_bits := bits_f64(whole)
	whole -= TO_INTEGER
	reduced := scaled - whole

	// e^value = 2^(whole / 32) 2^(reduced / 32)
	power := from_bits_f64(power_of_two_fractions_32[whole_bits % 32] + whole_bits << (52 - 5))
	high := power_of_two_polynomial_scaled[0] * reduced + power_of_two_polynomial_scaled[1]
	reduced_square := reduced * reduced
	result := power_of_two_polynomial_scaled[2] * reduced + 1
	result = high * reduced_square + result
	return f32(result * power)
}

exp_f64 :: proc "contextless" (value: f64) -> f64 {
	bits := bits_f64(value)
	if bits == 0xfff0000000000000 do return 0
	if bits >> 52 & 0x7ff == 0x7ff do return 1 + value
	return exp_with_tail(value, 0, 0)
}

// e^(head + tail), |tail| < 2^-15 and |tail| <= |head|, inf and NaN taken before; sign_bias 0x40000 makes it negative
@(private)
exp_with_tail :: proc "contextless" (head, tail: f64, sign_bias: u64) -> f64 {
	INVERSE_LN2_SCALED :: 0h40671547652B82FE // 128 / ln 2
	NEGATIVE_LN2_HIGH :: 0hBF762E42FEFA0000 // -ln 2 / 128, in two parts
	NEGATIVE_LN2_LOW :: 0hBD0CF79ABC9E3B3A

	near_limits := false
	top := u32(bits_f64(head) >> 52) & 0x7ff
	if top - 0x3c9 >= 0x408 - 0x3c9 { 	// |head| < 2^-54 or >= 512
		if top - 0x3c9 >= 0x80000000 {
			one := 1 + head
			return sign_bias != 0 ? -one : one
		}
		if top >= 0x409 { 	// |head| >= 1024
			if bits_f64(head) >> 63 != 0 do return underflow_f64(sign_bias != 0)
			return overflow_f64(sign_bias != 0)
		}
		near_limits = true
	}

	// head = whole ln 2 / 128 + reduced
	scaled := INVERSE_LN2_SCALED * head
	whole := scaled + TO_INTEGER
	whole_bits := bits_f64(whole)
	whole -= TO_INTEGER
	reduced := head + whole * NEGATIVE_LN2_HIGH + whole * NEGATIVE_LN2_LOW
	reduced += tail

	// 2^(whole / 128) = scale (1 + table_tail)
	index := 2 * (whole_bits % 128)
	table_tail := from_bits_f64(power_of_two_fractions_128[index])
	scale_bits := power_of_two_fractions_128[index + 1] + (whole_bits + sign_bias) << (52 - 7)

	reduced_square := reduced * reduced
	polynomial := exponential_polynomial
	sum :=
		table_tail +
		reduced +
		reduced_square * (polynomial[0] + reduced * polynomial[1]) +
		reduced_square * reduced_square * (polynomial[2] + reduced * polynomial[3])
	if near_limits do return scale_near_limits(sum, scale_bits, whole_bits)
	scale := from_bits_f64(scale_bits)
	return scale + scale * sum
}

// scale (1 + sum) where scale's exponent may have run past the range: whole_bits' sign says which way
@(private = "file")
scale_near_limits :: proc "contextless" (sum: f64, scale_bits, whole_bits: u64) -> f64 {
	TWO_TO_1009 :: 0h7F00000000000000
	TWO_TO_MINUS_1022 :: 0h0010000000000000

	if whole_bits & 0x80000000 == 0 {
		scale := from_bits_f64(scale_bits - 1009 << 52)
		return TWO_TO_1009 * (scale + scale * sum)
	}

	shifted_bits := scale_bits + 1022 << 52
	scale := from_bits_f64(shifted_bits)
	result := scale + scale * sum
	if abs(result) < 1 {
		// round to the subnormal's precision first, so it rounds once
		one: f64 = result < 0 ? -1 : 1
		low := scale - result + scale * sum
		high := one + result
		low = one - high + result + low
		result = (high + low) - one
		if result == 0 do result = from_bits_f64(shifted_bits & 0x8000000000000000)
	}
	return TWO_TO_MINUS_1022 * result
}
