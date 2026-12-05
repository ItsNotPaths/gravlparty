package libm

@(private = "file")
Integer_Kind :: enum {
	Not_Integer,
	Odd,
	Even,
}

// bits of a finite value, not 0
@(private = "file")
integer_kind_f32 :: proc "contextless" (bits: u32) -> Integer_Kind {
	exponent := int(bits >> 23 & 0xff)
	if exponent < 0x7f do return .Not_Integer
	if exponent > 0x7f + 23 do return .Even
	unit := u32(1) << u32(0x7f + 23 - exponent)
	if bits & (unit - 1) != 0 do return .Not_Integer
	if bits & unit != 0 do return .Odd
	return .Even
}

@(private = "file")
integer_kind_f64 :: proc "contextless" (bits: u64) -> Integer_Kind {
	exponent := int(bits >> 52 & 0x7ff)
	if exponent < 0x3ff do return .Not_Integer
	if exponent > 0x3ff + 52 do return .Even
	unit := u64(1) << u64(0x3ff + 52 - exponent)
	if bits & (unit - 1) != 0 do return .Not_Integer
	if bits & unit != 0 do return .Odd
	return .Even
}

@(private = "file")
zero_infinity_or_nan_f32 :: proc "contextless" (bits: u32) -> bool {
	return 2 * bits - 1 >= 2 * 0x7f800000 - 1
}

@(private = "file")
zero_infinity_or_nan_f64 :: proc "contextless" (bits: u64) -> bool {
	return 2 * bits - 1 >= 2 * 0x7ff0000000000000 - 1
}

pow_f32 :: proc "contextless" (base, exponent: f32) -> f32 {
	SIGN_BIAS :: 1 << (5 + 11)
	ONE :: 0x3f800000
	INFINITY :: 0x7f800000

	sign_bias: u64 = 0
	base_bits := bits_f32(base)
	exponent_bits := bits_f32(exponent)
	if base_bits - 0x00800000 >= INFINITY - 0x00800000 || zero_infinity_or_nan_f32(exponent_bits) {
		// base subnormal, 0, negative, inf or NaN, or exponent 0, inf or NaN
		if zero_infinity_or_nan_f32(exponent_bits) {
			if 2 * exponent_bits == 0 do return 1
			if base_bits == ONE do return 1
			if 2 * base_bits > 2 * INFINITY || 2 * exponent_bits > 2 * INFINITY do return base + exponent
			if 2 * base_bits == 2 * ONE do return 1
			if (2 * base_bits < 2 * ONE) == (exponent_bits & 0x80000000 == 0) do return 0
			return exponent * exponent
		}
		if zero_infinity_or_nan_f32(base_bits) {
			square := base * base
			if base_bits & 0x80000000 != 0 && integer_kind_f32(exponent_bits) == .Odd do square = -square
			return exponent_bits & 0x80000000 != 0 ? 1 / square : square
		}
		if base_bits & 0x80000000 != 0 {
			switch integer_kind_f32(exponent_bits) {
			case .Not_Integer:
				return invalid_f32(base)
			case .Odd:
				sign_bias = SIGN_BIAS
			case .Even:
			}
			base_bits &= 0x7fffffff
		}
		if base_bits < 0x00800000 {
			base_bits = bits_f32(base * 0h4B000000) & 0x7fffffff // 2^23
			base_bits -= 23 << 23
		}
	}

	product := f64(exponent) * base_two_logarithm_f32(base_bits)
	if bits_f64(product) >> 47 & 0xffff >= 0x80bf { 	// |product| >= 126
		if product > 0h405FFFFFFFD1D571 do return overflow_f32(sign_bias != 0)
		if product <= -150 do return underflow_f32(sign_bias != 0)
	}
	return base_two_power_f32(product, sign_bias)
}

// bits of a positive finite value, a subnormal normalised by a negative exponent
@(private = "file")
base_two_logarithm_f32 :: proc "contextless" (bits: u32) -> f64 {
	OFFSET :: 0x3f330000

	// value = 2^whole mantissa, mantissa in [OFFSET, 2 OFFSET), split into 16 rows around a centre
	offset_bits := bits - OFFSET
	row := base_two_logarithm_rows[(offset_bits >> (23 - 4)) % 16]
	top := offset_bits & 0xff800000
	whole := f64(i32(top) >> 23)
	mantissa := f64(from_bits_f32(bits - top))

	// log2 value = log1p(mantissa / centre - 1) / ln 2 + log2 centre + whole
	reduced := mantissa * row.inverse_centre - 1
	base := row.logarithm + whole
	polynomial := base_two_logarithm_polynomial
	reduced_square := reduced * reduced
	result := polynomial[0] * reduced + polynomial[1]
	middle := polynomial[2] * reduced + polynomial[3]
	reduced_fourth := reduced_square * reduced_square
	low := polynomial[4] * reduced + base
	low = middle * reduced_square + low
	return result * reduced_fourth + low
}

// 2^value as f32, |value| < 150; sign_bias 1 << 16 makes it negative
@(private = "file")
base_two_power_f32 :: proc "contextless" (value: f64, sign_bias: u64) -> f32 {
	TO_THIRTY_SECONDS :: 0h42E8000000000000 // adding and taking it away rounds to a multiple of 1/32

	whole := value + TO_THIRTY_SECONDS
	whole_bits := bits_f64(whole)
	whole -= TO_THIRTY_SECONDS
	reduced := value - whole

	power := from_bits_f64(power_of_two_fractions_32[whole_bits % 32] + (whole_bits + sign_bias) << (52 - 5))
	high := power_of_two_polynomial[0] * reduced + power_of_two_polynomial[1]
	reduced_square := reduced * reduced
	result := power_of_two_polynomial[2] * reduced + 1
	result = high * reduced_square + result
	return f32(result * power)
}

pow_f64 :: proc "contextless" (base, exponent: f64) -> f64 {
	SIGN_BIAS :: 0x800 << 7
	ONE :: 0x3ff0000000000000
	INFINITY :: 0x7ff0000000000000

	sign_bias: u64 = 0
	base_bits := bits_f64(base)
	exponent_bits := bits_f64(exponent)
	base_top := u32(base_bits >> 52)
	exponent_top := u32(exponent_bits >> 52) & 0x7ff
	if base_top - 0x001 >= 0x7ff - 0x001 || exponent_top - 0x3be >= 0x43e - 0x3be {
		// base subnormal, 0, negative, inf or NaN, or |exponent| < 2^-65, >= 2^63, inf or NaN
		if zero_infinity_or_nan_f64(exponent_bits) {
			if 2 * exponent_bits == 0 do return 1
			if base_bits == ONE do return 1
			if 2 * base_bits > 2 * INFINITY || 2 * exponent_bits > 2 * INFINITY do return base + exponent
			if 2 * base_bits == 2 * ONE do return 1
			if (2 * base_bits < 2 * ONE) == (exponent_bits >> 63 == 0) do return 0
			return exponent * exponent
		}
		if zero_infinity_or_nan_f64(base_bits) {
			square := base * base
			if base_bits >> 63 != 0 && integer_kind_f64(exponent_bits) == .Odd do square = -square
			return exponent_bits >> 63 != 0 ? 1 / square : square
		}
		if base_bits >> 63 != 0 {
			switch integer_kind_f64(exponent_bits) {
			case .Not_Integer:
				return invalid_f64(base)
			case .Odd:
				sign_bias = SIGN_BIAS
			case .Even:
			}
			base_bits &= 0x7fffffffffffffff
			base_top &= 0x7ff
		}
		if exponent_top - 0x3be >= 0x43e - 0x3be {
			// the exponent is even here, so no sign
			if base_bits == ONE do return 1
			if exponent_top < 0x3be do return base_bits > ONE ? 1 + exponent : 1 - exponent
			if (base_bits > ONE) == (exponent_bits >> 63 == 0) do return overflow_f64(false)
			return underflow_f64(false)
		}
		if base_top == 0 {
			base_bits = bits_f64(base * 0h4330000000000000) & 0x7fffffffffffffff // 2^52
			base_bits -= 52 << 52
		}
	}

	// exponent (head + tail) in two exact halves
	head, tail := logarithm_with_tail(base_bits)
	exponent_high := from_bits_f64(exponent_bits & 0xFFFFFFFFF8000000)
	exponent_low := exponent - exponent_high
	head_high := from_bits_f64(bits_f64(head) & 0xFFFFFFFFF8000000)
	head_low := head - head_high + tail
	return exp_with_tail(exponent_high * head_high, exponent_low * head_high + exponent * head_low, sign_bias)
}

// ln value to about 68 bits, as head + tail; bits of a positive finite value, a subnormal normalised
@(private = "file")
logarithm_with_tail :: proc "contextless" (bits: u64) -> (head, tail: f64) {
	OFFSET :: 0x3fe6955500000000
	LN2_HIGH :: 0h3FE62E42FEFA3800
	LN2_LOW :: 0h3D2EF35793C76730

	// value = 2^whole mantissa, mantissa in [OFFSET, 2 OFFSET), split into 128 rows around a centre
	offset_bits := bits - OFFSET
	row := logarithm_rows[(offset_bits >> (52 - 7)) % 128]
	whole := f64(i64(offset_bits) >> 52)
	mantissa_bits := bits - (offset_bits & (0xfff << 52))
	mantissa := from_bits_f64(mantissa_bits)

	// mantissa / centre - 1, split so the high half's square is exact
	mantissa_high := from_bits_f64((mantissa_bits + (1 << 31)) & 0xFFFFFFFF00000000)
	mantissa_low := mantissa - mantissa_high
	reduced_high := mantissa_high * row.inverse_centre - 1
	reduced_low := mantissa_low * row.inverse_centre
	reduced := reduced_high + reduced_low

	// whole ln 2 + ln centre + reduced
	first := whole * LN2_HIGH + row.logarithm
	second := first + reduced
	low_first := whole * LN2_LOW + row.logarithm_tail
	low_second := first - second + reduced

	polynomial := logarithm_polynomial
	half_term := polynomial[0] * reduced // polynomial[0] is -1/2
	square_term := reduced * half_term
	cube_term := reduced * square_term
	half_term_high := polynomial[0] * reduced_high
	square_term_high := reduced_high * half_term_high
	high := second + square_term_high
	low_third := reduced_low * (half_term + half_term_high)
	low_fourth := second - high + square_term_high

	// log1p(reduced) - reduced + reduced^2 / 2
	rest :=
		cube_term *
		(polynomial[1] +
				reduced * polynomial[2] +
				square_term * (polynomial[3] + reduced * polynomial[4] + square_term * (polynomial[5] + reduced * polynomial[6])))
	low := low_first + low_second + low_third + low_fourth + rest
	head = high + low
	tail = high - head + low
	return
}
