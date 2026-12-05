package libm

// atan at 0.5, 1, 1.5 and infinity, each as high + low
@(private = "file", rodata)
atan_high_f64 := [4]f64{0h3FDDAC670561BB4F, 0h3FE921FB54442D18, 0h3FEF730BD281F69B, 0h3FF921FB54442D18}
@(private = "file", rodata)
atan_low_f64 := [4]f64{0h3C7A2B7F222F65E2, 0h3C81A62633145C07, 0h3C7007887AF0CBBD, 0h3C91A62633145C07}
@(private = "file", rodata)
atan_high_f32 := [4]f32{0h3EED6338, 0h3F490FDA, 0h3F7B985E, 0h3FC90FDA}
@(private = "file", rodata)
atan_low_f32 := [4]f32{0h31AC3769, 0h33222168, 0h33140FB4, 0h33A22168}

atan_f64 :: proc "contextless" (value: f64) -> f64 {
	negative := high_word(value) >> 31 != 0
	magnitude := high_word(value) & 0x7fffffff
	if magnitude >= 0x44100000 { 	// |value| >= 2^66
		if value != value do return value
		result := atan_high_f64[3] + 0h3870000000000000 // 2^-120
		return negative ? -result : result
	}
	if magnitude < 0x3fdc0000 { 	// |value| < 0.4375
		if magnitude < 0x3e400000 do return value // 2^-27
		return value - atan_series_f64(value)
	}

	// atan |value| = atan centre + atan reduced
	centre: int
	reduced := abs(value)
	switch {
	case magnitude < 0x3fe60000: // 11/16
		centre = 0
		reduced = (2 * reduced - 1) / (2 + reduced)
	case magnitude < 0x3ff30000: // 19/16
		centre = 1
		reduced = (reduced - 1) / (reduced + 1)
	case magnitude < 0x40038000: // 2.4375
		centre = 2
		reduced = (reduced - 1.5) / (1 + 1.5 * reduced)
	case:
		centre = 3
		reduced = -1 / reduced
	}
	result := atan_high_f64[centre] - (atan_series_f64(reduced) - atan_low_f64[centre] - reduced)
	return negative ? -result : result
}

// value^3 times the series of atan: atan value = value - this, for |value| < 7/16; the series in odd and even halves
@(private = "file")
atan_series_f64 :: proc "contextless" (value: f64) -> f64 {
	@(static, rodata)
	coefficients := [11]f64 {
		0h3FD555555555550D, 0hBFC999999998EBC4, 0h3FC24924920083FF, 0hBFBC71C6FE231671,
		0h3FB745CDC54C206E, 0hBFB3B0F2AF749A6D, 0h3FB10D66A0D03D51, 0hBFADDE2D52DEFD9A,
		0h3FA97B4B24760DEB, 0hBFA2B4442C6A6C2F, 0h3F90AD3AE322DA11,
	}
	square := value * value
	fourth := square * square
	odd :=
		square *
		(coefficients[0] +
				fourth * (coefficients[2] + fourth * (coefficients[4] + fourth * (coefficients[6] + fourth * (coefficients[8] + fourth * coefficients[10])))))
	even := fourth * (coefficients[1] + fourth * (coefficients[3] + fourth * (coefficients[5] + fourth * (coefficients[7] + fourth * coefficients[9]))))
	return value * (odd + even)
}

atan_f32 :: proc "contextless" (value: f32) -> f32 {
	negative := bits_f32(value) >> 31 != 0
	magnitude := bits_f32(value) & 0x7fffffff
	if magnitude >= 0x4c800000 { 	// |value| >= 2^26
		if value != value do return value
		result := atan_high_f32[3] + 0h03800000 // 2^-120
		return negative ? -result : result
	}
	if magnitude < 0x3ee00000 { 	// |value| < 0.4375
		if magnitude < 0x39800000 do return value // 2^-12
		return value - atan_series_f32(value)
	}

	centre: int
	reduced := abs(value)
	switch {
	case magnitude < 0x3f300000: // 11/16
		centre = 0
		reduced = (2 * reduced - 1) / (2 + reduced)
	case magnitude < 0x3f980000: // 19/16
		centre = 1
		reduced = (reduced - 1) / (reduced + 1)
	case magnitude < 0x401c0000: // 2.4375
		centre = 2
		reduced = (reduced - 1.5) / (1 + 1.5 * reduced)
	case:
		centre = 3
		reduced = -1 / reduced
	}
	result := atan_high_f32[centre] - ((atan_series_f32(reduced) - atan_low_f32[centre]) - reduced)
	return negative ? -result : result
}

@(private = "file")
atan_series_f32 :: proc "contextless" (value: f32) -> f32 {
	@(static, rodata)
	coefficients := [5]f32{0h3EAAAAA9, 0hBE4CCA98, 0h3E11F50D, 0hBDDA1247, 0h3D7CAC25}
	square := value * value
	fourth := square * square
	odd := square * (coefficients[0] + fourth * (coefficients[2] + fourth * coefficients[4]))
	even := fourth * (coefficients[1] + fourth * coefficients[3])
	return value * (odd + even)
}

atan2_f64 :: proc "contextless" (y, x: f64) -> f64 {
	PI :: 0h400921FB54442D18
	PI_LOW :: 0h3CA1A62633145C07
	HALF_PI :: 0h3FF921FB54442D18
	QUARTER_PI :: 0h3FE921FB54442D18
	THREE_QUARTERS_PI :: 0h4002D97C7F3321D2

	if x != x || y != y do return x + y
	x_high, x_low := high_word(x), low_word(x)
	y_high, y_low := high_word(y), low_word(y)
	if (x_high - 0x3ff00000) | x_low == 0 do return atan_f64(y) // x = 1

	signs := (y_high >> 31) & 1 | (x_high >> 30) & 2 // bit 0 y negative, bit 1 x negative
	x_magnitude := x_high & 0x7fffffff
	y_magnitude := y_high & 0x7fffffff

	if y_magnitude | y_low == 0 {
		switch signs {
		case 0, 1:
			return y
		case 2:
			return PI
		case:
			return -PI
		}
	}
	if x_magnitude | x_low == 0 do return signs & 1 != 0 ? -HALF_PI : HALF_PI
	if x_magnitude == 0x7ff00000 {
		if y_magnitude == 0x7ff00000 {
			switch signs {
			case 0:
				return QUARTER_PI
			case 1:
				return -QUARTER_PI
			case 2:
				return THREE_QUARTERS_PI
			case:
				return -THREE_QUARTERS_PI
			}
		}
		switch signs {
		case 0:
			return 0
		case 1:
			return from_bits_f64(0x8000000000000000)
		case 2:
			return PI
		case:
			return -PI
		}
	}
	// |y / x| > 2^64
	if x_magnitude + 64 << 20 < y_magnitude || y_magnitude == 0x7ff00000 do return signs & 1 != 0 ? -HALF_PI : HALF_PI

	angle: f64 = 0 // |y / x| < 2^-64 with x negative
	if signs & 2 == 0 || y_magnitude + 64 << 20 >= x_magnitude do angle = atan_f64(abs(y / x))
	switch signs {
	case 0:
		return angle
	case 1:
		return -angle
	case 2:
		return PI - (angle - PI_LOW)
	case:
		return (angle - PI_LOW) - PI
	}
}

atan2_f32 :: proc "contextless" (y, x: f32) -> f32 {
	PI :: 0h40490FDB
	PI_LOW :: 0hB3BBBD2E
	HALF_PI :: 0h3FC90FDB
	QUARTER_PI :: 0h3F490FDB
	THREE_QUARTERS_PI :: 0h4016CBE4

	if x != x || y != y do return x + y
	x_bits, y_bits := bits_f32(x), bits_f32(y)
	if x_bits == 0x3f800000 do return atan_f32(y) // x = 1

	signs := (y_bits >> 31) & 1 | (x_bits >> 30) & 2 // bit 0 y negative, bit 1 x negative
	x_magnitude := x_bits & 0x7fffffff
	y_magnitude := y_bits & 0x7fffffff

	if y_magnitude == 0 {
		switch signs {
		case 0, 1:
			return y
		case 2:
			return PI
		case:
			return -PI
		}
	}
	if x_magnitude == 0 do return signs & 1 != 0 ? -HALF_PI : HALF_PI
	if x_magnitude == 0x7f800000 {
		if y_magnitude == 0x7f800000 {
			switch signs {
			case 0:
				return QUARTER_PI
			case 1:
				return -QUARTER_PI
			case 2:
				return THREE_QUARTERS_PI
			case:
				return -THREE_QUARTERS_PI
			}
		}
		switch signs {
		case 0:
			return 0
		case 1:
			return from_bits_f32(0x80000000)
		case 2:
			return PI
		case:
			return -PI
		}
	}
	// |y / x| > 2^26
	if x_magnitude + 26 << 23 < y_magnitude || y_magnitude == 0x7f800000 do return signs & 1 != 0 ? -HALF_PI : HALF_PI

	angle: f32 = 0 // |y / x| < 2^-26 with x negative
	if signs & 2 == 0 || y_magnitude + 26 << 23 >= x_magnitude do angle = atan_f32(abs(y / x))
	switch signs {
	case 0:
		return angle
	case 1:
		return -angle
	case 2:
		return PI - (angle - PI_LOW)
	case:
		return (angle - PI_LOW) - PI
	}
}
