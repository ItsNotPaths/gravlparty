package libm

// multiples of pi/2 in f64
@(private = "file")
HALF_PI :: 0h3FF921FB54442D18
@(private = "file")
PI :: 0h400921FB54442D18
@(private = "file")
THREE_HALVES_PI :: 0h4012D97C7F3321D2
@(private = "file")
TWO_PI :: 0h401921FB54442D18

sin_f32 :: proc "contextless" (value: f32) -> f32 {
	bits := bits_f32(value)
	negative := bits >> 31 != 0
	magnitude := bits & 0x7fffffff
	wide := f64(value)

	switch {
	case magnitude <= 0x3f490fda: // |value| <= pi/4
		if magnitude < 0x39800000 do return value // |value| < 2^-12
		return sine_kernel_f32(wide)
	case magnitude <= 0x407b53d1: // 5 pi/4
		if magnitude <= 0x4016cbe3 { 	// 3 pi/4
			return negative ? -cosine_kernel_f32(wide + HALF_PI) : cosine_kernel_f32(wide - HALF_PI)
		}
		return sine_kernel_f32(negative ? -(wide + PI) : -(wide - PI))
	case magnitude <= 0x40e231d5: // 9 pi/4
		if magnitude <= 0x40afeddf { 	// 7 pi/4
			return negative ? cosine_kernel_f32(wide + THREE_HALVES_PI) : -cosine_kernel_f32(wide - THREE_HALVES_PI)
		}
		return sine_kernel_f32(negative ? wide + TWO_PI : wide - TWO_PI)
	case magnitude >= 0x7f800000:
		return value - value
	}

	quadrant, remainder := reduce_quadrant_f32(value)
	switch quadrant & 3 {
	case 0:
		return sine_kernel_f32(remainder)
	case 1:
		return cosine_kernel_f32(remainder)
	case 2:
		return sine_kernel_f32(-remainder)
	case:
		return -cosine_kernel_f32(remainder)
	}
}

cos_f32 :: proc "contextless" (value: f32) -> f32 {
	bits := bits_f32(value)
	negative := bits >> 31 != 0
	magnitude := bits & 0x7fffffff
	wide := f64(value)

	switch {
	case magnitude <= 0x3f490fda: // |value| <= pi/4
		if magnitude < 0x39800000 do return 1 // |value| < 2^-12
		return cosine_kernel_f32(wide)
	case magnitude <= 0x407b53d1: // 5 pi/4
		if magnitude > 0x4016cbe3 { 	// 3 pi/4
			return -cosine_kernel_f32(negative ? wide + PI : wide - PI)
		}
		return negative ? sine_kernel_f32(wide + HALF_PI) : sine_kernel_f32(HALF_PI - wide)
	case magnitude <= 0x40e231d5: // 9 pi/4
		if magnitude > 0x40afeddf { 	// 7 pi/4
			return cosine_kernel_f32(negative ? wide + TWO_PI : wide - TWO_PI)
		}
		return negative ? sine_kernel_f32(-wide - THREE_HALVES_PI) : sine_kernel_f32(wide - THREE_HALVES_PI)
	case magnitude >= 0x7f800000:
		return value - value
	}

	quadrant, remainder := reduce_quadrant_f32(value)
	switch quadrant & 3 {
	case 0:
		return cosine_kernel_f32(remainder)
	case 1:
		return sine_kernel_f32(-remainder)
	case 2:
		return -cosine_kernel_f32(remainder)
	case:
		return sine_kernel_f32(remainder)
	}
}

sin_f64 :: proc "contextless" (value: f64) -> f64 {
	magnitude := high_word(value) & 0x7fffffff
	if magnitude <= 0x3fe921fb { 	// |value| <= pi/4
		if magnitude < 0x3e500000 do return value // |value| < 2^-26
		return sine_kernel_f64(value)
	}
	if magnitude >= 0x7ff00000 do return value - value

	quadrant, head, tail := reduce_quadrant_f64(value)
	switch quadrant & 3 {
	case 0:
		return sine_kernel_with_tail_f64(head, tail)
	case 1:
		return cosine_kernel_f64(head, tail)
	case 2:
		return -sine_kernel_with_tail_f64(head, tail)
	case:
		return -cosine_kernel_f64(head, tail)
	}
}

cos_f64 :: proc "contextless" (value: f64) -> f64 {
	magnitude := high_word(value) & 0x7fffffff
	if magnitude <= 0x3fe921fb { 	// |value| <= pi/4
		if magnitude < 0x3e46a09e do return 1 // |value| < 2^-27 sqrt(2)
		return cosine_kernel_f64(value, 0)
	}
	if magnitude >= 0x7ff00000 do return value - value

	quadrant, head, tail := reduce_quadrant_f64(value)
	switch quadrant & 3 {
	case 0:
		return cosine_kernel_f64(head, tail)
	case 1:
		return -sine_kernel_with_tail_f64(head, tail)
	case 2:
		return -cosine_kernel_f64(head, tail)
	case:
		return sine_kernel_with_tail_f64(head, tail)
	}
}

// sin on [-pi/4, pi/4], rounded once to f32
@(private = "file")
sine_kernel_f32 :: proc "contextless" (angle: f64) -> f32 {
	S1 :: 0hBFC5555554CBAC77
	S2 :: 0h3F811110896EFBB2
	S3 :: 0hBF2A00F9E2CAE774
	S4 :: 0h3EC6CD878C3B46A7
	square := angle * angle
	fourth := square * square
	high_terms := S3 + square * S4
	cube := square * angle
	return f32((angle + cube * (S1 + square * S2)) + cube * fourth * high_terms)
}

@(private = "file")
cosine_kernel_f32 :: proc "contextless" (angle: f64) -> f32 {
	C0 :: 0hBFDFFFFFFD0C5E81
	C1 :: 0h3FA55553E1053A42
	C2 :: 0hBF56C087E80F1E27
	C3 :: 0h3EF99342E0EE5069
	square := angle * angle
	fourth := square * square
	high_terms := C2 + square * C3
	return f32(((1.0 + square * C0) + fourth * C1) + (fourth * square) * high_terms)
}

@(private = "file")
S1_F64 :: 0hBFC5555555555549
@(private = "file")
S2_F64 :: 0h3F8111111110F8A6
@(private = "file")
S3_F64 :: 0hBF2A01A019C161D5
@(private = "file")
S4_F64 :: 0h3EC71DE357B1FE7D
@(private = "file")
S5_F64 :: 0hBE5AE5E68A2B9CEB
@(private = "file")
S6_F64 :: 0h3DE5D93A5ACFD57C

// sin on [-pi/4, pi/4]
@(private = "file")
sine_kernel_f64 :: proc "contextless" (angle: f64) -> f64 {
	square := angle * angle
	fourth := square * square
	high_terms := S2_F64 + square * (S3_F64 + square * S4_F64) + square * fourth * (S5_F64 + square * S6_F64)
	cube := square * angle
	return angle + cube * (S1_F64 + square * high_terms)
}

// sin(head + tail), the tail what the reduction could not hold in head
@(private = "file")
sine_kernel_with_tail_f64 :: proc "contextless" (head, tail: f64) -> f64 {
	square := head * head
	fourth := square * square
	high_terms := S2_F64 + square * (S3_F64 + square * S4_F64) + square * fourth * (S5_F64 + square * S6_F64)
	cube := square * head
	return head - ((square * (0.5 * tail - cube * high_terms) - tail) - cube * S1_F64)
}

@(private = "file")
cosine_kernel_f64 :: proc "contextless" (head, tail: f64) -> f64 {
	C1 :: 0h3FA555555555554C
	C2 :: 0hBF56C16C16C15177
	C3 :: 0h3EFA01A019CB1590
	C4 :: 0hBE927E4F809C52AD
	C5 :: 0h3E21EE9EBDB4B1C4
	C6 :: 0hBDA8FAE9BE8838D4
	square := head * head
	fourth := square * square
	terms := square * (C1 + square * (C2 + square * C3)) + fourth * fourth * (C4 + square * (C5 + square * C6))
	half_square := 0.5 * square
	near_one := 1.0 - half_square
	return near_one + (((1.0 - near_one) - half_square) + (square * terms - head * tail))
}
