// sin, cos, exp, pow, atan and atan2 in plain Odin: musl 1.2.5's, ported operation for operation, so every machine
// gives the same bits (core:math hands these to the platform's C library). Built from + - * / and integer bit work
// only; NaN payloads follow the platform, as the basic operations' do. Notices: COPYRIGHT.
package libm

sin :: proc {
	sin_f32,
	sin_f64,
}

cos :: proc {
	cos_f32,
	cos_f64,
}

exp :: proc {
	exp_f32,
	exp_f64,
}

pow :: proc {
	pow_f32,
	pow_f64,
}

atan :: proc {
	atan_f32,
	atan_f64,
}

atan2 :: proc {
	atan2_f32,
	atan2_f64,
}

@(private)
bits_f32 :: #force_inline proc "contextless" (value: f32) -> u32 {
	return transmute(u32)value
}

@(private)
from_bits_f32 :: #force_inline proc "contextless" (bits: u32) -> f32 {
	return transmute(f32)bits
}

@(private)
bits_f64 :: #force_inline proc "contextless" (value: f64) -> u64 {
	return transmute(u64)value
}

@(private)
from_bits_f64 :: #force_inline proc "contextless" (bits: u64) -> f64 {
	return transmute(f64)bits
}

@(private)
high_word :: #force_inline proc "contextless" (value: f64) -> u32 {
	return u32(bits_f64(value) >> 32)
}

@(private)
low_word :: #force_inline proc "contextless" (value: f64) -> u32 {
	return u32(bits_f64(value))
}

@(private)
overflow_f32 :: proc "contextless" (negative: bool) -> f32 {
	return negative ? from_bits_f32(0xff800000) : from_bits_f32(0x7f800000)
}

@(private)
underflow_f32 :: proc "contextless" (negative: bool) -> f32 {
	return negative ? from_bits_f32(0x80000000) : 0
}

@(private)
overflow_f64 :: proc "contextless" (negative: bool) -> f64 {
	return negative ? from_bits_f64(0xfff0000000000000) : from_bits_f64(0x7ff0000000000000)
}

@(private)
underflow_f64 :: proc "contextless" (negative: bool) -> f64 {
	return negative ? from_bits_f64(0x8000000000000000) : 0
}

@(private)
invalid_f32 :: proc "contextless" (value: f32) -> f32 {
	return (value - value) / (value - value)
}

@(private)
invalid_f64 :: proc "contextless" (value: f64) -> f64 {
	return (value - value) / (value - value)
}

// scalbn: value * 2^exponent, exact until the result leaves the normal range
@(private)
scale_by_power_of_two :: proc "contextless" (value: f64, exponent: int) -> f64 {
	result := value
	exponent := exponent
	if exponent > 1023 {
		result *= 0h7FE0000000000000
		exponent -= 1023
		if exponent > 1023 {
			result *= 0h7FE0000000000000
			exponent -= 1023
			if exponent > 1023 do exponent = 1023
		}
	} else if exponent < -1022 {
		// 2^-1022 * 2^53: the final step stays below -53, so no double rounding among subnormals
		result *= 0h0360000000000000
		exponent += 1022 - 53
		if exponent < -1022 {
			result *= 0h0360000000000000
			exponent += 1022 - 53
			if exponent < -1022 do exponent = -1022
		}
	}
	return result * from_bits_f64(u64(0x3ff + exponent) << 52)
}
