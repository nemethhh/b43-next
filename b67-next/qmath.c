// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 *
 * Fixed point arithmetic, as the stock driver does it.
 */

#include <linux/kernel.h>
#include <linux/math64.h>

#include "qmath.h"

/*
 * CORDIC in the stock driver's fixed point: the angle in degrees Q16, the
 * vector of 2^16 after 18 rotations (the start value 39797 is 2^16 over the
 * CORDIC gain), truncating shifts. It is lib/math/cordic.c, which takes
 * whole degrees only; the angles here are a few degrees with a fraction, so
 * the rotation is done here on the Q16 angle. The inverse is the same
 * rotation in vectoring mode on the same table: the vector, scaled by 16
 * first, is turned onto the axis and the angle it took is the result.
 */
#define B67_CORDIC_GAIN	39797
#define B67_CORDIC_ITER	18

static const s32 b67_cordic_atan[B67_CORDIC_ITER] = {
	2949120, 1740967, 919879, 466945, 234379, 117304, 58666, 29335,
	14668, 7334, 3667, 1833, 917, 458, 229, 115, 57, 29,
};

/* Angle in degrees Q16 -> (cos, sin) in Q16. |theta| stays well under 90. */
void b67_cordic_rotate(s32 theta, s32 *cos_out, s32 *sin_out)
{
	s32 i = B67_CORDIC_GAIN, q = 0, angle = 0, t;
	unsigned int k;

	for (k = 0; k < B67_CORDIC_ITER; k++) {
		if (theta > angle) {
			t = i - (q >> k);
			q += i >> k;
			angle += b67_cordic_atan[k];
		} else {
			t = i + (q >> k);
			q -= i >> k;
			angle -= b67_cordic_atan[k];
		}
		i = t;
	}
	*cos_out = i;
	*sin_out = q;
}

/* Vector (x, y), x > 0, both under 2^27 -> its angle in degrees Q16. */
s32 b67_cordic_vector(s32 y, s32 x)
{
	s32 angle = 0, ty, tx;
	unsigned int k;

	y <<= 4;
	x <<= 4;
	for (k = 0; k < B67_CORDIC_ITER; k++) {
		ty = y >> k;
		tx = x >> k;
		if (y >= 0) {
			angle += b67_cordic_atan[k];
			y -= tx;
			x += ty;
		} else {
			angle -= b67_cordic_atan[k];
			y += tx;
			x -= ty;
		}
	}
	return angle;
}

/* Square root rounded to nearest. */
u32 b67_sqrt_near(u64 v)
{
	u32 r = int_sqrt64(v);

	return v - (u64)r * r > r ? r + 1 : r;
}

/* Division rounded half away from zero, as a numerator biased by half the
 * denominator and then truncated. */
s32 b67_div_near(s64 num, s64 den)
{
	return (s32)div64_s64(num + (num > 0 ? den >> 1 : -(den >> 1)), den);
}

/* A value of @nb bits brought to 30 bits */
static s64 b67_to_30_bits(s64 v, unsigned int nb)
{
	return nb <= 30 ? v << (30 - nb) : v >> (nb - 30);
}

/*
 * One tone's IQ mismatch in the stock driver's form: the angle in degrees
 * Q16 and the gain ratio 2^10 * sqrt(qq / ii), both from the three
 * estimator accumulators and in its fixed point.
 *
 * sin(angle) = -iq / sqrt(ii * qq) in Q16, the root as the product of the
 * two roots taken on the accumulators brought to 30 bits; cos from
 * 1 - sin^2 in Q30; the angle is the inverse CORDIC of (sin, cos). The
 * gain ratio is sqrt(2^20 + 2^20 * (qq - ii) / ii), the quotient taken on
 * qq - ii brought to 30 bits over ii cut by the same even shift: that cut
 * of the denominator is what the per-tone ratio carries into the rounding
 * of the magnitude, a few hundredths at most, which decided the last
 * handful of coefficients.
 */
void b67_iq_mismatch(s32 iq, u32 ii, u32 qq, s32 *angle_out, u32 *mag_out)
{
	unsigned int nb_iq = fls(abs((s64)iq)), nb_max = fls(ii | qq);
	unsigned int nb;
	s64 num, den, prod, d;
	s32 sin_q16, half, cos_q16;

	if (nb_max < 31)
		prod = (s64)b67_sqrt_near((u64)qq << (30 - nb_max)) *
		       b67_sqrt_near((u64)ii << (30 - nb_max));
	else
		prod = (s64)b67_sqrt_near(qq >> (nb_max - 30)) *
		       b67_sqrt_near(ii >> (nb_max - 30));
	num = b67_to_30_bits(-(s64)iq, nb_iq);
	if (nb_iq + 16 < nb_max)
		den = prod << (nb_max - nb_iq - 16);
	else
		den = prod >> (nb_iq + 16 - nb_max);
	sin_q16 = den ? b67_div_near(num, den) : 0;
	half = sin_q16 >> 1;
	cos_q16 = b67_sqrt_near((1 << 30) - (s64)half * half) << 1;
	*angle_out = b67_cordic_vector(sin_q16, cos_q16);

	d = (s64)qq - ii;
	nb = fls(abs(d));
	nb += nb & 1;
	num = b67_to_30_bits(d, nb);
	den = nb >= 11 ? ii >> (nb - 10) : (u64)ii << (10 - nb);
	*mag_out = den ? b67_sqrt_near(b67_div_near(num, den) +
					      (1 << 20))
		       : 1 << 10;
}

/*
 * The RX I/Q compensation of a mismatch in b67_iq_mismatch()'s form: a is
 * the magnitude times the sine of the angle, b + 2^10 the magnitude times
 * its cosine, each rounded to nearest.
 */
void b67_rx_iq_comp_mismatch(s32 angle, u32 mag, s16 *a_out, s16 *b_out)
{
	s32 cos_q16, sin_q16;

	b67_cordic_rotate(angle, &cos_q16, &sin_q16);
	*a_out = (s16)(((s64)mag * sin_q16 + (1 << 15)) >> 16);
	*b_out = (s16)((((s64)mag * cos_q16 + (1 << 15)) >> 16) - (1 << 10));
}
