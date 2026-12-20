// SPDX-License-Identifier: GPL-2.0
/* The kernel functions the driver's files call, for the harness */
#include <linux/device.h>
#include <linux/delay.h>
#include <linux/math.h>
#include <linux/printk.h>
#include <linux/kstrtox.h>
#include <linux/string.h>
#include <linux/hex.h>
#include <linux/if_ether.h>
#include <linux/mutex.h>
#include <bcma-next/bcmn.h>

#include "harness.h"

void __const_udelay(unsigned long xloops)
{
}

void __udelay(unsigned long usecs)
{
}

void usleep_range_state(unsigned long min, unsigned long max,
			unsigned int state)
{
}

void msleep(unsigned int msecs)
{
}

void _dev_err(const struct device *dev, const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	h_vlog(fmt, &ap);
	va_end(ap);
}

void _dev_info(const struct device *dev, const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	h_vlog(fmt, &ap);
	va_end(ap);
}

void _dev_warn(const struct device *dev, const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	h_vlog(fmt, &ap);
	va_end(ap);
}

void __warn_printk(const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	h_vlog(fmt, &ap);
	va_end(ap);
}

unsigned long int_sqrt(unsigned long x)
{
	unsigned long r = 0, b = 1UL << (BITS_PER_LONG - 2);

	while (b > x)
		b >>= 2;
	while (b) {
		if (x >= r + b) {
			x -= r + b;
			r = (r >> 1) + b;
		} else {
			r >>= 1;
		}
		b >>= 2;
	}
	return r;
}

/* hweight8() of a value not known at build time */
unsigned int __sw_hweight32(unsigned int w)
{
	return __builtin_popcount(w);
}

/* What nvram/bcm47xx_sprom.c calls, for B67_NVRAM */

static int h_kstrto(const char *s, unsigned int base, long long lo,
		    long long hi, long long *res)
{
	char *end;
	long long v = h_strtoll(s, &end, base);

	if (end == s || (*end && *end != '\n') || v < lo || v > hi)
		return -EINVAL;
	*res = v;
	return 0;
}

int kstrtou8(const char *s, unsigned int base, u8 *res)
{
	long long v;
	int err = h_kstrto(s, base, 0, U8_MAX, &v);

	if (!err)
		*res = v;
	return err;
}

int kstrtos8(const char *s, unsigned int base, s8 *res)
{
	long long v;
	int err = h_kstrto(s, base, S8_MIN, S8_MAX, &v);

	if (!err)
		*res = v;
	return err;
}

int kstrtou16(const char *s, unsigned int base, u16 *res)
{
	long long v;
	int err = h_kstrto(s, base, 0, U16_MAX, &v);

	if (!err)
		*res = v;
	return err;
}

int kstrtouint(const char *s, unsigned int base, unsigned int *res)
{
	long long v;
	int err = h_kstrto(s, base, 0, UINT_MAX, &v);

	if (!err)
		*res = v;
	return err;
}

char *strim(char *s)
{
	char *end;

	while (*s == ' ' || *s == '\t' || *s == '\n')
		s++;
	end = s + strlen(s);
	while (end > s && (end[-1] == ' ' || end[-1] == '\t' || end[-1] == '\n'))
		*--end = '\0';
	return s;
}

char *strreplace(char *str, char old, char new)
{
	char *s = str;

	for (; *s; s++)
		if (*s == old)
			*s = new;
	return str;
}

int hex_to_bin(unsigned char ch)
{
	if (ch >= '0' && ch <= '9')
		return ch - '0';
	ch |= 0x20;
	return ch >= 'a' && ch <= 'f' ? ch - 'a' + 10 : -1;
}

bool mac_pton(const char *s, u8 *mac)
{
	int i;

	for (i = 0; i < ETH_ALEN; i++) {
		int hi = hex_to_bin(s[3 * i]), lo = hex_to_bin(s[3 * i + 1]);

		if (hi < 0 || lo < 0 || (i < ETH_ALEN - 1 && s[3 * i + 2] != ':'))
			return false;
		mac[i] = hi << 4 | lo;
	}
	return true;
}

void mutex_lock(struct mutex *lock)
{
}

void mutex_unlock(struct mutex *lock)
{
}

int _printk(const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	h_vlog(fmt, &ap);
	va_end(ap);
	return 0;
}

/* Only the parser's SoC path asks: the harness's bus is on PCI */
struct bcmn_device *bcmn_find_core_unit(struct bcmn_bus *bus, u16 coreid,
					 u8 unit)
{
	return NULL;
}
