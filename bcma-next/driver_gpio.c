/*
 * Broadcom specific AMBA
 * GPIO driver
 *
 * Copyright 2011, Broadcom Corporation
 * Copyright 2012, Hauke Mehrtens <hauke@hauke-m.de>
 *
 * Licensed under the GNU/GPL. See COPYING for details.
 */

#include "bcmn_private.h"
#include <linux/gpio/driver.h>
#include <linux/of.h>
#include <linux/property.h>
#include <bcma-next/bcmn.h>

static int bcmn_gpio_get_value(struct gpio_chip *chip, unsigned int gpio)
{
	struct bcmn_drv_cc *cc = gpiochip_get_data(chip);

	return !!bcmn_chipco_gpio_in(cc, BIT(gpio));
}

static int bcmn_gpio_set_value(struct gpio_chip *chip, unsigned int gpio,
			       int value)
{
	struct bcmn_drv_cc *cc = gpiochip_get_data(chip);

	bcmn_chipco_gpio_out(cc, BIT(gpio), value ? BIT(gpio) : 0);
	return 0;
}

static int bcmn_gpio_direction_input(struct gpio_chip *chip, unsigned int gpio)
{
	struct bcmn_drv_cc *cc = gpiochip_get_data(chip);

	bcmn_chipco_gpio_outen(cc, BIT(gpio), 0);
	return 0;
}

static int bcmn_gpio_direction_output(struct gpio_chip *chip,
				      unsigned int gpio, int value)
{
	struct bcmn_drv_cc *cc = gpiochip_get_data(chip);

	/* The level first, so that the pin never drives the old one */
	bcmn_chipco_gpio_out(cc, BIT(gpio), value ? BIT(gpio) : 0);
	bcmn_chipco_gpio_outen(cc, BIT(gpio), BIT(gpio));
	return 0;
}

/*
 * The ChipCommon GPIOs of a PCI card, with the card's firmware node: gpiolib
 * applies the gpio-hog children of the card's DT node when the chip is added.
 */
int bcmn_gpio_init(struct bcmn_drv_cc *cc)
{
	struct bcmn_bus *bus;
	struct gpio_chip *chip = &cc->gpio;
	int err;

	if (!cc->core || cc->core->bus->hosttype != BCMN_HOSTTYPE_PCI)
		return -ENOTSUPP;
	bus = cc->core->bus;

	chip->label		= "bcma_next_gpio";
	chip->owner		= THIS_MODULE;
	chip->get		= bcmn_gpio_get_value;
	chip->set		= bcmn_gpio_set_value;
	chip->direction_input	= bcmn_gpio_direction_input;
	chip->direction_output	= bcmn_gpio_direction_output;
	chip->parent		= bus->dev;
	chip->fwnode		= bus->mode_node ?
				  of_fwnode_handle(bus->mode_node) :
				  dev_fwnode(bus->dev);
	/* The kernel's bcma default: 32 only on some SoCs */
	chip->ngpio		= 16;
	chip->base		= -1;

	err = gpiochip_add_data(chip, cc);
	if (err)
		return err;
	cc->gpio_added = true;
	return 0;
}

int bcmn_gpio_unregister(struct bcmn_drv_cc *cc)
{
	if (!cc->gpio_added)
		return 0;
	gpiochip_remove(&cc->gpio);
	cc->gpio_added = false;
	return 0;
}
