# The chip's GPIOs on a PCI card

With GPIOLIB in the kernel, bcma-next registers the ChipCommon GPIOs of
each PCI card as a GPIO controller (`bcma-next/driver_gpio.c`), as the
kernel's bcma does (`drivers/bcma/driver_gpio.c`). The controller is added
after the bus has registered its cores, and removed when the bus goes
away. Other hosts (the BCM6362, the BCA SoCs) get no controller.

- Firmware node: the PCI device's. On a device tree board this is the
  card's node under its PCIe bridge, for example
  `pcie@0,0/wifi@0,0`.
- 16 lines, the kernel's bcma default (it gives 32 only to some SoCs).
- Operations: input, output, get, set. An output writes the level first,
  then enables the output.
- The controller does not touch the GPIO control, pull-up or pull-down
  registers.

A board that needs some of the chip's GPIOs at fixed levels describes them
as `gpio-hog` children of the card's node. gpiolib sets them when the
controller is added. The Aruba AP-344 selects the 5 GHz path of radio 0's
RF switch with GPIO 14 high and GPIO 15 low:

```dts
&pcie1 {
	pcie@0,0 {
		device_type = "pci";
		reg = <0x0 0x0 0x0 0x0 0x0>;
		#address-cells = <3>;
		#size-cells = <2>;
		ranges;

		wifi@0,0 {
			reg = <0x10000 0x0 0x0 0x0 0x0>;
			gpio-controller;
			#gpio-cells = <2>;

			rf-switch-gpio14-hog {
				gpio-hog;
				gpios = <14 GPIO_ACTIVE_HIGH>;
				output-high;
				line-name = "rf-switch-gpio14";
			};

			rf-switch-gpio15-hog {
				gpio-hog;
				gpios = <15 GPIO_ACTIVE_HIGH>;
				output-low;
				line-name = "rf-switch-gpio15";
			};
		};
	};
};
```
