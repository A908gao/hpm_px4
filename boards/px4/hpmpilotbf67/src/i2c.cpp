#include <px4_arch/i2c_hw_description.h>
#include <drivers/drv_hrt.h>

#if defined(CONFIG_I2C)

void board_i2cbus_clear(uint32_t gpio_sda, uint32_t gpio_clk)
{
	px4_arch_configgpio(gpio_sda);
	px4_arch_configgpio(gpio_clk);

	for (uint32_t i = 0; i < 9; i++) {
		px4_arch_gpiowrite(gpio_clk, 1);

		for (uint32_t j = 0; j < 5000; j++) {
			__asm__ volatile("nop");
		}

		px4_arch_gpiowrite(gpio_clk, 0);

		for (uint32_t j = 0; j < 5000; j++) {
			__asm__ volatile("nop");
		}
	}

	px4_arch_unconfiggpio(gpio_sda);
	px4_arch_unconfiggpio(gpio_clk);
}

int hpm_i2cbus_pins_init(int port)
{
	if (port == 0) {
#if defined(CONFIG_HPM_I2C0)
		board_i2cbus_clear(GPIO_I2C0_SDA_GPIO, GPIO_I2C0_SCL_GPIO);
		px4_arch_configgpio(GPIO_I2C0_SCL);
		px4_arch_configgpio(GPIO_I2C0_SDA);
#endif
	}

	return 0;
}

constexpr px4_i2c_bus_t px4_i2c_buses[I2C_BUS_MAX_BUS_ITEMS] = {
	initI2CBusExternal(PX4_BUS_NUMBER_TO_PX4(0)),
	initI2CBusInternal(-1),
};

#endif
