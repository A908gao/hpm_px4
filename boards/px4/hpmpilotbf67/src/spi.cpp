#include <px4_arch/spi_hw_description.h>
#include <drivers/drv_sensor.h>
#include <nuttx/spi/spi.h>

#if defined(CONFIG_SPI)

void hpm_spibus_pins_init(int bus)
{
	switch (bus) {
	case 1:
#if defined(CONFIG_HPM_SPI1)
		px4_arch_configgpio(GPIO_SPI1_SCK);
		px4_arch_configgpio(GPIO_SPI1_MISO);
		px4_arch_configgpio(GPIO_SPI1_MOSI);
#endif
		break;

	case 2:
#if defined(CONFIG_HPM_SPI2)
		px4_arch_configgpio(GPIO_SPI2_SCK);
		px4_arch_configgpio(GPIO_SPI2_MISO);
		px4_arch_configgpio(GPIO_SPI2_MOSI);
#endif
		break;

	default:
		break;
	}
}

constexpr px4_spi_bus_t px4_spi_buses[SPI_BUS_MAX_BUS_ITEMS] = {
#ifdef CONFIG_HPM_SPI1
	initSPIBus(SPI::Bus::SPI1, {
		initSPIDevice(DRV_IMU_DEVTYPE_ICM20608G, SPI::CS{GPIO::PortE, GPIO::Pin3}),
	}),
#endif
#ifdef CONFIG_HPM_SPI2
	initSPIBus(SPI::Bus::SPI2, {
		initSPIDevice(SPIDEV_FLASH(0), SPI::CS{GPIO::PortA, GPIO::Pin26}),
	}),
#endif
};

#endif
