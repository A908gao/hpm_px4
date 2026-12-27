#include <px4_platform_common/px4_config.h>

#include <stdint.h>

#include "hpm_iomux.h"
#include "hpm_soc.h"

int hpm_init_can_pins(int port)
{
	if (port == 0) {
		HPM_IOC->PAD[IOC_PAD_PB17].FUNC_CTL = IOC_PB17_FUNC_CTL_CAN0_RXD;
		HPM_IOC->PAD[IOC_PAD_PB15].FUNC_CTL = IOC_PB15_FUNC_CTL_CAN0_TXD;
	}

	return 0;
}
