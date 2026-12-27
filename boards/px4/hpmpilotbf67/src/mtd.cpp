#include <nuttx/config.h>
#include <board_config.h>
#include <px4_platform_common/px4_manifest.h>

#if defined(CONFIG_MTD)

static const px4_mtd_manifest_t board_mtd_config = {
	.nconfigs   = 0,
	.entries = {
	}
};

static const px4_mft_entry_s mtd_mft = {
	.type = MTD,
	.pmft = (void *) &board_mtd_config,
};

static const px4_mft_entry_s mft_mft = {
	.type = MFT,
	.pmft = (void *)NULL,
};

static const px4_mft_s mft = {
	.nmft = 2,
	.mfts = {
		&mtd_mft,
		&mft_mft,
	}
};

const px4_mft_s *board_get_manifest(void)
{
	return &mft;
}
#endif
