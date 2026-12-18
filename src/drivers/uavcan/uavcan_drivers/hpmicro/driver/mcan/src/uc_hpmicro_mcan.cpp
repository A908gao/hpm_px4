/****************************************************************************
 *
 *   Copyright (C) 2020 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file uc_hpmicro_mcan.cpp
 *
 * HPMicro M_CAN driver for libuavcan (libdronecan v0).
 * Backed by the Bosch M_CAN IP exposed via hpm_mcan_drv.h on HPM6E80 and
 * other M_CAN-capable HPMicro SOCs.
 */

#include <cassert>
#include <cstring>
#include <uavcan_hpmicro_mcan/mcan.hpp>
#include <uavcan_hpmicro_mcan/clock.hpp>
#include "internal.hpp"

#include "hpm_soc.h"
#include "hpm_soc_irq.h"
#include "hpm_mcan_drv.h"
#include "hpm_clock_drv.h"
#include "hpm_ptpc_drv.h"

#if UAVCAN_HPMICRO_NUTTX
# include <nuttx/arch.h>
# include <nuttx/irq.h>
# include <arch/board/board.h>
# include <board_config.h>
#else
# error "Unknown OS"
#endif

static_assert(uavcan_hpmicro_mcan::hpmicro_mcan::CanCount == UAVCAN_HPMICRO_NUM_IFACES,
	      "CONFIG_BOARD_UAVCAN_INTERFACES must match enabled MCAN ports");
static_assert(UAVCAN_HPMICRO_NUM_IFACES <= uavcan::MaxCanIfaces, "Too many UAVCAN interfaces");

extern "C"
{
#if defined(HPM_MCAN0) && CONFIG_HPM_CAN0
	static int mcan1_irq(const int irq, void *, void *);
#endif
#if defined(HPM_MCAN1) && CONFIG_HPM_CAN1
	static int mcan2_irq(const int irq, void *, void *);
#endif
#if defined(HPM_MCAN2) && CONFIG_HPM_CAN2
	static int mcan3_irq(const int irq, void *, void *);
#endif
#if defined(HPM_MCAN3) && CONFIG_HPM_CAN3
	static int mcan4_irq(const int irq, void *, void *);
#endif
#if defined(HPM_MCAN4) && CONFIG_HPM_CAN4
	static int mcan5_irq(const int irq, void *, void *);
#endif
#if defined(HPM_MCAN5) && CONFIG_HPM_CAN5
	static int mcan6_irq(const int irq, void *, void *);
#endif
#if defined(HPM_MCAN6) && CONFIG_HPM_CAN6
	static int mcan7_irq(const int irq, void *, void *);
#endif
#if defined(HPM_MCAN7) && CONFIG_HPM_CAN7
	static int mcan8_irq(const int irq, void *, void *);
#endif
}

#if defined(MCAN_SOC_MSG_BUF_IN_AHB_RAM) && (MCAN_SOC_MSG_BUF_IN_AHB_RAM == 1)
#if defined(HPM_MCAN0)
ATTR_PLACE_AT(".ahb_sram") uint32_t mcan0_msg_buf[MCAN_MSG_BUF_SIZE_IN_WORDS];
#endif
#if defined(HPM_MCAN1)
ATTR_PLACE_AT(".ahb_sram") uint32_t mcan1_msg_buf[MCAN_MSG_BUF_SIZE_IN_WORDS];
#endif
#if defined(HPM_MCAN2)
ATTR_PLACE_AT(".ahb_sram") uint32_t mcan2_msg_buf[MCAN_MSG_BUF_SIZE_IN_WORDS];
#endif
#if defined(HPM_MCAN3)
ATTR_PLACE_AT(".ahb_sram") uint32_t mcan3_msg_buf[MCAN_MSG_BUF_SIZE_IN_WORDS];
#endif
#if defined(HPM_MCAN4)
ATTR_PLACE_AT(".ahb_sram") uint32_t mcan4_msg_buf[MCAN_MSG_BUF_SIZE_IN_WORDS];
#endif
#if defined(HPM_MCAN5)
ATTR_PLACE_AT(".ahb_sram") uint32_t mcan5_msg_buf[MCAN_MSG_BUF_SIZE_IN_WORDS];
#endif
#if defined(HPM_MCAN6)
ATTR_PLACE_AT(".ahb_sram") uint32_t mcan6_msg_buf[MCAN_MSG_BUF_SIZE_IN_WORDS];
#endif
#if defined(HPM_MCAN7)
ATTR_PLACE_AT(".ahb_sram") uint32_t mcan7_msg_buf[MCAN_MSG_BUF_SIZE_IN_WORDS];
#endif
#endif /* MCAN_SOC_MSG_BUF_IN_AHB_RAM */

typedef struct {
    MCAN_Type   *can_base;    /**< Peripheral base address (e.g. HPM_MCAN0)            */
    uint32_t     clock_freq;  /**< Source clock frequency in Hz; filled by main()       */
    uint32_t     irq_num;     /**< INTC IRQ number (e.g. IRQn_MCAN0)                   */
#if defined(MCAN_SOC_MSG_BUF_IN_AHB_RAM) && (MCAN_SOC_MSG_BUF_IN_AHB_RAM == 1)
    uint32_t     ram_base;    /**< Start address of the AHB-SRAM message buffer region  */
    uint32_t     ram_size;    /**< Size in bytes of the AHB-SRAM message buffer region  */
#endif
    clock_name_t clock_name;  /**< Clock subsystem name used for clock configuration    */
} can_info_t;

/*
 * M_CAN IR status bits used by this driver.
 *
 * These are taken straight from the SoC register header (hpm_mcan_regs.h, pulled
 * in through hpm_soc.h) so the values stay trivially auditable and this file
 * does not depend on any helper constants defined in mcan.hpp.
 */
static constexpr uint32_t IR_RF0N = MCAN_IR_RF0N_MASK;  /*!< RX FIFO 0 new message        */
static constexpr uint32_t IR_RF0F = MCAN_IR_RF0F_MASK;  /*!< RX FIFO 0 full               */
static constexpr uint32_t IR_RF0L = MCAN_IR_RF0L_MASK;  /*!< RX FIFO 0 message lost       */
static constexpr uint32_t IR_TEFN = MCAN_IR_TEFN_MASK;  /*!< TX event FIFO new entry      */
static constexpr uint32_t IR_TC   = MCAN_IR_TC_MASK;    /*!< Transmission completed       */
static constexpr uint32_t IR_TCF  = MCAN_IR_TCF_MASK;   /*!< Transmission cancelled       */
static constexpr uint32_t IR_BO   = MCAN_IR_BO_MASK;    /*!< Bus-off state change         */
static constexpr uint32_t IR_EW   = MCAN_IR_EW_MASK;    /*!< Error warning state change   */
static constexpr uint32_t IR_EP   = MCAN_IR_EP_MASK;    /*!< Error passive state change   */
static constexpr uint32_t IR_ELO  = MCAN_IR_ELO_MASK;   /*!< Error logging overflow       */
static constexpr uint32_t IR_PEA  = MCAN_IR_PEA_MASK;   /*!< Protocol err in arb phase    */
static constexpr uint32_t IR_PED  = MCAN_IR_PED_MASK;   /*!< Protocol err in data phase   */
static constexpr uint32_t IR_MRAF = MCAN_IR_MRAF_MASK;  /*!< Message RAM access failure   */
static constexpr uint32_t IR_TOO  = MCAN_IR_TOO_MASK;   /*!< Timeout occurred             */
static constexpr uint32_t IR_BEU  = MCAN_IR_BEU_MASK;   /*!< Uncorrected bit error        */

/*! Error-state related status bits.  Reading PSR/ECR once per ISR is required
 *  because PSR updates and ECR.CEL are consumed by the read. */
static constexpr uint32_t IR_ERROR_EVENTS = IR_EW | IR_EP | IR_ELO | IR_PEA | IR_PED;

/*! Purely diagnostic bits: they do not carry protocol state, only "something
 *  went wrong" information, and they are counted rather than acted upon. */
static constexpr uint32_t IR_DIAG_EVENTS  = IR_RF0L | IR_RF0F | IR_MRAF | IR_TOO | IR_BEU;

/*! Bits this driver explicitly acknowledges.  Anything outside this mask is
 *  deliberately left untouched so a future enable does not create an
 *  interrupt storm. */
static constexpr uint32_t IR_HANDLED_MASK = IR_RF0N | IR_TEFN | IR_TC | IR_TCF | IR_BO
                                          | IR_ERROR_EVENTS | IR_DIAG_EVENTS;

can_info_t s_can_info[] = {
#if defined(HPM_MCAN0)
    {
        .can_base = HPM_MCAN0,
        .irq_num = IRQn_MCAN0,
#if defined(MCAN_SOC_MSG_BUF_IN_AHB_RAM) && (MCAN_SOC_MSG_BUF_IN_AHB_RAM == 1)
        .ram_base = (uint32_t) &mcan0_msg_buf,
        .ram_size = sizeof(mcan0_msg_buf),
#endif
        .clock_name = clock_can0,
    },
#endif
#if defined(HPM_MCAN1)
    {
        .can_base = HPM_MCAN1,
        .irq_num = IRQn_MCAN1,
#if defined(MCAN_SOC_MSG_BUF_IN_AHB_RAM) && (MCAN_SOC_MSG_BUF_IN_AHB_RAM == 1)
        .ram_base = (uint32_t) &mcan1_msg_buf,
        .ram_size = sizeof(mcan1_msg_buf),
#endif
        .clock_name = clock_can1,
    },
#endif
#if defined(HPM_MCAN2)
    {
        .can_base = HPM_MCAN2,
        .irq_num = IRQn_MCAN2,
#if defined(MCAN_SOC_MSG_BUF_IN_AHB_RAM) && (MCAN_SOC_MSG_BUF_IN_AHB_RAM == 1)
        .ram_base = (uint32_t) &mcan2_msg_buf,
        .ram_size = sizeof(mcan2_msg_buf),
#endif
        .clock_name = clock_can2,
    },
#endif
#if defined(HPM_MCAN3)
    {
        .can_base = HPM_MCAN3,
        .irq_num = IRQn_MCAN3,
#if defined(MCAN_SOC_MSG_BUF_IN_AHB_RAM) && (MCAN_SOC_MSG_BUF_IN_AHB_RAM == 1)
        .ram_base = (uint32_t) &mcan3_msg_buf,
        .ram_size = sizeof(mcan3_msg_buf),
#endif
        .clock_name = clock_can3,
    },
#endif
#if defined(HPM_MCAN4)
    {
        .can_base = HPM_MCAN4,
        .irq_num = IRQn_MCAN4,
#if defined(MCAN_SOC_MSG_BUF_IN_AHB_RAM) && (MCAN_SOC_MSG_BUF_IN_AHB_RAM == 1)
        .ram_base = (uint32_t) &mcan4_msg_buf,
        .ram_size = sizeof(mcan4_msg_buf),
#endif
        .clock_name = clock_can4,
    },
#endif
#if defined(HPM_MCAN5)
    {
        .can_base = HPM_MCAN5,
        .irq_num = IRQn_MCAN5,
#if defined(MCAN_SOC_MSG_BUF_IN_AHB_RAM) && (MCAN_SOC_MSG_BUF_IN_AHB_RAM == 1)
        .ram_base = (uint32_t) &mcan5_msg_buf,
        .ram_size = sizeof(mcan5_msg_buf),
#endif
        .clock_name = clock_can5,
    },
#endif
#if defined(HPM_MCAN6)
    {
        .can_base = HPM_MCAN6,
        .irq_num = IRQn_MCAN6,
#if defined(MCAN_SOC_MSG_BUF_IN_AHB_RAM) && (MCAN_SOC_MSG_BUF_IN_AHB_RAM == 1)
        .ram_base = (uint32_t) &mcan6_msg_buf,
        .ram_size = sizeof(mcan6_msg_buf),
#endif
        .clock_name = clock_can6,
    },
#endif
#if defined(HPM_MCAN7)
    {
        .can_base = HPM_MCAN7,
        .irq_num = IRQn_MCAN7,
#if defined(MCAN_SOC_MSG_BUF_IN_AHB_RAM) && (MCAN_SOC_MSG_BUF_IN_AHB_RAM == 1)
        .ram_base = (uint32_t) &mcan7_msg_buf,
        .ram_size = sizeof(mcan7_msg_buf),
#endif
        .clock_name = clock_can7,
    },
#endif
};

namespace uavcan_hpmicro_mcan
{
namespace
{

/* ifaces[i] is the uavcan iface whose hardware backing is Can[i].  IRQ
 * handlers resolve MCAN base → iface index via findCanIndex() so handlers
 * don't need to know their own iface index at compile time. */
CanIface *ifaces[UAVCAN_HPMICRO_NUM_IFACES] = {
	UAVCAN_NULLPTR
#if UAVCAN_HPMICRO_NUM_IFACES > 1
	, UAVCAN_NULLPTR
#endif
#if UAVCAN_HPMICRO_NUM_IFACES > 2
	, UAVCAN_NULLPTR
#endif
#if UAVCAN_HPMICRO_NUM_IFACES > 3
	, UAVCAN_NULLPTR
#endif
#if UAVCAN_HPMICRO_NUM_IFACES > 4
	, UAVCAN_NULLPTR
#endif
#if UAVCAN_HPMICRO_NUM_IFACES > 5
	, UAVCAN_NULLPTR
#endif
#if UAVCAN_HPMICRO_NUM_IFACES > 6
	, UAVCAN_NULLPTR
#endif
#if UAVCAN_HPMICRO_NUM_IFACES > 7
	, UAVCAN_NULLPTR
#endif
};

inline void handleRxInterrupt(int iface)
{
	if (iface < 0 || ifaces[iface] == UAVCAN_NULLPTR) {
		return;
	}
	ifaces[iface]->handleRxInterrupt(iface);
}

/*
 * Convert a decoded MCAN timestamp into microseconds.
 * The 64-bit form is (seconds << 32) | nanoseconds, per the SDK contract.
 */
inline uavcan::uint64_t timestampToUSec(const mcan_timestamp_value_t &ts)
{
	/* UTC is unknown until setUtc()/adjustUtc(). Only the 64-bit PTPC
	 * seconds/nanoseconds format belongs to this clock domain; narrower
	 * timestamp counters cannot be interpreted as UTC microseconds. */
	const uavcan::uint64_t now = clock::getUtcUSecFromCanInterrupt();
	if (now == 0ULL) {
		return 0ULL;
	}

	if (ts.is_64bit) {
		const uavcan::uint64_t sec = ts.ts_64bit >> 32;
		const uavcan::uint64_t ns  = ts.ts_64bit & 0xFFFFFFFFULL;
		const uavcan::uint64_t usec = (sec * 1000000ULL) + (ns / 1000ULL);
		return usec != 0ULL && ns < 1000000000ULL ? usec : now;
	}
	return now;
}

/*
 * Common IRQ body shared by every MCAN instance.
 *
 * Ordering matters:
 *   1. Snapshot IR, then acknowledge only the bits we actually service.  Doing
 *      this first means a flag raised while we are draining a FIFO is not lost.
 *   2. Drain RX FIFO 0 completely.
 *   3. Drain TX event FIFO 0 completely (and pick up the TX timestamps).
 *   4. Consume PSR/ECR exactly once for error accounting.
 *   5. Recover from bus-off last, after the error snapshot has been taken.
 */
inline void handleMcanInterrupt(MCAN_Type *base)
{
	const uint32_t flags = base->IR;
	base->IR = flags & IR_HANDLED_MASK;

	const int iface = hpmicro_mcan::findCanIndex(base);
	if (iface < 0) {
		return;
	}
	CanIface *const iface_ptr = ifaces[iface];
	if (iface_ptr == UAVCAN_NULLPTR) {
		return;
	}

	if ((flags & IR_RF0N) != 0U) {
		handleRxInterrupt(iface);
	}

	if ((flags & (IR_TEFN | IR_TCF)) != 0U) {
		iface_ptr->serviceTxCompletions();
	}

	if ((flags & (IR_ERROR_EVENTS | IR_DIAG_EVENTS)) != 0U) {
		/* PSR must be read once: reading it is what allows a new LEC to be
		 * latched.  ECR must also be read once: reading it clears CEL. */
		mcan_protocol_status_t ps;
		mcan_error_count_t     ec;
		(void)mcan_parse_protocol_status(base->PSR, &ps);
		mcan_get_error_counter(base, &ec);

		const uavcan::uint32_t lost = ((flags & IR_RF0L) != 0U) ? 1U : 0U;
		iface_ptr->handleError(ps, ec, lost);
	}

	if ((flags & IR_BO) != 0U) {
		iface_ptr->handleBusOff();
	}
}

} /* anonymous namespace */

/*
 * CanIface::RxQueue
 */
void CanIface::RxQueue::registerOverflow()
{
	if (overflow_cnt_ < 0xFFFFFFFF) {
		overflow_cnt_++;
	}
}

void CanIface::RxQueue::push(const uavcan::CanFrame &frame, const uint64_t &utc_usec, uavcan::CanIOFlags flags)
{
	buf_[in_].frame    = frame;
	buf_[in_].utc_usec = utc_usec;
	buf_[in_].flags    = flags;
	in_++;

	if (in_ >= capacity_) {
		in_ = 0;
	}

	len_++;

	if (len_ > capacity_) {
		len_ = capacity_;
		registerOverflow();
		out_++;

		if (out_ >= capacity_) {
			out_ = 0;
		}
	}
}

void CanIface::RxQueue::pop(uavcan::CanFrame &out_frame, uavcan::uint64_t &out_utc_usec, uavcan::CanIOFlags &out_flags)
{
	if (len_ > 0) {
		out_frame    = buf_[out_].frame;
		out_utc_usec = buf_[out_].utc_usec;
		out_flags    = buf_[out_].flags;
		out_++;

		if (out_ >= capacity_) {
			out_ = 0;
		}

		len_--;
	} else {
		UAVCAN_ASSERT(0);
	}
}

void CanIface::RxQueue::reset()
{
	in_ = 0;
	out_ = 0;
	len_ = 0;
	overflow_cnt_ = 0;
}

/*
 * CanIface
 */

int CanIface::computeTimings(const uavcan::uint32_t target_bitrate, Timings &out_timings)
{
	(void)target_bitrate;
	(void)out_timings;
	/* Bitrate is handled by mcan_init internally; no manual timing computation needed. */
	return 0;
}

void CanIface::txFifoRemove(uavcan::uint8_t slot)
{
	for (uavcan::uint32_t j = 0; j < tx_fifo_len_; j++) {
		const uavcan::uint32_t idx = (tx_fifo_head_ + j) % NumTxMailboxes;
		if (tx_fifo_[idx] == slot) {
			for (uavcan::uint32_t k = j; (k + 1U) < tx_fifo_len_; k++) {
				const uavcan::uint32_t cur  = (tx_fifo_head_ + k) % NumTxMailboxes;
				const uavcan::uint32_t next = (tx_fifo_head_ + k + 1U) % NumTxMailboxes;
				tx_fifo_[cur] = tx_fifo_[next];
			}
			tx_fifo_tail_ = (tx_fifo_tail_ == 0U) ? (NumTxMailboxes - 1U) : (tx_fifo_tail_ - 1U);
			tx_fifo_len_--;
			return;
		}
	}
}

uavcan::int16_t CanIface::send(const uavcan::CanFrame &frame, uavcan::MonotonicTime tx_deadline,
			       uavcan::CanIOFlags flags)
{
	if (frame.isErrorFrame() || frame.dlc > 8) {
		return -ErrUnsupportedFrame;
	}

	CriticalSectionLocker lock;

	/*
	 * Reject if all software FIFO slots are occupied. We never queue
	 * more than NumTxMailboxes frames in flight.
	 */
	if (tx_fifo_len_ >= NumTxMailboxes) {
		return 0;
	}

	/* Find a free slot in pending_tx_[]. */
	uint8_t slot = 0xFF;
	for (uint8_t i = 0; i < NumTxMailboxes; i++) {
		if (!pending_tx_[i].pending) {
			slot = i;
			break;
		}
	}
	if (slot == 0xFF) {
		return 0;
	}

	/*
	 * Reject if hardware TX FIFO is full (race between the check above
	 * and the actual transmit request).
	 */
	if (mcan_is_txfifo_full(can_)) {
		return 0;
	}

	/* Hardware may already offer a buffer whose previous TX event has not
	 * been consumed. Do not overwrite its completion/cancellation state.
	 * Also serialize equal CAN IDs: queue mode breaks equal-priority ties
	 * by buffer index, not enqueue order. A reused lower index must not let
	 * a later DroneCAN fragment overtake an earlier fragment of the same ID.
	 */
	const uint32_t hardware_index = mcan_get_txfifo_put_index(can_);
	for (const auto &item : pending_tx_) {
		if (item.pending && (item.hardware_index == hardware_index || item.frame.id == frame.id)) {
			return 0;
		}
	}

	mcan_tx_frame_t tx_buf = {};
	if (frame.isExtended()) {
		tx_buf.use_ext_id = 1;
		tx_buf.ext_id     = frame.id & uavcan::CanFrame::MaskExtID;
	} else {
		tx_buf.use_ext_id = 0;
		tx_buf.std_id     = frame.id & uavcan::CanFrame::MaskStdID;
	}
	tx_buf.rtr         = frame.isRemoteTransmissionRequest() ? 1 : 0;
	tx_buf.dlc         = frame.dlc;
	tx_buf.canfd_frame = 0;

	/*
	 * CRITICAL: event_fifo_control must be set, otherwise the M_CAN never
	 * pushes a TX event element and IR.TEFN never fires — which would leave
	 * handleTxInterrupt() unreachable and the software TX FIFO permanently
	 * full.
	 *
	 * message_marker_l is echoed back in the TX event element, giving us a
	 * reliable slot <-> completion correlation. timestamp_capture_enable
	 * asks the TSU to latch a hardware timestamp for this frame.
	 */
	tx_buf.event_fifo_control       = 1U;
	tx_buf.message_marker_l         = slot;
	tx_buf.timestamp_capture_enable = 1U;

	for (uint8_t i = 0; i < frame.dlc; i++) {
		tx_buf.data_8[i] = frame.data[i];
	}

	/* In queue mode TFQPI can change when hardware finishes an older frame,
	 * even with CPU interrupts excluded. The SDK FIFO helper reads TFQPI once
	 * to write Message RAM and again to choose TXBAR. Those reads can select
	 * different buffers, transmitting an old header/marker from the latter.
	 * Pin the index checked above for BOTH the RAM write and TXBAR request.
	 */
	if (hardware_index >= NumTxMailboxes ||
	    mcan_is_transmit_request_pending(can_, hardware_index)) {
		return 0;
	}
	const uint32_t size_option = MCAN_TXESC_TBDS_GET(can_->TXESC);
	const uint32_t payload_size = size_option < 5U ? 8U + 4U * size_option :
				      32U + (size_option - 5U) * 16U;
	const uint32_t stride = MCAN_MESSAGE_HEADER_SIZE_IN_BYTES + payload_size;
	const uint32_t offset = MCAN_TXBC_TBSA_GET(can_->TXBC) << MCAN_TXBC_TBSA_SHIFT;
	volatile uint32_t *const message = reinterpret_cast<volatile uint32_t *>(
		mcan_get_ram_base(can_) + offset + stride * hardware_index);
	uint32_t header[2];
	memcpy(header, &tx_buf, sizeof(header));
	message[0] = header[0];
	message[1] = header[1];
	for (unsigned i = 0; i < (unsigned(frame.dlc) + 3U) / 4U; i++) {
		message[2U + i] = tx_buf.data_32[i];
	}
	/* Commit the Message RAM writes before the peripheral sees TXBAR. */
	__asm__ volatile("fence iorw, iorw" ::: "memory");
	mcan_send_add_request(can_, hardware_index);

	/* Push the slot index into the software FIFO so the TX event FIFO
	 * handler can map a TX-complete event back to a TxItem. */
	tx_fifo_[tx_fifo_tail_] = slot;
	tx_fifo_tail_ = (tx_fifo_tail_ + 1) % NumTxMailboxes;
	tx_fifo_len_++;

	TxItem &txi         = pending_tx_[slot];
	txi.deadline        = tx_deadline;
	txi.frame           = frame;
	txi.loopback        = (flags & uavcan::CanIOFlagLoopback) != 0;
	txi.abort_on_error  = (flags & uavcan::CanIOFlagAbortOnError) != 0;
	txi.index           = slot;
	txi.hardware_index  = static_cast<uavcan::uint8_t>(hardware_index);
	txi.pending         = true;
	txi.cancel_requested = false;

	if (slot > peak_tx_mailbox_index_) {
		peak_tx_mailbox_index_ = slot;
	}

	return 1;
}

uavcan::int16_t CanIface::receive(uavcan::CanFrame &out_frame, uavcan::MonotonicTime &out_ts_monotonic,
				  uavcan::UtcTime &out_ts_utc, uavcan::CanIOFlags &out_flags)
{
	out_ts_monotonic = clock::getMonotonic();
	uavcan::uint64_t utc_usec = 0;
	{
		CriticalSectionLocker lock;

		if (rx_queue_.getLength() == 0) {
			return 0;
		}

		rx_queue_.pop(out_frame, utc_usec, out_flags);
	}
	out_ts_utc = uavcan::UtcTime::fromUSec(utc_usec);
	return 1;
}

uavcan::int16_t CanIface::configureFilters(const uavcan::CanFilterConfig *filter_configs,
		uavcan::uint16_t num_configs)
{
	if (num_configs > NumFilters) {
		return -ErrFilterNumConfigs;
	}
	if (num_configs != 0 && filter_configs == UAVCAN_NULLPTR) {
		return -ErrLogic;
	}

	uavcan::uint16_t std_count = 0;
	uavcan::uint16_t ext_count = 0;

	{
		CriticalSectionLocker lock;

		(void)memset(std_filters_, 0, sizeof(std_filters_));
		(void)memset(ext_filters_, 0, sizeof(ext_filters_));
		for (auto &filter : std_filters_) {
			filter.can_id_type = MCAN_CAN_ID_TYPE_STANDARD;
		}
		for (auto &filter : ext_filters_) {
			filter.can_id_type = MCAN_CAN_ID_TYPE_EXTENDED;
		}

		for (uavcan::uint16_t i = 0; i < num_configs; i++) {
			const uavcan::CanFilterConfig *const cfg = filter_configs + i;
			const bool match_both = (cfg->mask & uavcan::CanFrame::FlagEFF) == 0;
			const bool is_ext = (cfg->id & uavcan::CanFrame::FlagEFF) != 0;

			if (is_ext || match_both) {
				mcan_filter_elem_t &filter = ext_filters_[ext_count++];
				filter.filter_id = cfg->id & uavcan::CanFrame::MaskExtID;
				filter.filter_mask = cfg->mask & uavcan::CanFrame::MaskExtID;
				filter.filter_type = MCAN_FILTER_TYPE_CLASSIC_FILTER;
				filter.filter_config = MCAN_FILTER_ELEM_CFG_STORE_IN_RX_FIFO0_IF_MATCH;
			}

			if (!is_ext || match_both) {
				mcan_filter_elem_t &filter = std_filters_[std_count++];
				filter.filter_id = cfg->id & uavcan::CanFrame::MaskStdID;
				filter.filter_mask = cfg->mask & uavcan::CanFrame::MaskStdID;
				filter.filter_type = MCAN_FILTER_TYPE_CLASSIC_FILTER;
				filter.filter_config = MCAN_FILTER_ELEM_CFG_STORE_IN_RX_FIFO0_IF_MATCH;
			}
		}

		can_->CCCR |= MCAN_CCCR_INIT_MASK;
		uint32_t retry_cnt = 10000UL;
		while ((can_->CCCR & MCAN_CCCR_INIT_MASK) == 0U) {
			if (retry_cnt == 0UL) {
				return -ErrCCCrINITNotSet;
			}
			retry_cnt--;
		}
		can_->CCCR |= MCAN_CCCR_CCE_MASK;

		hpm_stat_t status = status_success;

		/* Rewrite unused elements as disabled so shrinking a filter set
		 * cannot leave old acceptance rules active in message RAM.
		 */
		for (uavcan::uint16_t i = 0; i < MCAN_EXT_FILTER_ELEM_COUNT; i++) {
			status = mcan_set_filter_element(can_, &ext_filters_[i], i);
			if (status != status_success) {
				UAVCAN_HPMICRO_LOG("mcan:%d configureFilters ext[%u] failed: %d",
						   self_index_, unsigned(i), int(status));
				break;
			}
		}

		if (status == status_success) {
			for (uavcan::uint16_t i = 0; i < MCAN_STD_FILTER_ELEM_COUNT; i++) {
				status = mcan_set_filter_element(can_, &std_filters_[i], i);
				if (status != status_success) {
					UAVCAN_HPMICRO_LOG("mcan:%d configureFilters std[%u] failed: %d",
							   self_index_, unsigned(i), int(status));
					break;
				}
			}
		}

		if (status == status_success) {
			/* Like the other libuavcan backends, zero rules means accept all.
			 * With explicit rules, only matching frames may enter FIFO0.
			 */
			mcan_global_filter_config_t global = {};
			global.accept_non_matching_std_frame_option = num_configs == 0
				? MCAN_ACCEPT_NON_MATCHING_FRAME_OPTION_IN_RXFIFO0
				: MCAN_ACCEPT_NON_MATCHING_FRAME_OPTION_REJECT;
			global.accept_non_matching_ext_frame_option = global.accept_non_matching_std_frame_option;
			status = mcan_set_global_filter_config(can_, &global);
		}

		can_->CCCR &= ~MCAN_CCCR_INIT_MASK;
		retry_cnt = 10000UL;
		while ((can_->CCCR & MCAN_CCCR_INIT_MASK) != 0U) {
			if (retry_cnt-- == 0UL) {
				return -ErrCCCrINITNotCleared;
			}
		}

		if (status != status_success) {
			return -ErrLogic;
		}
	}

	return 0;
}

uint32_t CanIface::init_can_clock(MCAN_Type *ptr)
{
	uint32_t freq = 0;

#if defined(HPM_MCAN0)
	if (ptr == HPM_MCAN0) {
		clock_set_source_divider(clock_can0, clk_src_pll1_clk0, 10);
		clock_add_to_group(clock_can0, 0);
		freq = clock_get_frequency(clock_can0);
	}
#endif
#if defined(HPM_MCAN1)
	if (ptr == HPM_MCAN1) {
		clock_set_source_divider(clock_can1, clk_src_pll1_clk0, 10);
		clock_add_to_group(clock_can1, 0);
		freq = clock_get_frequency(clock_can1);
	}
#endif
#if defined(HPM_MCAN2)
	if (ptr == HPM_MCAN2) {
		clock_set_source_divider(clock_can2, clk_src_pll1_clk0, 10);
		clock_add_to_group(clock_can2, 0);
		freq = clock_get_frequency(clock_can2);
	}
#endif
#if defined(HPM_MCAN3)
	if (ptr == HPM_MCAN3) {
		clock_set_source_divider(clock_can3, clk_src_pll1_clk0, 10);
		clock_add_to_group(clock_can3, 0);
		freq = clock_get_frequency(clock_can3);
	}
#endif
#if defined(HPM_MCAN4)
	if (ptr == HPM_MCAN4) {
		clock_set_source_divider(clock_can4, clk_src_pll1_clk0, 10);
		clock_add_to_group(clock_can4, 0);
		freq = clock_get_frequency(clock_can4);
	}
#endif
#if defined(HPM_MCAN5)
	if (ptr == HPM_MCAN5) {
		clock_set_source_divider(clock_can5, clk_src_pll1_clk0, 10);
		clock_add_to_group(clock_can5, 0);
		freq = clock_get_frequency(clock_can5);
	}
#endif
#if defined(HPM_MCAN6)
	if (ptr == HPM_MCAN6) {
		clock_set_source_divider(clock_can6, clk_src_pll1_clk0, 10);
		clock_add_to_group(clock_can6, 0);
		freq = clock_get_frequency(clock_can6);
	}
#endif
#if defined(HPM_MCAN7)
	if (ptr == HPM_MCAN7) {
		clock_set_source_divider(clock_can7, clk_src_pll1_clk0, 10);
		clock_add_to_group(clock_can7, 0);
		freq = clock_get_frequency(clock_can7);
	}
#endif
	return freq;
}

#if defined(MCAN_SOC_MSG_BUF_IN_AHB_RAM) && (MCAN_SOC_MSG_BUF_IN_AHB_RAM == 1)
can_info_t *find_board_can_info(MCAN_Type *ptr)
{
    MCAN_Type *base = ptr;

    for (uint32_t i = 0; i < ARRAY_SIZE(s_can_info); i++) {
        if (s_can_info[i].can_base == base) {
            return &s_can_info[i];
        }
    }
    return NULL;
}
#endif

hpm_stat_t mcan_setup_msg_buf_by_info(can_info_t *info)
{
#if defined(MCAN_SOC_MSG_BUF_IN_AHB_RAM) && (MCAN_SOC_MSG_BUF_IN_AHB_RAM == 1)
    assert(info != NULL);
    mcan_msg_buf_attr_t attr = { info->ram_base, info->ram_size };
    hpm_stat_t status = mcan_set_msg_buf_attr(info->can_base, &attr);
    if (status != status_success) {
        UAVCAN_HPMICRO_LOG("Error was detected during setting message buffer attribute, please check the arguments");
        return status;
    }
#else
    (void)info;
#endif
    return status_success;
}

hpm_stat_t mcan_setup_msg_buf(MCAN_Type *ptr)
{
#if defined(MCAN_SOC_MSG_BUF_IN_AHB_RAM) && (MCAN_SOC_MSG_BUF_IN_AHB_RAM == 1)
    return mcan_setup_msg_buf_by_info(find_board_can_info(ptr));
#else
    return status_success;
#endif
}

int CanIface::init(const uavcan::uint32_t bitrate, const OperatingMode mode)
{
	rx_queue_.reset();
	error_cnt_ = 0;
	lost_rx_frames_ = 0;
	timed_out_tx_cnt_ = 0;
	served_aborts_cnt_ = 0;
	uavcan::fill_n(pending_tx_, NumTxMailboxes, TxItem());
	peak_tx_mailbox_index_ = 0;
	had_activity_ = false;
	tx_fifo_head_ = 0;
	tx_fifo_tail_ = 0;
	tx_fifo_len_  = 0;
	last_tx_ts_usec_ = 0ULL;
	hpm_stat_t status;

	Timings timings;
	const int timings_res = computeTimings(bitrate, timings);

	if (timings_res < 0) {
		return timings_res;
	}

	UAVCAN_HPMICRO_LOG("mcan:%d init, bitrate=%lu", self_index_, (unsigned long)bitrate);

	/* Pin mux and PTPC routing use the physical port, not the UAVCAN index. */
	const uint32_t can_idx = mcan_get_instance_from_base(can_);
	const int pin_status = hpm_init_mcan_pins(static_cast<int>(can_idx));

	if (pin_status < 0) {
		UAVCAN_HPMICRO_LOG("MCAN%u pin mux failed: %d", unsigned(can_idx), pin_status);
		return pin_status;
	}

	/* Bring up peripheral clock */
	uint32_t can_src_clk_freq = init_can_clock(can_);
	if (can_src_clk_freq == 0) {
		UAVCAN_HPMICRO_LOG("mcan:%d clock init failed", self_index_);
		return -ErrLogic;
	}

	/* The system clock owns PTPC0 initialization and UTC adjustment. Never
	 * reset its epoch here when adding or restarting a CAN interface. */
	(void)SystemClock::instance();

	/*
	 * Route PTPC0 to *this* MCAN instance's TSU.  Routing is per-instance
	 * (HPM_PTPC->TIME_SEL bit per CAN), so each iface must redo it on init
	 * even though PTPC0 itself is shared.
	 */
	{
		status = ptpc_set_timer_output(HPM_PTPC, (uint8_t)can_idx, false);
		if (status != status_success) {
			UAVCAN_HPMICRO_LOG("mcan:%d ptpc_set_timer_output failed: %d",
					   self_index_, (int)status);
			return -ErrLogic;
		}
	}

	status = mcan_setup_msg_buf(can_);
	if (status != status_success) {
		return status;
	}

	/* Build a default M_CAN config and override the parts we care about. */
	mcan_get_default_config(can_, &can_config_);
	can_config_.mode = mode == SilentMode ? mcan_mode_listen_only : mcan_mode_normal;
	can_config_.baudrate = bitrate;

	/* Use exactly the filter banks and TX slots managed by this driver.
	 * Queue mode arbitrates pending frames by CAN ID instead of insertion
	 * order, so a low-priority frame cannot block later control traffic.
	 */
	can_config_.ram_config.std_filter_elem_count = MCAN_STD_FILTER_ELEM_COUNT;
	can_config_.ram_config.ext_filter_elem_count = MCAN_EXT_FILTER_ELEM_COUNT;
	can_config_.ram_config.txbuf_dedicated_txbuf_elem_count = 0;
	can_config_.ram_config.txbuf_fifo_or_queue_elem_count = MCAN_TX_FIFO_ELEM_COUNT;
	can_config_.ram_config.txfifo_or_txqueue_mode = MCAN_TXBUF_OPERATION_MODE_QUEUE;
	can_config_.ram_config.tx_evt_fifo_elem_count = MCAN_TX_EVT_FIFO_ELEM_COUNT;
	can_config_.ram_config.rxfifos[0].elem_count = MCAN_RXFIFO0_ELEM_COUNT;
	can_config_.ram_config.rxfifos[1].enable = false;
	can_config_.ram_config.enable_rxbuf = false;

	/* Initialize every reserved filter element, including unused slots in
	 * NOLOAD AHB SRAM. Accept all until the stack installs explicit rules,
	 * which also allows listen-only bitrate detection to observe traffic.
	 */
	(void)memset(std_filters_, 0, sizeof(std_filters_));
	(void)memset(ext_filters_, 0, sizeof(ext_filters_));
	for (auto &filter : std_filters_) {
		filter.can_id_type = MCAN_CAN_ID_TYPE_STANDARD;
	}
	for (auto &filter : ext_filters_) {
		filter.can_id_type = MCAN_CAN_ID_TYPE_EXTENDED;
	}
	can_config_.all_filters_config.std_id_filter_list.filter_elem_list = std_filters_;
	can_config_.all_filters_config.std_id_filter_list.mcan_filter_elem_count = MCAN_STD_FILTER_ELEM_COUNT;
	can_config_.all_filters_config.ext_id_filter_list.filter_elem_list = ext_filters_;
	can_config_.all_filters_config.ext_id_filter_list.mcan_filter_elem_count = MCAN_EXT_FILTER_ELEM_COUNT;

	/*
	 * NOTE: MCAN_EVENT_TRANSMIT (= IR.TC) is intentionally NOT enabled.
	 * TX completion is signalled through IR.TEFN instead, which carries the
	 * message marker and the hardware timestamp.  Enabling both would cause a
	 * second, useless interrupt per frame and complicate flag handling.
	 */
	can_config_.interrupt_mask = MCAN_EVENT_RECEIVE
	                           | MCAN_EVENT_ERROR
	                           | MCAN_INT_TX_EVT_FIFO_NEW_ENTRY
	                           | MCAN_INT_TX_CANCEL_FINISHED
	                           | MCAN_INT_RXFIFO0_MSG_LOST
	                           | MCAN_INT_ERROR_LOGGING_OVERFLOW;
	can_config_.txbuf_trans_interrupt_mask = 0UL;
	can_config_.txbuf_cancel_finish_interrupt_mask = ~0UL;

	/* Only the 8-bit message marker is used, so keep the wide-marker mode off. */
	can_config_.enable_wide_message_marker = false;

	can_config_.use_timestamping_unit                = true;
	can_config_.tsu_config.prescaler                 = 1U;
	can_config_.tsu_config.enable_tsu                = true;
	can_config_.tsu_config.capture_on_sof            = false;
	can_config_.tsu_config.use_ext_timebase          = true;
#if defined(MCAN_SOC_TSU_SRC_TWO_STAGES) && (MCAN_SOC_TSU_SRC_TWO_STAGES == 1)
	can_config_.tsu_config.ext_timebase_src          = MCAN_TSU_EXT_TIMEBASE_SRC_TBSEL_0;
	can_config_.tsu_config.tbsel_option               = MCAN_TSU_TBSEL_PTPC0;
#endif
	can_config_.tsu_config.enable_64bit_timestamp    = true;

	can_config_.timestamp_cfg.counter_prescaler     = 1;
	can_config_.timestamp_cfg.timestamp_selection   = MCAN_TIMESTAMP_SEL_EXT_TS_VAL_USED;

	status = mcan_init(can_, &can_config_, can_src_clk_freq);
	if (status != status_success) {
		UAVCAN_HPMICRO_LOG("mcan:%d mcan_init failed: %d", self_index_, (int)status);
		return -1;
	}

	ts_counter_prescaler_ = can_config_.timestamp_cfg.counter_prescaler;
	ts_tsu_prescaler_     = can_config_.tsu_config.prescaler;
	ts_ahb_freq_hz_       = can_src_clk_freq;

	return 0;
}
void CanIface::handleTxInterrupt(uavcan::uint8_t message_marker, uavcan::uint64_t tx_ts_usec)
{
	last_tx_ts_usec_ = tx_ts_usec;

	TxItem *txi = UAVCAN_NULLPTR;

	/*
	 * Preferred path: the hardware echoed back the slot number we stored in
	 * message_marker_l.  This stays correct even if completions arrive out of
	 * order (cancellations, retransmissions).
	 */
	if ((message_marker < NumTxMailboxes) && pending_tx_[message_marker].pending) {
		txi = &pending_tx_[message_marker];
		txFifoRemove(message_marker);
	}

	if (txi != UAVCAN_NULLPTR) {
		if (txi->loopback) {
			/* Missing captures fall back to current PTPC0 UTC, never to
			 * the independent GPTMR monotonic/deadline clock. */
			uavcan::uint64_t loopback_ts = tx_ts_usec;
			if (loopback_ts == 0ULL) {
				loopback_ts = clock::getUtcUSecFromCanInterrupt();
			}
			rx_queue_.push(txi->frame, loopback_ts, uavcan::CanIOFlagLoopback);
		}

		txi->pending = false;
		txi->cancel_requested = false;
		had_activity_ = true;
		update_event_.signalFromInterrupt();
	}
}

void CanIface::requestTxCancellation(uavcan::uint8_t slot, bool timed_out)
{
	TxItem &txi = pending_tx_[slot];
	if (!txi.pending || txi.cancel_requested ||
	    !mcan_is_transmit_request_pending(can_, txi.hardware_index)) {
		return;
	}

	txi.cancel_requested = true;
	mcan_cancel_tx_buf_send_request(can_, txi.hardware_index);
	if (timed_out) {
		error_cnt_++;
		timed_out_tx_cnt_++;
	} else {
		served_aborts_cnt_++;
	}
}

void CanIface::serviceTxCompletions()
{
	/* A cancellation may lose the race to a successful transmission (event
	 * type 2). Both transmitted event types carry a valid marker/loopback.
	 * Drain them before looking at TXBCF, and retain slots with TXBTO set
	 * until their event is consumed. Never guess the slot from FIFO order. */
	mcan_tx_event_fifo_elem_t event;
	while (mcan_read_tx_evt_fifo(can_, &event) == status_success) {
		if (event.event_type != 1U && event.event_type != 2U) {
			continue;
		}
		uavcan::uint64_t ts_usec = 0;
		mcan_timestamp_value_t ts;
		if (event.tx_timestamp_captured != 0U &&
		    mcan_get_timestamp_from_tx_event(can_, &event, &ts) == status_success) {
			ts_usec = timestampToUSec(ts);
		}
		handleTxInterrupt(static_cast<uavcan::uint8_t>(event.message_marker), ts_usec);
	}

	bool released = false;
	for (uavcan::uint8_t i = 0; i < NumTxMailboxes; i++) {
		TxItem &txi = pending_tx_[i];
		if (txi.pending && txi.cancel_requested &&
		    !mcan_is_transmit_request_pending(can_, txi.hardware_index) &&
		    mcan_is_tx_buf_cancellation_finished(can_, txi.hardware_index) &&
		    !mcan_is_transmit_occurred(can_, txi.hardware_index)) {
			txi.pending = false;
			txi.cancel_requested = false;
			txFifoRemove(i);
			released = true;
		}
	}
	if (released) {
		update_event_.signalFromInterrupt();
	}
}

void CanIface::handleBusOff()
{
	/*
	 * Runtime restart: enter INIT, then leave INIT so the node counts 11
	 * recessive bits and re-engages the bus.  HPM6E80's M_CAN does not expose
	 * CCCR.BOC, so a manual INIT dance is the only way to clear the bus-off
	 * latch from software.
	 */
	(void)tryRecoverFromBusOff();
	had_activity_ = true;
	update_event_.signalFromInterrupt();
}

bool CanIface::tryRecoverFromBusOff()
{
	if (can_ == UAVCAN_NULLPTR) {
		return false;
	}

	mcan_enter_init_mode(can_);
	const uint32_t retry_cnt = 10000UL;
	uint32_t waited = 0UL;
	while (((can_->CCCR & MCAN_CCCR_INIT_MASK) == 0U) && (waited < retry_cnt)) {
		waited++;
	}
	if ((can_->CCCR & MCAN_CCCR_INIT_MASK) == 0U) {
		return false;
	}

	mcan_enter_normal_mode(can_);
	return true;
}

void CanIface::handleError(const mcan_protocol_status_t &ps, const mcan_error_count_t &ec,
			   uavcan::uint32_t lost_frames)
{
	if (lost_frames > 0U) {
		error_cnt_      += lost_frames;
		lost_rx_frames_ += lost_frames;
	}

	const bool protocol_error = ps.last_error_code > mcan_last_error_code_no_error &&
				    ps.last_error_code < mcan_last_error_code_no_change;
	if (protocol_error || ec.can_error_logging_count != 0U) {
		/* One protocol error notification per maintenance cycle is enough.
		 * Without an ACK, retransmissions otherwise cause thousands of IRQs
		 * and ScheduleNow calls per second. RX, TX completion and error-state
		 * transitions remain enabled. select() polls and rearms PEA/PED. */
		mcan_disable_interrupts(can_, IR_PEA | IR_PED);
		for (uavcan::uint8_t i = 0; i < NumTxMailboxes; i++) {
			TxItem &txi = pending_tx_[i];
			if (txi.pending && txi.abort_on_error) {
				requestTxCancellation(i, false);
			}
		}
	}
	/* Error-only notifications do not release a TX slot or add RX data.
	 * Actual cancellations wake the node through TCF, state recovery through
	 * handleBusOff(), and all other maintenance retains the periodic tick. */
}

void CanIface::handleRxInterrupt(uavcan::uint8_t iface_index)
{
	(void)iface_index;
	hpm_stat_t status = status_success;
	mcan_timestamp_value_t timestamp;
	MCAN_Type *ptr = get_can();
	if (ptr == UAVCAN_NULLPTR) {
		UAVCAN_ASSERT(0);
		return;
	}

	mcan_rx_message_t rx_msg;

	/*
	 * Re-read RXF0S on every iteration.  A cached snapshot would keep the loop
	 * alive after the FIFO has been drained, and the "empty" return from
	 * mcan_read_rxfifo() must break out of the loop rather than return from
	 * the function — otherwise signalFromInterrupt() below is skipped and the
	 * frames just queued never wake the select() waiter.
	 */
	while (MCAN_RXF0S_F0FL_GET(ptr->RXF0S) != 0U) {
		status = mcan_read_rxfifo(ptr, 0, &rx_msg);
		if (status != status_success) {
			break;
		}

		uavcan::uint64_t utc_usec = clock::getUtcUSecFromCanInterrupt();
		status = mcan_get_timestamp_from_received_message(ptr, &rx_msg, &timestamp);
		if (status == status_success) {
			utc_usec = timestampToUSec(timestamp);
		}

		uavcan::CanFrame frame;

		/* Clear the full 8-byte payload so unused bytes never leak stale data. */
		for (uavcan::uint8_t i = 0; i < 8U; i++) {
			frame.data[i] = 0U;
		}

		if (rx_msg.use_ext_id) {
			frame.id = (rx_msg.ext_id & uavcan::CanFrame::MaskExtID);
			frame.id |= uavcan::CanFrame::FlagEFF;
		} else {
			frame.id = rx_msg.std_id & uavcan::CanFrame::MaskStdID;
		}
		if (rx_msg.rtr) {
			frame.id |= uavcan::CanFrame::FlagRTR;
		}
		if (rx_msg.error_state_indicator) {
			frame.id |= uavcan::CanFrame::FlagERR;
		}
		frame.dlc = rx_msg.dlc;

		const uavcan::uint8_t copy_bytes = (rx_msg.dlc <= 8U) ? rx_msg.dlc : 8U;
		for (uavcan::uint8_t i = 0; i < copy_bytes; i++) {
			frame.data[i] = rx_msg.data_8[i];
		}

		rx_queue_.push(frame, utc_usec, 0);
		had_activity_ = true;
	}

	update_event_.signalFromInterrupt();
}

void CanIface::pollErrorFlagsFromISR()
{
	/* Consume error state once, including errors accumulated while protocol
	 * IRQs were masked. Do not clear RX/TX or error-state transition flags. */
	can_->IR = IR_PEA | IR_PED;
	mcan_protocol_status_t ps;
	mcan_error_count_t errs;
	(void)mcan_parse_protocol_status(can_->PSR, &ps);
	mcan_get_error_counter(can_, &errs);
	handleError(ps, errs, 0);
	mcan_enable_interrupts(can_, IR_PEA | IR_PED);
}

void CanIface::discardTimedOutTxMailboxes(uavcan::MonotonicTime current_time)
{
	CriticalSectionLocker lock;
	serviceTxCompletions();

	for (uint8_t i = 0; i < NumTxMailboxes; i++) {
		TxItem &txi = pending_tx_[i];
		if (!txi.pending || txi.deadline >= current_time) {
			continue;
		}

		requestTxCancellation(i, true);
	}
}

bool CanIface::canAcceptNewTxFrame(const uavcan::CanFrame &frame) const
{
	CriticalSectionLocker lock;
	if (tx_fifo_len_ >= NumTxMailboxes) {
		return false;
	}
	if (mcan_is_txfifo_full(can_)) {
		return false;
	}
	const uint32_t hardware_index = mcan_get_txfifo_put_index(can_);
	for (const auto &item : pending_tx_) {
		/* Keep the readiness test consistent with send()'s ordering guard. */
		if (item.pending && (item.hardware_index == hardware_index || item.frame.id == frame.id)) {
			return false;
		}
	}
	return true;
}

bool CanIface::isRxBufferEmpty() const
{
	CriticalSectionLocker lock;
	return rx_queue_.getLength() == 0;
}

uavcan::uint64_t CanIface::getErrorCount() const
{
	CriticalSectionLocker lock;
	return error_cnt_ + rx_queue_.getOverflowCount();
}

unsigned CanIface::getRxQueueLength() const
{
	CriticalSectionLocker lock;
	return rx_queue_.getLength();
}

bool CanIface::hadActivity()
{
	CriticalSectionLocker lock;
	const bool ret = had_activity_;
	had_activity_ = false;
	return ret;
}

/*
 * CanDriver
 */
uavcan::CanSelectMasks CanDriver::makeSelectMasks(const uavcan::CanFrame * (& pending_tx)[uavcan::MaxCanIfaces]) const
{
	uavcan::CanSelectMasks msk;

	for (uint8_t i = 0; i < num_ifaces_; i++) {
		msk.read |= (ifaces[i]->isRxBufferEmpty() ? 0 : 1) << i;

		if (pending_tx[i] != UAVCAN_NULLPTR) {
			msk.write |= (ifaces[i]->canAcceptNewTxFrame(*pending_tx[i]) ? 1 : 0) << i;
		}
	}

	return msk;
}

bool CanDriver::hasReadableInterfaces() const
{
	for (uint8_t i = 0; i < num_ifaces_; i++) {
		if (!ifaces[i]->isRxBufferEmpty()) {
			return true;
		}
	}
	return false;
}

uavcan::int16_t CanDriver::select(uavcan::CanSelectMasks &inout_masks,
				  const uavcan::CanFrame * (& pending_tx)[uavcan::MaxCanIfaces],
				  const uavcan::MonotonicTime blocking_deadline)
{
	const uavcan::CanSelectMasks in_masks = inout_masks;
	const uavcan::MonotonicTime time = clock::getMonotonic();

	if0_.discardTimedOutTxMailboxes(time);
	{
		CriticalSectionLocker cs_locker;
		if0_.pollErrorFlagsFromISR();
	}

#if UAVCAN_HPMICRO_NUM_IFACES > 1
	if1_.discardTimedOutTxMailboxes(time);
	{
		CriticalSectionLocker cs_locker;
		if1_.pollErrorFlagsFromISR();
	}
#endif

#if UAVCAN_HPMICRO_NUM_IFACES > 2
	if2_.discardTimedOutTxMailboxes(time);
	{
		CriticalSectionLocker cs_locker;
		if2_.pollErrorFlagsFromISR();
	}
#endif

#if UAVCAN_HPMICRO_NUM_IFACES > 3
	if3_.discardTimedOutTxMailboxes(time);
	{
		CriticalSectionLocker cs_locker;
		if3_.pollErrorFlagsFromISR();
	}
#endif

#if UAVCAN_HPMICRO_NUM_IFACES > 4
	if4_.discardTimedOutTxMailboxes(time);
	{
		CriticalSectionLocker cs_locker;
		if4_.pollErrorFlagsFromISR();
	}
#endif

#if UAVCAN_HPMICRO_NUM_IFACES > 5
	if5_.discardTimedOutTxMailboxes(time);
	{
		CriticalSectionLocker cs_locker;
		if5_.pollErrorFlagsFromISR();
	}
#endif

#if UAVCAN_HPMICRO_NUM_IFACES > 6
	if6_.discardTimedOutTxMailboxes(time);
	{
		CriticalSectionLocker cs_locker;
		if6_.pollErrorFlagsFromISR();
	}
#endif

#if UAVCAN_HPMICRO_NUM_IFACES > 7
	if7_.discardTimedOutTxMailboxes(time);
	{
		CriticalSectionLocker cs_locker;
		if7_.pollErrorFlagsFromISR();
	}
#endif

	inout_masks = makeSelectMasks(pending_tx);

	if ((inout_masks.read  & in_masks.read)  != 0 ||
	    (inout_masks.write & in_masks.write) != 0) {
		return 1;
	}

	(void)update_event_.wait(blocking_deadline - time);
	inout_masks = makeSelectMasks(pending_tx);
	return 1;
}

void CanDriver::initOnce()
{
	/*
	 * Attach one IRQ per MCAN instance the user enabled via
	 * CONFIG_HPM_CANx.  Each handler is declared/defined only if the
	 * matching MCAN is compiled in (see forward decls above), so this
	 * block must use the same guards — otherwise the linker would see a
	 * reference to an undefined symbol.
	 */
#if UAVCAN_HPMICRO_NUTTX
# define IRQ_ATTACH(irq, handler)                          \
	{                                                      \
		const int res = irq_attach(irq, handler, NULL);    \
		(void)res;                                         \
		assert(res >= 0);                                  \
		up_enable_irq(irq);                                \
	}
#if defined(HPM_MCAN0) && CONFIG_HPM_CAN0
	IRQ_ATTACH(HPM_IRQn_MCAN0, mcan1_irq);
#endif
#if defined(HPM_MCAN1) && CONFIG_HPM_CAN1
	IRQ_ATTACH(HPM_IRQn_MCAN1, mcan2_irq);
#endif
#if defined(HPM_MCAN2) && CONFIG_HPM_CAN2
	IRQ_ATTACH(HPM_IRQn_MCAN2, mcan3_irq);
#endif
#if defined(HPM_MCAN3) && CONFIG_HPM_CAN3
	IRQ_ATTACH(HPM_IRQn_MCAN3, mcan4_irq);
#endif
#if defined(HPM_MCAN4) && CONFIG_HPM_CAN4
	IRQ_ATTACH(HPM_IRQn_MCAN4, mcan5_irq);
#endif
#if defined(HPM_MCAN5) && CONFIG_HPM_CAN5
	IRQ_ATTACH(HPM_IRQn_MCAN5, mcan6_irq);
#endif
#if defined(HPM_MCAN6) && CONFIG_HPM_CAN6
	IRQ_ATTACH(HPM_IRQn_MCAN6, mcan7_irq);
#endif
#if defined(HPM_MCAN7) && CONFIG_HPM_CAN7
	IRQ_ATTACH(HPM_IRQn_MCAN7, mcan8_irq);
#endif
# undef IRQ_ATTACH
#endif
}

int CanDriver::init(const uavcan::uint32_t bitrate, const CanIface::OperatingMode mode,
		    const uavcan::uint32_t enabledInterfaces)
{
	int res = 0;

	enabledInterfaces_ = enabledInterfaces;

	UAVCAN_HPMICRO_LOG("Bitrate %lu mode %d", static_cast<unsigned long>(bitrate), static_cast<int>(mode));

	static bool initialized_once = false;

	if (!initialized_once) {
		initialized_once = true;
		UAVCAN_HPMICRO_LOG("First initialization");
		initOnce();
	}

	/*
	 * MCAN0
	 */
	if (enabledInterfaces_ & 1) {
		num_ifaces_ = 1;
		UAVCAN_HPMICRO_LOG("Initing iface 0...");
		ifaces[0] = &if0_;
		if0_.set_bitrate(bitrate);
		res = if0_.init(bitrate, mode);

		if (res < 0) {
			UAVCAN_HPMICRO_LOG("Iface 0 init failed %i", res);
			ifaces[0] = UAVCAN_NULLPTR;
			goto fail;
		}
	}

#if UAVCAN_HPMICRO_NUM_IFACES > 1
	if (enabledInterfaces_ & 2) {
		num_ifaces_ = 2;
		UAVCAN_HPMICRO_LOG("Initing iface 1...");
		ifaces[1] = &if1_;
		if1_.set_bitrate(bitrate);
		res = if1_.init(bitrate, mode);

		if (res < 0) {
			UAVCAN_HPMICRO_LOG("Iface 1 init failed %i", res);
			ifaces[1] = UAVCAN_NULLPTR;
			goto fail;
		}
	}
#endif

#if UAVCAN_HPMICRO_NUM_IFACES > 2
	if (enabledInterfaces_ & 4) {
		num_ifaces_ = 3;
		UAVCAN_HPMICRO_LOG("Initing iface 2...");
		ifaces[2] = &if2_;
		if2_.set_bitrate(bitrate);
		res = if2_.init(bitrate, mode);

		if (res < 0) {
			UAVCAN_HPMICRO_LOG("Iface 2 init failed %i", res);
			ifaces[2] = UAVCAN_NULLPTR;
			goto fail;
		}
	}
#endif

#if UAVCAN_HPMICRO_NUM_IFACES > 3
	if (enabledInterfaces_ & 8) {
		num_ifaces_ = 4;
		UAVCAN_HPMICRO_LOG("Initing iface 3...");
		ifaces[3] = &if3_;
		if3_.set_bitrate(bitrate);
		res = if3_.init(bitrate, mode);

		if (res < 0) {
			UAVCAN_HPMICRO_LOG("Iface 3 init failed %i", res);
			ifaces[3] = UAVCAN_NULLPTR;
			goto fail;
		}
	}
#endif

#if UAVCAN_HPMICRO_NUM_IFACES > 4
	if (enabledInterfaces_ & 16) {
		num_ifaces_ = 5;
		UAVCAN_HPMICRO_LOG("Initing iface 4...");
		ifaces[4] = &if4_;
		if4_.set_bitrate(bitrate);
		res = if4_.init(bitrate, mode);

		if (res < 0) {
			UAVCAN_HPMICRO_LOG("Iface 4 init failed %i", res);
			ifaces[4] = UAVCAN_NULLPTR;
			goto fail;
		}
	}
#endif

#if UAVCAN_HPMICRO_NUM_IFACES > 5
	if (enabledInterfaces_ & 32) {
		num_ifaces_ = 6;
		UAVCAN_HPMICRO_LOG("Initing iface 5...");
		ifaces[5] = &if5_;
		if5_.set_bitrate(bitrate);
		res = if5_.init(bitrate, mode);

		if (res < 0) {
			UAVCAN_HPMICRO_LOG("Iface 5 init failed %i", res);
			ifaces[5] = UAVCAN_NULLPTR;
			goto fail;
		}
	}
#endif

#if UAVCAN_HPMICRO_NUM_IFACES > 6
	if (enabledInterfaces_ & 64) {
		num_ifaces_ = 7;
		UAVCAN_HPMICRO_LOG("Initing iface 6...");
		ifaces[6] = &if6_;
		if6_.set_bitrate(bitrate);
		res = if6_.init(bitrate, mode);

		if (res < 0) {
			UAVCAN_HPMICRO_LOG("Iface 6 init failed %i", res);
			ifaces[6] = UAVCAN_NULLPTR;
			goto fail;
		}
	}
#endif

#if UAVCAN_HPMICRO_NUM_IFACES > 7
	if (enabledInterfaces_ & 128) {
		num_ifaces_ = 8;
		UAVCAN_HPMICRO_LOG("Initing iface 7...");
		ifaces[7] = &if7_;
		if7_.set_bitrate(bitrate);
		res = if7_.init(bitrate, mode);

		if (res < 0) {
			UAVCAN_HPMICRO_LOG("Iface 7 init failed %i", res);
			ifaces[7] = UAVCAN_NULLPTR;
			goto fail;
		}
	}
#endif

	UAVCAN_HPMICRO_LOG("MCAN drv init OK");
	UAVCAN_ASSERT(res >= 0);
	return res;

fail:
	UAVCAN_HPMICRO_LOG("MCAN drv init failed %i", res);
	UAVCAN_ASSERT(res < 0);
	return res;
}

CanIface *CanDriver::getIface(uavcan::uint8_t iface_index)
{
	if (iface_index < UAVCAN_HPMICRO_NUM_IFACES) {
		return ifaces[iface_index];
	}
	return UAVCAN_NULLPTR;
}

bool CanDriver::hadActivity()
{
	bool ret = if0_.hadActivity();
#if UAVCAN_HPMICRO_NUM_IFACES > 1
	ret |= if1_.hadActivity();
#endif
#if UAVCAN_HPMICRO_NUM_IFACES > 2
	ret |= if2_.hadActivity();
#endif
#if UAVCAN_HPMICRO_NUM_IFACES > 3
	ret |= if3_.hadActivity();
#endif
#if UAVCAN_HPMICRO_NUM_IFACES > 4
	ret |= if4_.hadActivity();
#endif
#if UAVCAN_HPMICRO_NUM_IFACES > 5
	ret |= if5_.hadActivity();
#endif
#if UAVCAN_HPMICRO_NUM_IFACES > 6
	ret |= if6_.hadActivity();
#endif
#if UAVCAN_HPMICRO_NUM_IFACES > 7
	ret |= if7_.hadActivity();
#endif
	return ret;
}

} // namespace uavcan_hpmicro_mcan

/*
 * Interrupt handlers
 *
 * Pattern (mirrors uavcan_hpmicro_can/uc_hpmicro_can.cpp):
 *   1. Verify the IRQ vector matches this MCAN instance, PANIC otherwise.
 *   2. Snapshot IR — captures every status bit set at entry.
 *   3. Write the snapshot back to IR — every "1" written clears that bit.
 *      Doing this BEFORE any handler runs guarantees we don't lose a flag
 *      that gets set by hardware while we're processing a different one
 *      (e.g. a TX-complete arriving during RX-FIFO draining).
 *   4. Resolve the iface index from the MCAN base; bail if unmapped.
 *   5. Dispatch RX / TX / error events.
 *
 * Each handler is only compiled in if the matching CONFIG_HPM_CANx is enabled
 * (see the forward declarations at the top of this TU).
 */
extern "C"
{

#if UAVCAN_HPMICRO_NUTTX

# if defined(HPM_MCAN0) && CONFIG_HPM_CAN0
	static int mcan1_irq(const int irq, void *, void *)
	{
		if (irq != HPM_IRQn_MCAN0) {
			PANIC();
		}
		uavcan_hpmicro_mcan::handleMcanInterrupt(HPM_MCAN0);
		return 0;
	}
# endif

# if defined(HPM_MCAN1) && CONFIG_HPM_CAN1
	static int mcan2_irq(const int irq, void *, void *)
	{
		if (irq != HPM_IRQn_MCAN1) {
			PANIC();
		}
		uavcan_hpmicro_mcan::handleMcanInterrupt(HPM_MCAN1);
		return 0;
	}
# endif

# if defined(HPM_MCAN2) && CONFIG_HPM_CAN2
	static int mcan3_irq(const int irq, void *, void *)
	{
		if (irq != HPM_IRQn_MCAN2) {
			PANIC();
		}
		uavcan_hpmicro_mcan::handleMcanInterrupt(HPM_MCAN2);
		return 0;
	}
# endif

# if defined(HPM_MCAN3) && CONFIG_HPM_CAN3
	static int mcan4_irq(const int irq, void *, void *)
	{
		if (irq != HPM_IRQn_MCAN3) {
			PANIC();
		}
		uavcan_hpmicro_mcan::handleMcanInterrupt(HPM_MCAN3);
		return 0;
	}
# endif

# if defined(HPM_MCAN4) && CONFIG_HPM_CAN4
	static int mcan5_irq(const int irq, void *, void *)
	{
		if (irq != HPM_IRQn_MCAN4) {
			PANIC();
		}
		uavcan_hpmicro_mcan::handleMcanInterrupt(HPM_MCAN4);
		return 0;
	}
# endif

# if defined(HPM_MCAN5) && CONFIG_HPM_CAN5
	static int mcan6_irq(const int irq, void *, void *)
	{
		if (irq != HPM_IRQn_MCAN5) {
			PANIC();
		}
		uavcan_hpmicro_mcan::handleMcanInterrupt(HPM_MCAN5);
		return 0;
	}
# endif

# if defined(HPM_MCAN6) && CONFIG_HPM_CAN6
	static int mcan7_irq(const int irq, void *, void *)
	{
		if (irq != HPM_IRQn_MCAN6) {
			PANIC();
		}
		uavcan_hpmicro_mcan::handleMcanInterrupt(HPM_MCAN6);
		return 0;
	}
# endif

# if defined(HPM_MCAN7) && CONFIG_HPM_CAN7
	static int mcan8_irq(const int irq, void *, void *)
	{
		if (irq != HPM_IRQn_MCAN7) {
			PANIC();
		}
		uavcan_hpmicro_mcan::handleMcanInterrupt(HPM_MCAN7);
		return 0;
	}
# endif

#endif // UAVCAN_HPMICRO_NUTTX

} // extern "C"
