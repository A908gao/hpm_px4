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

#if UAVCAN_HPMICRO_NUTTX
# include <nuttx/arch.h>
# include <nuttx/irq.h>
# include <arch/board/board.h>
# include <board_config.h>
#else
# error "Unknown OS"
#endif

extern "C" int hpm_init_mcan_pins(int port);

/* Forward declarations for IRQ handlers (defined later in this TU). */
extern "C" {
	static int mcan1_irq(const int irq, void *, void *);
#if UAVCAN_HPMICRO_NUM_IFACES > 1
	static int mcan2_irq(const int irq, void *, void *);
#endif
#if UAVCAN_HPMICRO_NUM_IFACES > 2
	static int mcan3_irq(const int irq, void *, void *);
#endif
#if UAVCAN_HPMICRO_NUM_IFACES > 3
	static int mcan4_irq(const int irq, void *, void *);
#endif
}

/*
 * M_CAN IR bits relevant to this driver. These mirror bits in the IR
 * register; reading IR shows which events fired since last clear.
 * Declared at file scope (not inside the anonymous namespace) so the
 * extern "C" IRQ handlers below can use them without qualification.
 */
static constexpr uint32_t IR_RF0N = (1U << 0);   /* RX FIFO 0 new message */
static constexpr uint32_t IR_RF1N = (1U << 4);   /* RX FIFO 1 new message */
static constexpr uint32_t IR_TFE  = (1U << 6);   /* TX FIFO empty */
static constexpr uint32_t IR_TEFN = (1U << 11);  /* TX event FIFO new entry */
static constexpr uint32_t IR_TEFW = (1U << 12);  /* TX event FIFO watermark */
static constexpr uint32_t IR_TEFF = (1U << 13);  /* TX event FIFO full */
static constexpr uint32_t IR_TEFL = (1U << 14);  /* TX event FIFO lost */
static constexpr uint32_t IR_BO   = (1U << 25);  /* Bus-off */
static constexpr uint32_t IR_PEA  = (1U << 27);
static constexpr uint32_t IR_PED  = (1U << 28);

static constexpr uint32_t IR_RX_EVENTS    = IR_RF0N | IR_RF1N;
static constexpr uint32_t IR_TX_EVENTS    = IR_TEFN;
static constexpr uint32_t IR_ERROR_EVENTS = IR_BO | IR_PEA | IR_PED;

namespace uavcan_hpmicro_mcan
{
namespace
{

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
};

inline void handleTxInterrupt(uavcan::uint8_t iface_index)
{
	UAVCAN_ASSERT(iface_index < UAVCAN_HPMICRO_NUM_IFACES);
	if (ifaces[iface_index] == UAVCAN_NULLPTR) {
		return;
	}
	ifaces[iface_index]->handleTxInterrupt();
}

inline void handleRxInterrupt(uavcan::uint8_t iface_index)
{
	UAVCAN_ASSERT(iface_index < UAVCAN_HPMICRO_NUM_IFACES);
	if (ifaces[iface_index] == UAVCAN_NULLPTR) {
		return;
	}
	ifaces[iface_index]->handleRxInterrupt(iface_index);
}

inline void handleBusOffInterrupt(uavcan::uint8_t iface_index)
{
	UAVCAN_ASSERT(iface_index < UAVCAN_HPMICRO_NUM_IFACES);
	if (ifaces[iface_index] != UAVCAN_NULLPTR) {
		ifaces[iface_index]->handleBusOff();
	}
}

} // namespace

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

uavcan::int16_t CanIface::send(const uavcan::CanFrame &frame, uavcan::MonotonicTime tx_deadline,
			       uavcan::CanIOFlags flags)
{
	if (frame.isErrorFrame() || frame.dlc > 8) {
		return -ErrUnsupportedFrame;
	}

	CriticalSectionLocker lock;

	/*
	 * Reject if all software FIFO slots are occupied. We never queue
	 * more than MCAN_TX_FIFO_ELEM_COUNT frames in flight.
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

	mcan_tx_frame_t tx_buf = {};
	if (frame.isExtended()) {
		tx_buf.use_ext_id = 1;
		tx_buf.ext_id     = frame.id & uavcan::CanFrame::MaskExtID;
	} else {
		tx_buf.use_ext_id = 0;
		tx_buf.std_id     = frame.id & uavcan::CanFrame::MaskStdID;
	}
	tx_buf.rtr       = frame.isRemoteTransmissionRequest() ? 1 : 0;
	tx_buf.dlc       = frame.dlc;
	tx_buf.canfd_frame = 0;
	for (uint8_t i = 0; i < frame.dlc; i++) {
		tx_buf.data_8[i] = frame.data[i];
	}

	uint32_t put_index = 0;
	hpm_stat_t status = mcan_transmit_via_txfifo_nonblocking(can_, &tx_buf, &put_index);
	if (status != status_success) {
		return 0;
	}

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
	txi.pending         = true;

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
	/*
	 * M_CAN hardware filters are persistent in the controller; we set
	 * them up once in init() with an accept-all policy and ignore the
	 * software-side filter hints from libuavcan here.
	 */
	(void)filter_configs;
	(void)num_configs;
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

int CanIface::init(const uavcan::uint32_t bitrate, const OperatingMode mode)
{
	rx_queue_.reset();
	error_cnt_ = 0;
	served_aborts_cnt_ = 0;
	uavcan::fill_n(pending_tx_, NumTxMailboxes, TxItem());
	peak_tx_mailbox_index_ = 0;
	had_activity_ = false;
	tx_fifo_head_ = 0;
	tx_fifo_tail_ = 0;
	tx_fifo_len_  = 0;

	Timings timings;
	const int timings_res = computeTimings(bitrate, timings);

	if (timings_res < 0) {
		return timings_res;
	}

	UAVCAN_HPMICRO_LOG("mcan:%d init, bitrate=%lu", self_index_, (unsigned long)bitrate);

	/* Configure board-level pin mux */
	hpm_init_mcan_pins(self_index_);

	/* Bring up peripheral clock */
	uint32_t can_src_clk_freq = init_can_clock(can_);
	if (can_src_clk_freq == 0) {
		UAVCAN_HPMICRO_LOG("mcan:%d clock init failed", self_index_);
		return -ErrLogic;
	}

	/* Build a default M_CAN config and override the parts we care about. */
	mcan_get_default_config(can_, &can_config_);
	can_config_.use_lowlevel_timing_setting = false;
	can_config_.baudrate                   = bitrate;
	can_config_.baudrate_fd                = 0;
	can_config_.can20_samplepoint_min      = 750;
	can_config_.can20_samplepoint_max      = 875;
	can_config_.canfd_samplepoint_min      = 750;
	can_config_.canfd_samplepoint_max      = 875;
	can_config_.enable_canfd               = false;
	can_config_.enable_tdc                 = false;
	can_config_.mode                       = (mode == OperatingMode::NormalMode)
						  ? mcan_mode_normal
						  : mcan_mode_listen_only;

	/* Message RAM layout: RX FIFO 0 + TX FIFO + TX event FIFO, no dedicated buffers. */
	can_config_.ram_config.enable_std_filter          = true;
	can_config_.ram_config.std_filter_elem_count       = MCAN_STD_FILTER_ELEM_COUNT;
	can_config_.ram_config.enable_ext_filter          = true;
	can_config_.ram_config.ext_filter_elem_count       = MCAN_EXT_FILTER_ELEM_COUNT;

	can_config_.ram_config.rxfifos[0].enable           = 1;
	can_config_.ram_config.rxfifos[0].elem_count       = MCAN_RXFIFO0_ELEM_COUNT;
	can_config_.ram_config.rxfifos[0].watermark        = MCAN_RXFIFO0_ELEM_COUNT - 1;
	can_config_.ram_config.rxfifos[0].operation_mode   = MCAN_FIFO_OPERATION_MODE_BLOCKING;
	can_config_.ram_config.rxfifos[0].data_field_size  = MCAN_DATA_FIELD_SIZE_8BYTES;

	can_config_.ram_config.rxfifos[1].enable           = 0;
	can_config_.ram_config.rxfifos[1].elem_count       = 0;

	can_config_.ram_config.enable_rxbuf                = false;
	can_config_.ram_config.rxbuf_elem_count             = 0;

	/* TX FIFO mode (dedicated TX buffers disabled). The unified TX buffer
	 * block holds TX FIFO/Queue entries; txfifo_or_txqueue_mode = 0 selects
	 * TX FIFO mode. */
	can_config_.ram_config.enable_txbuf                = true;
	can_config_.ram_config.txbuf_dedicated_txbuf_elem_count = 0;
	can_config_.ram_config.txfifo_or_txqueue_mode      = 0;
	can_config_.ram_config.txbuf_fifo_or_queue_elem_count = MCAN_TX_FIFO_ELEM_COUNT;
	can_config_.ram_config.txbuf_data_field_size       = MCAN_DATA_FIELD_SIZE_8BYTES;
	can_config_.ram_config.enable_tx_evt_fifo          = true;
	can_config_.ram_config.tx_evt_fifo_elem_count      = MCAN_TX_EVT_FIFO_ELEM_COUNT;

	/* Filters: accept everything into RX FIFO 0 (no actual ID matching). */
	can_config_.all_filters_config.global_filter_config.accept_non_matching_std_frame_option =
		MCAN_ACCEPT_NON_MATCHING_FRAME_OPTION_IN_RXFIFO0;
	can_config_.all_filters_config.global_filter_config.accept_non_matching_ext_frame_option =
		MCAN_ACCEPT_NON_MATCHING_FRAME_OPTION_IN_RXFIFO0;
	can_config_.all_filters_config.global_filter_config.reject_remote_std_frame = true;
	can_config_.all_filters_config.global_filter_config.reject_remote_ext_frame = true;
	can_config_.all_filters_config.ext_id_mask        = 0x1FFFFFFFU;

	can_config_.all_filters_config.std_id_filter_list.mcan_filter_elem_count = 0;
	can_config_.all_filters_config.std_id_filter_list.filter_elem_list       = nullptr;
	can_config_.all_filters_config.ext_id_filter_list.mcan_filter_elem_count = 0;
	can_config_.all_filters_config.ext_id_filter_list.filter_elem_list       = nullptr;

	hpm_stat_t status = mcan_init(can_, &can_config_, can_src_clk_freq);
	if (status != status_success) {
		UAVCAN_HPMICRO_LOG("mcan:%d mcan_init failed: %d", self_index_, (int)status);
		return -1;
	}

	return 0;
}

void CanIface::handleTxInterrupt()
{
	/*
	 * Read every entry in the TX event FIFO in one go. The TX FIFO
	 * guarantees transmission order matches event FIFO order, so we
	 * dequeue from the head of the software FIFO.
	 */
	while (mcan_read_tx_evt_fifo(can_, &tx_evt_) == status_success) {
		if (tx_fifo_len_ == 0) {
			break;
		}
		const uint8_t slot = tx_fifo_[tx_fifo_head_];
		tx_fifo_head_ = (tx_fifo_head_ + 1) % NumTxMailboxes;
		tx_fifo_len_--;

		TxItem &txi = pending_tx_[slot];
		if (!txi.pending) {
			continue;
		}

		if (txi.loopback) {
			rx_queue_.push(txi.frame, 0, uavcan::CanIOFlagLoopback);
		}

		txi.pending = false;
		had_activity_ = true;
		update_event_.signalFromInterrupt();
	}
}

void CanIface::handleBusOff()
{
	/*
	 * M_CAN handles bus-off recovery automatically once CCCR[INIT] is
	 * cleared. The MCAN driver re-enters normal operation when the
	 * protocol controller exits bus-off. No explicit recovery required
	 * here; we just account for the error and re-arm the IRQ.
	 */
	error_cnt_++;
	served_aborts_cnt_++;
	UAVCAN_HPMICRO_LOG("mcan:%d bus-off", self_index_);
}

void CanIface::handleRxInterrupt(uavcan::uint8_t iface_index)
{
	(void)iface_index;

	mcan_rx_message_t rx_msg;
	while (mcan_read_rxfifo(can_, 0, &rx_msg) == status_success) {
		uavcan::CanFrame frame;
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
		const uint8_t copy_bytes = (rx_msg.dlc <= 8) ? rx_msg.dlc : 8;
		for (uint8_t i = 0; i < copy_bytes; i++) {
			frame.data[i] = rx_msg.data_8[i];
		}

		/*
		 * M_CAN stamps each RX message with a 16-bit hardware timestamp
		 * counted in CAN bit-times. Combine with the GPTMR-derived UTC
		 * base (set up by clock::init()) to get a 64-bit timestamp. If
		 * UTC has not been initialised yet the base returns 0 and only
		 * the bit-time offset is meaningful.
		 */
		const uint64_t bit_time_us = (bitrate_ != 0) ? (1000000ULL / bitrate_) : 0;
		const uint64_t utc_base    = clock::getUtcUSecFromCanInterrupt();
		const uint64_t utc_usec    = utc_base + static_cast<uint64_t>(rx_msg.rx_timestamp) * bit_time_us;

		rx_queue_.push(frame, utc_usec, 0);
		had_activity_ = true;
	}

	update_event_.signalFromInterrupt();
}

void CanIface::pollErrorFlagsFromISR()
{
	mcan_error_count_t errs;
	mcan_get_error_counter(can_, &errs);
	if (errs.transmit_error_count > 200 || errs.receive_error_count > 200) {
		for (uint8_t i = 0; i < NumTxMailboxes; i++) {
			TxItem &txi = pending_tx_[i];
			if (txi.pending && txi.abort_on_error) {
				txi.pending = false;
				error_cnt_++;
				served_aborts_cnt_++;
			}
		}
	}
}

void CanIface::discardTimedOutTxMailboxes(uavcan::MonotonicTime current_time)
{
	CriticalSectionLocker lock;

	for (uint8_t i = 0; i < NumTxMailboxes; i++) {
		TxItem &txi = pending_tx_[i];
		if (!txi.pending || txi.deadline >= current_time) {
			continue;
		}

		/* Best-effort cancel; M_CAN does not provide direct cancel of
		 * FIFO elements but a new transmit request will be ignored
		 * when the slot has been removed. */
		txi.pending = false;
		error_cnt_++;

		for (uint8_t j = 0; j < tx_fifo_len_; j++) {
			uint8_t idx = (tx_fifo_head_ + j) % NumTxMailboxes;
			if (tx_fifo_[idx] == i) {
				for (uint8_t k = j; k < tx_fifo_len_ - 1; k++) {
					uint8_t cur  = (tx_fifo_head_ + k)     % NumTxMailboxes;
					uint8_t next = (tx_fifo_head_ + k + 1) % NumTxMailboxes;
					tx_fifo_[cur] = tx_fifo_[next];
				}
				tx_fifo_tail_ = (tx_fifo_tail_ == 0) ? (NumTxMailboxes - 1) : (tx_fifo_tail_ - 1);
				tx_fifo_len_--;
				break;
			}
		}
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
	(void)frame;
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
#if UAVCAN_HPMICRO_NUTTX
# define ATTACH_MCAN_IRQ(idx, name)                                                  \
	do {                                                                            \
		const int res = irq_attach(HPM_IRQn_MCAN##idx, name, NULL);              \
		(void)res;                                                              \
		assert(res >= 0);                                                        \
		up_enable_irq(HPM_IRQn_MCAN##idx);                                       \
	} while (0)

	ATTACH_MCAN_IRQ(0, mcan1_irq);
# if UAVCAN_HPMICRO_NUM_IFACES > 1
	ATTACH_MCAN_IRQ(1, mcan2_irq);
# endif
# if UAVCAN_HPMICRO_NUM_IFACES > 2
	ATTACH_MCAN_IRQ(2, mcan3_irq);
# endif
# if UAVCAN_HPMICRO_NUM_IFACES > 3
	ATTACH_MCAN_IRQ(3, mcan4_irq);
# endif
# undef ATTACH_MCAN_IRQ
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
	return ret;
}

} // namespace uavcan_hpmicro_mcan

/*
 * Interrupt handlers
 */
extern "C"
{

#if UAVCAN_HPMICRO_NUTTX

	static int mcan1_irq(const int irq, void *, void *)
	{
		if (irq != HPM_IRQn_MCAN0) {
			return 0;
		}

		const uint32_t ir = HPM_MCAN0->IR;
		if (ir & IR_RX_EVENTS) {
			HPM_MCAN0->IR = IR_RX_EVENTS;
			uavcan_hpmicro_mcan::handleRxInterrupt(0);
		}
		if (ir & IR_TX_EVENTS) {
			HPM_MCAN0->IR = IR_TX_EVENTS;
			uavcan_hpmicro_mcan::handleTxInterrupt(0);
		}
		if (ir & IR_ERROR_EVENTS) {
			HPM_MCAN0->IR = IR_ERROR_EVENTS;
			if (ir & IR_BO) {
				uavcan_hpmicro_mcan::handleBusOffInterrupt(0);
			}
		}
		return 0;
	}

# if UAVCAN_HPMICRO_NUM_IFACES > 1

	static int mcan2_irq(const int irq, void *, void *)
	{
		if (irq != HPM_IRQn_MCAN1) {
			return 0;
		}

		const uint32_t ir = HPM_MCAN1->IR;
		if (ir & IR_RX_EVENTS) {
			HPM_MCAN1->IR = IR_RX_EVENTS;
			uavcan_hpmicro_mcan::handleRxInterrupt(1);
		}
		if (ir & IR_TX_EVENTS) {
			HPM_MCAN1->IR = IR_TX_EVENTS;
			uavcan_hpmicro_mcan::handleTxInterrupt(1);
		}
		if (ir & IR_ERROR_EVENTS) {
			HPM_MCAN1->IR = IR_ERROR_EVENTS;
			if (ir & IR_BO) {
				uavcan_hpmicro_mcan::handleBusOffInterrupt(1);
			}
		}
		return 0;
	}

# endif

# if UAVCAN_HPMICRO_NUM_IFACES > 2
	static int mcan3_irq(const int irq, void *, void *)
	{
		if (irq != HPM_IRQn_MCAN2) {
			return 0;
		}

		const uint32_t ir = HPM_MCAN2->IR;
		if (ir & IR_RX_EVENTS) {
			HPM_MCAN2->IR = IR_RX_EVENTS;
			uavcan_hpmicro_mcan::handleRxInterrupt(2);
		}
		if (ir & IR_TX_EVENTS) {
			HPM_MCAN2->IR = IR_TX_EVENTS;
			uavcan_hpmicro_mcan::handleTxInterrupt(2);
		}
		if (ir & IR_ERROR_EVENTS) {
			HPM_MCAN2->IR = IR_ERROR_EVENTS;
			if (ir & IR_BO) {
				uavcan_hpmicro_mcan::handleBusOffInterrupt(2);
			}
		}
		return 0;
	}
# endif

# if UAVCAN_HPMICRO_NUM_IFACES > 3
	static int mcan4_irq(const int irq, void *, void *)
	{
		if (irq != HPM_IRQn_MCAN3) {
			return 0;
		}

		const uint32_t ir = HPM_MCAN3->IR;
		if (ir & IR_RX_EVENTS) {
			HPM_MCAN3->IR = IR_RX_EVENTS;
			uavcan_hpmicro_mcan::handleRxInterrupt(3);
		}
		if (ir & IR_TX_EVENTS) {
			HPM_MCAN3->IR = IR_TX_EVENTS;
			uavcan_hpmicro_mcan::handleTxInterrupt(3);
		}
		if (ir & IR_ERROR_EVENTS) {
			HPM_MCAN3->IR = IR_ERROR_EVENTS;
			if (ir & IR_BO) {
				uavcan_hpmicro_mcan::handleBusOffInterrupt(3);
			}
		}
		return 0;
	}
# endif

#endif // UAVCAN_HPMICRO_NUTTX

} // extern "C"
