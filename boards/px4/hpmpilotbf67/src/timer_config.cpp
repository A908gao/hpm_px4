#include <px4_arch/io_timer_hw_description.h>

#include <hpm_soc.h>
#include <hpm_clock_drv.h>

constexpr io_timers_t io_timers[MAX_IO_TIMERS] = {
	initIOTimer(Timer::PWM1),
};

constexpr timer_io_channels_t timer_io_channels[MAX_TIMER_IO_CHANNELS] = {
	initIOTimerChannel(io_timers, {Timer::PWM1, Timer::Channel4}, {GPIO::PortA, GPIO::Pin25}, Timer::TRGM_NotUsed),
	initIOTimerChannel(io_timers, {Timer::PWM1, Timer::Channel5}, {GPIO::PortA, GPIO::Pin24}, Timer::TRGM_NotUsed),
	initIOTimerChannel(io_timers, {Timer::PWM1, Timer::Channel6}, {GPIO::PortA, GPIO::Pin20}, Timer::TRGM_NotUsed),
	initIOTimerChannel(io_timers, {Timer::PWM1, Timer::Channel7}, {GPIO::PortA, GPIO::Pin19}, Timer::TRGM_NotUsed),
};

constexpr io_timers_channel_mapping_t io_timers_channel_mapping =
	initIOTimerChannelMapping(io_timers, timer_io_channels);
