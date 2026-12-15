#pragma once

#include "util/types.hpp"
#include <vector>

// A synthetic DVB-T broadcast for the emulated PlayTV tuner: a few multiplexes, each a transport stream
// with PAT, PMT, SDT, NIT, TDT and EIT present/following, and per TV service a generated test card in
// MPEG-2 video with MPEG-1 Layer II audio playing a tune.
// Parts of it are adapted from psp-usb-accessory (T-DMB and 1seg tuners), GPL-2.0-or-later.
namespace playtv
{
	struct service_info
	{
		const char* name;
		u16 service_id;
		u16 lcn;        // Logical channel number, the number the receiver lists it under
		u8 type;        // 0x01: TV, 0x02: radio
		int pattern;    // Test card pattern
		const char* tune;
	};

	struct mux_info
	{
		u32 frequency_khz;
		u16 transport_stream_id;
		const service_info* services;
		u32 num_services;
	};

	inline constexpr u16 ORIGINAL_NETWORK_ID = 0x233a; // UK DTT
	inline constexpr u16 NETWORK_ID = 0x3001;

	// The multiplex on air at a frequency, if any (with some tolerance for tuner offsets).
	const mux_info* find_mux(u32 frequency_khz);
	const std::vector<mux_info>& muxes();

	// The transport stream of one multiplex, generated in real time.
	class stream_generator
	{
	public:
		explicit stream_generator(const mux_info& mux);
		~stream_generator();

		// Appends the packets due up to the given time since tuning in (in microseconds).
		void generate_until(u64 time_us, std::vector<u8>& out);

	private:
		struct impl;
		impl* m_impl;
	};
}
