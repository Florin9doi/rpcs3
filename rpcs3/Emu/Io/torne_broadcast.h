#pragma once

#include "util/types.hpp"
#include <vector>

// A synthetic ISDB-T broadcast for the emulated torne tuner: a few UHF channels on air, each a transport stream
// with one full-segment TV service and the tables of ARIB STD-B10 (PAT, PMT, NIT, SDT, EIT present/following,
// TOT and BIT), showing a generated test card in MPEG-2 video with MPEG-2 AAC audio.
namespace torne
{
	struct channel_info
	{
		u32 physical;    // UHF channel (13-62)
		u16 network_id;  // Also the transport_stream_id, as on terrestrial networks
		u16 service_id;
		u8 remote_key;   // The remote control button the station is on (ARIB TR-B14), 1-12
		const char* name;
		int pattern;     // Test card pattern
	};

	// Centre frequency of a UHF channel in kHz
	constexpr u32 channel_frequency_khz(u32 physical)
	{
		return 473143 + (physical - 13) * 6000;
	}

	// The channel on air at a frequency, if any (with some tolerance for tuner offsets)
	const channel_info* find_channel(u32 frequency_khz);

	// The transport stream of one channel, generated in real time
	class stream_generator
	{
	public:
		explicit stream_generator(const channel_info& channel);
		~stream_generator();

		// Appends the packets due up to the given time since tuning in (in microseconds)
		void generate_until(u64 time_us, std::vector<u8>& out);

	private:
		struct impl;
		impl* m_impl;
	};
}
