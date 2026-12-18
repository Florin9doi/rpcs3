#include "stdafx.h"
#include "torne_broadcast.h"
#include "tv_broadcast.h"

#include <ctime>
#include <map>

namespace torne
{
	namespace
	{
		using namespace tv;

		// Terrestrial network IDs run from 0x7880 to 0x7fe8. A service ID holds the broadcaster in bits 15-9, the
		// service type in bits 8-7 (0: TV) and a number.
		const channel_info s_channels[] =
		{
			{ 21, 0x7c01, 0x0200, 1, "RPCS3 1", 0 },
			{ 24, 0x7c02, 0x0400, 2, "RPCS3 2", 1 },
			{ 27, 0x7c03, 0x0600, 3, "RPCS3 3", 2 },
			{ 30, 0x7c04, 0x0800, 4, "RPCS3 4", 3 },
		};

		constexpr u16 PID_NIT = 0x0010;
		constexpr u16 PID_SDT = 0x0011;
		constexpr u16 PID_EIT = 0x0012; // H-EIT
		constexpr u16 PID_TOT = 0x0014;
		constexpr u16 PID_BIT = 0x0024;
		constexpr u16 PID_PMT = 0x01f0;
		constexpr u16 PID_VIDEO = 0x0111;
		constexpr u16 PID_AUDIO = 0x0112;

		// SD video, 29.97 fps
		constexpr int WIDTH = 720;
		constexpr int HEIGHT = 480;
		constexpr u8 FRAME_RATE_CODE = 4;
		constexpr u32 FPS = 30;
		constexpr s64 VIDEO_FRAME_TICKS = 3003;

		// AAC frames: 1024 samples at 48 kHz
		constexpr s64 AUDIO_FRAME_TICKS = 1920;

		// Presentation runs this far behind the PCR (90 kHz)
		constexpr s64 PTS_DELAY = 45000;

		constexpr std::time_t JST = 9 * 3600;

		u64 ticks_to_us(s64 ticks)
		{
			return static_cast<u64>(ticks) * 100 / 9;
		}

		// Text in the ARIB 8-bit code (STD-B24): LS1 puts the alphanumeric set G1 in GL, which covers ASCII
		bytes arib_text(const std::string& s)
		{
			bytes b{0x0e};
			b.insert(b.end(), s.begin(), s.end());
			return b;
		}

		// MJD and BCD time (ARIB STD-B10), in JST
		void put_jst(bytes& b, std::time_t utc)
		{
			const std::time_t t = utc + JST;
			const u32 mjd = static_cast<u32>(t / 86400 + 40587);
			const u32 secs = static_cast<u32>(t % 86400);
			put16(b, mjd);
			b.push_back(bcd(secs / 3600));
			b.push_back(bcd((secs / 60) % 60));
			b.push_back(bcd(secs % 60));
		}

		// One silent AAC-LC frame with its ADTS header: MPEG-2, stereo, 48 kHz, 1024 samples
		bytes silent_aac_frame()
		{
			// The raw data block (ISO/IEC 13818-7): a CPE whose two channels have max_sfb 0, so no spectral data, then END
			bit_writer raw;
			raw.u(3, 1); // ID_CPE
			raw.u(4, 0); // element_instance_tag
			raw.u(1, 0); // common_window

			for (int ch = 0; ch < 2; ch++)
			{
				raw.u(8, 100); // global_gain
				raw.u(1, 0);   // ics_reserved_bit
				raw.u(2, 0);   // window_sequence: ONLY_LONG
				raw.u(1, 0);   // window_shape
				raw.u(6, 0);   // max_sfb
				raw.u(1, 0);   // predictor_data_present
				raw.u(1, 0);   // pulse_data_present
				raw.u(1, 0);   // tns_data_present
				raw.u(1, 0);   // gain_control_data_present
			}

			raw.u(3, 7); // ID_END
			raw.align_zero();

			const u32 length = static_cast<u32>(7 + raw.data().size());
			bytes f =
			{
				0xff, 0xf9, // syncword, MPEG-2, layer 0, no CRC
				static_cast<u8>((1 << 6) | (3 << 2)), // AAC LC, 48 kHz, channel configuration's top bit 0
				static_cast<u8>((2 << 6) | (length >> 11)), // channel configuration 2 (stereo)
				static_cast<u8>(length >> 3),
				static_cast<u8>(((length & 7) << 5) | 0x1f), // buffer fullness 0x7ff: variable rate
				0xfc, // one raw data block
			};
			append(f, raw.data());
			return f;
		}

		bytes build_pat(const channel_info& ch)
		{
			bytes body;
			put16(body, 0);
			put16(body, 0xe000 | PID_NIT);
			put16(body, ch.service_id);
			put16(body, 0xe000 | PID_PMT);
			return psi_section(0x00, ch.network_id, body);
		}

		bytes build_pmt(const channel_info& ch)
		{
			bytes body;
			put16(body, 0xe000 | PID_VIDEO); // PCR_PID
			put16(body, 0xf000);

			// Receivers pick the default video and audio by their component tags (ARIB TR-B14)
			const struct { u8 type; u16 pid; u8 component_tag; } streams[] =
			{
				{ 0x02, PID_VIDEO, 0x00 }, // MPEG-2 video
				{ 0x0f, PID_AUDIO, 0x10 }, // AAC with ADTS
			};

			for (const auto& st : streams)
			{
				const bytes desc = descriptor(0x52, { st.component_tag }); // stream_identifier_descriptor
				body.push_back(st.type);
				put16(body, 0xe000 | st.pid);
				put16(body, static_cast<u32>(0xf000 | desc.size()));
				append(body, desc);
			}

			return psi_section(0x02, ch.service_id, body);
		}

		bytes build_nit(const channel_info& ch)
		{
			bytes network_descs;
			append(network_descs, descriptor(0x40, arib_text("RPCS3"))); // network_name_descriptor
			append(network_descs, descriptor(0xfe, { 0x03, 0x01 }));       // system_management_descriptor: terrestrial TV

			bytes ts_info;
			ts_info.push_back(ch.remote_key);
			const bytes ts_name = arib_text(ch.name);
			ts_info.push_back(static_cast<u8>((ts_name.size() << 2) | 1)); // length_of_ts_name, transmission_type_count 1
			append(ts_info, ts_name);
			ts_info.push_back(0x0f); // transmission_type_info: layer A
			ts_info.push_back(1);    // num_of_service
			put16(ts_info, ch.service_id);

			bytes service_list;
			put16(service_list, ch.service_id);
			service_list.push_back(0x01); // digital TV

			bytes delivery;
			put16(delivery, (0 << 4) | (2 << 2) | 2); // area code 0, guard interval 1/8, mode 3
			put16(delivery, ch.physical * 6 * 7 + 395 * 7 + 1); // in 1/7 MHz: (473 + 6 * (channel - 13)) MHz + 1/7

			bytes ts_descs;
			append(ts_descs, descriptor(0xcd, ts_info));      // ts_information_descriptor
			append(ts_descs, descriptor(0x41, service_list)); // service_list_descriptor
			append(ts_descs, descriptor(0xfa, delivery));     // terrestrial_delivery_system_descriptor

			bytes body;
			put16(body, static_cast<u32>(0xf000 | network_descs.size()));
			append(body, network_descs);

			bytes loop;
			put16(loop, ch.network_id); // transport_stream_id
			put16(loop, ch.network_id); // original_network_id
			put16(loop, static_cast<u32>(0xf000 | ts_descs.size()));
			append(loop, ts_descs);

			put16(body, static_cast<u32>(0xf000 | loop.size()));
			append(body, loop);
			return psi_section(0x40, ch.network_id, body);
		}

		bytes build_sdt(const channel_info& ch)
		{
			bytes sd{0x01}; // digital TV
			const bytes provider = arib_text("RPCS3");
			const bytes name = arib_text(ch.name);
			sd.push_back(static_cast<u8>(provider.size()));
			append(sd, provider);
			sd.push_back(static_cast<u8>(name.size()));
			append(sd, name);
			const bytes desc = descriptor(0x48, sd); // service_descriptor

			bytes body;
			put16(body, ch.network_id); // original_network_id
			body.push_back(0xff);
			put16(body, ch.service_id);
			// EIT flags: torne only lists a service with bit 4 of the user defined flags, EIT schedule and EIT present/following set
			body.push_back(0xf3);
			put16(body, static_cast<u32>(0x8000 | desc.size())); // running, not scrambled
			append(body, desc);
			return psi_section(0x42, ch.network_id, body);
		}

		// EIT present/following: a programme every hour, on the hour (JST)
		bytes build_eit(const channel_info& ch, std::time_t now, bool following)
		{
			const std::time_t start = (now + JST) / 3600 * 3600 - JST + (following ? 3600 : 0);

			bytes short_event{'j', 'p', 'n'};
			const bytes title = arib_text(following ? "Test card (next)" : "Test card");
			const bytes text = arib_text(fmt::format("Generated by RPCS3 on %s.", ch.name));
			short_event.push_back(static_cast<u8>(title.size()));
			append(short_event, title);
			short_event.push_back(static_cast<u8>(text.size()));
			append(short_event, text);

			bytes descs;
			append(descs, descriptor(0x4d, short_event)); // short_event_descriptor
			append(descs, descriptor(0x50, { 0xf1, 0x03, 0x00 })); // component_descriptor: video 480i 16:9, tag 0
			append(descs, descriptor(0xc4, { 0xf2, 0x03, 0x10, 0x0f, 0xff, 0x5f, 'j', 'p', 'n' })); // audio_component_descriptor: stereo AAC at 48 kHz, tag 0x10, main

			bytes body;
			put16(body, ch.network_id); // transport_stream_id
			put16(body, ch.network_id); // original_network_id
			body.push_back(1);          // segment_last_section_number
			body.push_back(0x4e);       // last_table_id
			put16(body, static_cast<u32>((start / 3600) & 0xffff)); // event_id
			put_jst(body, start);
			body.push_back(0x01); // duration 01:00:00
			body.push_back(0x00);
			body.push_back(0x00);
			put16(body, static_cast<u32>((following ? 0x2000 : 0x8000) | descs.size())); // not running yet / running
			append(body, descs);

			return psi_section(0x4e, ch.service_id, body, following ? 1 : 0, 1);
		}

		bytes build_tot(std::time_t now)
		{
			bytes body;
			put_jst(body, now);
			put16(body, 0xf000); // no descriptors
			return short_section_with_crc(0x73, body);
		}

		// BIT: one broadcaster, no descriptors
		bytes build_bit(const channel_info& ch)
		{
			bytes body;
			put16(body, 0xf000); // broadcast_view_propriety 0, no first descriptors
			body.push_back(1);   // broadcaster_id
			put16(body, 0xf000);
			return psi_section(0xc4, ch.network_id, body);
		}

		void draw_picture(const channel_info& ch, std::time_t now, picture& pic)
		{
			draw_background(ch.pattern, pic);

			// The remote control button, large, top left
			const std::string number = std::to_string(ch.remote_key);
			fill_rect(pic, 32, 32, 32 + static_cast<int>(number.size()) * 96, 160, black);
			draw_text(pic, 48, 48, 16, number.c_str(), white);

			// The broadcast's clock (JST), bottom right
			const u32 secs = static_cast<u32>((now + JST) % 86400);
			const std::string clock = fmt::format("%02u:%02u:%02u", secs / 3600, (secs / 60) % 60, secs % 60);
			fill_rect(pic, 288, 368, 400, 96, black);
			draw_text(pic, 304, 384, 8, clock.c_str(), white);
		}
	}

	const channel_info* find_channel(u32 frequency_khz)
	{
		for (const channel_info& ch : s_channels)
		{
			if (std::abs(static_cast<s64>(channel_frequency_khz(ch.physical)) - frequency_khz) <= 1500)
			{
				return &ch;
			}
		}

		return nullptr;
	}

	struct stream_generator::impl
	{
		const channel_info& ch;
		ts_muxer muxer;
		std::time_t start_time = std::time(nullptr);
		u64 next_psi_us = 0;
		u64 next_si_us = 0;
		u32 video_frame = 0;
		u32 audio_frame = 0;
		std::time_t coded_time = -1;
		bytes coded;
		picture pic{WIDTH, HEIGHT};
		const bytes silence = silent_aac_frame();

		explicit impl(const channel_info& c) : ch(c) {}

		u64 video_us() const { return ticks_to_us(video_frame * VIDEO_FRAME_TICKS); }
		u64 audio_us() const { return ticks_to_us(audio_frame * AUDIO_FRAME_TICKS); }
		std::time_t now(u64 time_us) const { return start_time + static_cast<std::time_t>(time_us / 1000000); }

		void write_psi(bytes& out)
		{
			muxer.write_section(0, build_pat(ch), out);
			muxer.write_section(PID_PMT, build_pmt(ch), out);
		}

		void write_si(u64 time_us, bytes& out)
		{
			const std::time_t t = now(time_us);
			muxer.write_section(PID_NIT, build_nit(ch), out);
			muxer.write_section(PID_SDT, build_sdt(ch), out);
			muxer.write_section(PID_TOT, build_tot(t), out);
			muxer.write_section(PID_BIT, build_bit(ch), out);
			muxer.write_section(PID_EIT, build_eit(ch, t, false), out);
			muxer.write_section(PID_EIT, build_eit(ch, t, true), out);
		}

		void write_video(bytes& out)
		{
			const s64 pcr = video_frame * VIDEO_FRAME_TICKS;
			const std::time_t t = now(video_us());

			if (coded.empty() || coded_time != t)
			{
				draw_picture(ch, t, pic);
				coded = encode_mpeg2(pic, video_frame, FRAME_RATE_CODE, FPS);
				coded_time = t;
			}

			bytes pes = pes_header(0xe0, coded.size(), pcr + PTS_DELAY);
			append(pes, coded);
			muxer.packetize(PID_VIDEO, pes, true, pcr, out);
			video_frame++;
		}

		void write_audio(bytes& out)
		{
			bytes pes = pes_header(0xc0, silence.size(), audio_frame * AUDIO_FRAME_TICKS + PTS_DELAY);
			append(pes, silence);
			muxer.packetize(PID_AUDIO, pes, true, -1, out);
			audio_frame++;
		}
	};

	stream_generator::stream_generator(const channel_info& channel)
		: m_impl(new impl(channel))
	{
	}

	stream_generator::~stream_generator()
	{
		delete m_impl;
	}

	void stream_generator::generate_until(u64 time_us, std::vector<u8>& out)
	{
		impl& s = *m_impl;

		while (true)
		{
			const u64 next = std::min({ s.video_us(), s.audio_us(), s.next_psi_us, s.next_si_us });

			if (next > time_us)
			{
				break;
			}

			if (next == s.next_psi_us)
			{
				s.write_psi(out);
				s.next_psi_us += 100000;
			}
			else if (next == s.next_si_us)
			{
				s.write_si(next, out);
				s.next_si_us += 500000;
			}
			else if (next == s.video_us())
			{
				s.write_video(out);
			}
			else
			{
				s.write_audio(out);
			}
		}
	}
}
