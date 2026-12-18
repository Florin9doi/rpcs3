#include "stdafx.h"
#include "playtv_broadcast.h"
#include "tv_broadcast.h"

#include <algorithm>
#include <cmath>
#include <ctime>
#include <map>

namespace playtv
{
	namespace
	{
		using namespace tv;

		// UK channel plan: centre = 306 MHz + 8 MHz * channel (UHF 21-68)
		constexpr u32 uhf_8mhz(u32 channel)
		{
			return 306000 + 8000 * channel;
		}

		const service_info services_a[] =
		{
			{ "RPCS3 One",   0x1001, 1, 0x01, 0, "C-E-G-E-C-E-G---" },
			{ "RPCS3 Two",   0x1002, 2, 0x01, 1, "G-F-E-D-C---C---" },
			{ "RPCS3 Radio", 0x1003, 700, 0x02, 0, "E-D-C-D-E-E-E---" },
		};

		const service_info services_b[] =
		{
			{ "RPCS3 News",  0x2001, 3, 0x01, 2, "C-C-G-G-A-A-G---" },
			{ "RPCS3 Kids",  0x2002, 4, 0x01, 3, "C-D-E-C-C-D-E-C-" },
		};

		const service_info services_c[] =
		{
			{ "RPCS3 Sport", 0x3001, 5, 0x01, 1, "G-G-A-G-C-B-----" },
		};

		const std::vector<mux_info> s_muxes =
		{
			{ uhf_8mhz(22), 0x1000, services_a, std::size(services_a) },
			{ uhf_8mhz(25), 0x2000, services_b, std::size(services_b) },
			{ uhf_8mhz(28), 0x3000, services_c, std::size(services_c) },
		};

		bytes text(const char* s)
		{
			return bytes(s, s + std::strlen(s));
		}


		// Test card

		constexpr int WIDTH = 720;
		constexpr int HEIGHT = 576;
		constexpr int FPS = 25;
		constexpr u8 FRAME_RATE_CODE = 3; // 25 fps

		void draw_picture(const service_info& service, u32 seconds, picture& pic)
		{
			draw_background(service.pattern, pic);

			// The channel number, large, top left
			const std::string number = std::to_string(service.lcn);
			fill_rect(pic, 32, 32, 32 + static_cast<int>(number.size()) * 96, 160, black);
			draw_text(pic, 48, 48, 16, number.c_str(), white);

			// A clock, bottom right, counting seconds since tuning in
			const std::string clock = fmt::format("%02u:%02u", (seconds / 60) % 100, seconds % 60);
			fill_rect(pic, 400, 464, 288, 96, black);
			draw_text(pic, 416, 480, 8, clock.c_str(), white);
		}

		// MPEG-1 Layer II audio (ISO/IEC 11172-3): 48 kHz stereo at 192 kbit/s, a tune in subband 0

		constexpr int AUDIO_FRAME_BYTES = 576;
		constexpr int AUDIO_FRAME_TICKS = 2160; // 1152 samples at 48 kHz in 90 kHz ticks
		constexpr u64 AUDIO_FRAME_US = 24000;

		double note_frequency(char note)
		{
			switch (note)
			{
			case 'g': return 196.00;
			case 'C': return 261.63;
			case 'D': return 293.66;
			case 'E': return 329.63;
			case 'F': return 349.23;
			case 'G': return 392.00;
			case 'A': return 440.00;
			case 'B': return 493.88;
			default: return 0.0;
			}
		}

		u16 mpeg_audio_crc(const std::vector<bool>& bits)
		{
			u16 crc = 0xffff;

			for (bool bit : bits)
			{
				const bool top = (crc & 0x8000) != 0;
				crc <<= 1;

				if (top != bit)
				{
					crc ^= 0x8005;
				}
			}

			return crc;
		}

		// Layer II codes 32 subbands 750 Hz wide, each sampled at 1500 Hz, so that a low note is a sine wave in subband 0
		bytes build_audio_frame(const char* tune, u32 frame)
		{
			constexpr int SAMPLES = 36;
			constexpr double SAMPLE_RATE = 1500.0;
			constexpr u32 FRAMES_PER_STEP = 8;
			constexpr double STEP_SECONDS = FRAMES_PER_STEP * AUDIO_FRAME_US / 1000000.0;

			const usz length = std::strlen(tune);
			const usz step = (frame / FRAMES_PER_STEP) % length;
			usz first = step;

			while (first > 0 && tune[first] == '-')
			{
				first--;
			}

			usz last = step + 1;

			while (last < length && tune[last] == '-')
			{
				last++;
			}

			const double freq = note_frequency(tune[first]);
			const double note_seconds = (last - first) * STEP_SECONDS;
			const u32 frame_in_note = static_cast<u32>(step - first) * FRAMES_PER_STEP + frame % FRAMES_PER_STEP;

			constexpr int CODE_BITS = 12;
			u16 codes[SAMPLES];

			for (int i = 0; i < SAMPLES; i++)
			{
				const double t = (frame_in_note * SAMPLES + i) / SAMPLE_RATE;
				const double envelope = std::min(std::min(t / 0.01, (note_seconds - t) / 0.03), 1.0) * std::exp(-1.5 * t);
				double x = freq > 0.0 ? 0.4 * envelope * std::sin(2.0 * 3.14159265358979 * freq * t) : 0.0;
				constexpr double half = 1 << (CODE_BITS - 1);
				x = x * (2.0 * half - 1.0) / (2.0 * half) - 1.0 / (2.0 * half);
				codes[i] = static_cast<u16>(static_cast<int>(std::floor(x * half)) + static_cast<int>(half));
			}

			bit_writer bw;
			std::vector<bool> crc_bits;

			const auto put = [&](int n, u32 v, bool crc)
			{
				for (int i = n - 1; i >= 0 && crc; i--)
				{
					crc_bits.push_back((v >> i) & 1);
				}

				bw.u(n, v);
			};

			constexpr u32 header = 0xa404; // 192 kbit/s, 48 kHz, stereo, original

			for (int i = 15; i >= 0; i--)
			{
				crc_bits.push_back((header >> i) & 1);
			}

			for (int sb = 0; sb < 27; sb++)
			{
				const int bits = sb < 11 ? 4 : (sb < 23 ? 3 : 2);

				for (int ch = 0; ch < 2; ch++)
				{
					put(bits, sb == 0 ? CODE_BITS - 1 : 0, true);
				}
			}

			for (int ch = 0; ch < 2; ch++)
			{
				put(2, 2, true); // one scale factor for the whole frame
			}

			for (int ch = 0; ch < 2; ch++)
			{
				put(6, 3, false); // which is 1.0
			}

			for (int i = 0; i < SAMPLES; i += 3)
			{
				for (int ch = 0; ch < 2; ch++)
				{
					for (int j = 0; j < 3; j++)
					{
						put(CODE_BITS, codes[i + j], false);
					}
				}
			}

			bw.align_zero();

			bytes data{0xff, 0xfc}; // syncword, MPEG-1, Layer II, with a CRC
			put16(data, header);
			put16(data, mpeg_audio_crc(crc_bits));
			append(data, bw.data());
			data.resize(AUDIO_FRAME_BYTES, 0);
			return data;
		}

		// DVB SI (ETSI EN 300 468)

		constexpr u16 PID_NIT = 0x10;
		constexpr u16 PID_SDT = 0x11;
		constexpr u16 PID_EIT = 0x12;
		constexpr u16 PID_TDT = 0x14;

		u16 pmt_pid(u32 index) { return static_cast<u16>(0x100 + index * 0x10); }
		u16 video_pid(u32 index) { return static_cast<u16>(0x101 + index * 0x10); }
		u16 audio_pid(u32 index) { return static_cast<u16>(0x102 + index * 0x10); }

		// MJD and BCD time (Annex C)
		void put_utc(bytes& b, std::time_t t)
		{
			const u32 mjd = static_cast<u32>(t / 86400 + 40587);
			const u32 secs = static_cast<u32>(t % 86400);
			put16(b, mjd);
			b.push_back(bcd(secs / 3600));
			b.push_back(bcd((secs / 60) % 60));
			b.push_back(bcd(secs % 60));
		}

		bytes build_pat(const mux_info& mux)
		{
			bytes body;
			put16(body, 0);
			put16(body, 0xe000 | PID_NIT);

			for (u32 i = 0; i < mux.num_services; i++)
			{
				put16(body, mux.services[i].service_id);
				put16(body, 0xe000 | pmt_pid(i));
			}

			return psi_section(0x00, mux.transport_stream_id, body);
		}

		bytes build_pmt(const service_info& service, u32 index)
		{
			const bool tv = service.type == 0x01;
			bytes body;
			put16(body, 0xe000 | (tv ? video_pid(index) : audio_pid(index))); // PCR_PID
			put16(body, 0xf000);

			if (tv)
			{
				body.push_back(0x02); // MPEG-2 video
				put16(body, 0xe000 | video_pid(index));
				put16(body, 0xf000);
			}

			const bytes lang = descriptor(0x0a, { 'e', 'n', 'g', 0x00 });
			body.push_back(0x03); // MPEG-1 audio
			put16(body, 0xe000 | audio_pid(index));
			put16(body, static_cast<u32>(0xf000 | lang.size()));
			append(body, lang);

			return psi_section(0x02, service.service_id, body);
		}

		bytes build_sdt(const mux_info& mux)
		{
			bytes body;
			put16(body, ORIGINAL_NETWORK_ID);
			body.push_back(0xff);

			for (u32 i = 0; i < mux.num_services; i++)
			{
				const service_info& s = mux.services[i];
				bytes sd{s.type};
				const bytes provider = text("RPCS3");
				const bytes name = text(s.name);
				sd.push_back(static_cast<u8>(provider.size()));
				append(sd, provider);
				sd.push_back(static_cast<u8>(name.size()));
				append(sd, name);
				const bytes desc = descriptor(0x48, sd);

				put16(body, s.service_id);
				body.push_back(0xfd); // EIT present/following
				put16(body, static_cast<u32>(0x8000 | desc.size())); // running
				append(body, desc);
			}

			return psi_section(0x42, mux.transport_stream_id, body);
		}

		bytes build_nit()
		{
			bytes body;
			const bytes name = descriptor(0x40, text("RPCS3 Network"));
			put16(body, static_cast<u32>(0xf000 | name.size()));
			append(body, name);

			bytes loop;

			for (const mux_info& mux : s_muxes)
			{
				bytes list;
				bytes lcns;

				for (u32 i = 0; i < mux.num_services; i++)
				{
					put16(list, mux.services[i].service_id);
					list.push_back(mux.services[i].type);
					put16(lcns, mux.services[i].service_id);
					put16(lcns, 0xfc00 | mux.services[i].lcn);
				}

				bytes delivery;
				put32(delivery, mux.frequency_khz * 100); // centre_frequency in 10 Hz units
				delivery.push_back(0x1f);                 // 8 MHz, no time slicing or MPE-FEC
				delivery.push_back(0x81);                 // 64-QAM, non hierarchical, 2/3
				delivery.push_back(0x02);                 // 8K mode, 1/32 guard interval
				put32(delivery, 0xffffffff);

				bytes descs;
				append(descs, descriptor(0x41, list));
				append(descs, descriptor(0x5a, delivery));
				append(descs, descriptor(0x5f, { 0x00, 0x00, 0x23, 0x3a })); // private data specifier: UK DTT
				append(descs, descriptor(0x83, lcns));                     // logical channel numbers

				put16(loop, mux.transport_stream_id);
				put16(loop, ORIGINAL_NETWORK_ID);
				put16(loop, static_cast<u32>(0xf000 | descs.size()));
				append(loop, descs);
			}

			put16(body, static_cast<u32>(0xf000 | loop.size()));
			append(body, loop);
			return psi_section(0x40, NETWORK_ID, body);
		}

		bytes build_tdt(std::time_t now)
		{
			bytes s{0x70, 0x70, 0x05};
			put_utc(s, now);
			return s;
		}

		// EIT present/following: a programme every half hour
		bytes build_eit(const mux_info& mux, const service_info& service, std::time_t now, bool following)
		{
			const std::time_t slot = now / 1800 * 1800 + (following ? 1800 : 0);
			const u16 event_id = static_cast<u16>((slot / 1800) & 0xffff);

			bytes body;
			put16(body, mux.transport_stream_id);
			put16(body, ORIGINAL_NETWORK_ID);
			body.push_back(1); // segment_last_section_number
			body.push_back(0x4e);

			const std::string title = following ? "Test Card (next)" : "Test Card";
			const std::string desc_text = fmt::format("Generated by RPCS3 on %s.", service.name);
			bytes sed{'e', 'n', 'g'};
			sed.push_back(static_cast<u8>(title.size()));
			sed.insert(sed.end(), title.begin(), title.end());
			sed.push_back(static_cast<u8>(desc_text.size()));
			sed.insert(sed.end(), desc_text.begin(), desc_text.end());
			const bytes desc = descriptor(0x4d, sed);

			put16(body, event_id);
			put_utc(body, slot);
			body.push_back(bcd(0)); // duration 00:30:00
			body.push_back(bcd(30));
			body.push_back(bcd(0));
			put16(body, static_cast<u32>((following ? 0x2000 : 0x8000) | desc.size())); // not running yet / running
			append(body, desc);

			return psi_section(0x4e, service.service_id, body, following ? 1 : 0, 1);
		}

	}

	const std::vector<mux_info>& muxes()
	{
		return s_muxes;
	}

	const mux_info* find_mux(u32 frequency_khz)
	{
		for (const mux_info& mux : s_muxes)
		{
			if (std::abs(static_cast<s64>(mux.frequency_khz) - frequency_khz) <= 1500)
			{
				return &mux;
			}
		}

		return nullptr;
	}

	struct stream_generator::impl
	{
		const mux_info& mux;
		ts_muxer muxer;
		std::time_t start_time = std::time(nullptr);
		u64 next_video_us = 0;
		u64 next_audio_us = 0;
		u64 next_psi_us = 0;
		u64 next_si_us = 0;
		u32 video_frame = 0;
		u32 audio_frame = 0;
		std::map<u32, std::pair<u32, bytes>> pictures; // per service: second -> coded picture
		std::unique_ptr<picture> pic = std::make_unique<picture>(WIDTH, HEIGHT);

		// Presentation runs this far behind the PCR (90 kHz)
		static constexpr s64 PTS_DELAY = 45000;

		explicit impl(const mux_info& m) : mux(m) {}

		static s64 ticks(u64 us) { return static_cast<s64>(us * 9 / 100); }

		void write_psi(bytes& out)
		{
			muxer.write_section(0, build_pat(mux), out);

			for (u32 i = 0; i < mux.num_services; i++)
			{
				muxer.write_section(pmt_pid(i), build_pmt(mux.services[i], i), out);
			}
		}

		void write_si(u64 time_us, bytes& out)
		{
			const std::time_t now = start_time + static_cast<std::time_t>(time_us / 1000000);
			muxer.write_section(PID_SDT, build_sdt(mux), out);
			muxer.write_section(PID_NIT, build_nit(), out);
			muxer.write_section(PID_TDT, build_tdt(now), out);

			for (u32 i = 0; i < mux.num_services; i++)
			{
				muxer.write_section(PID_EIT, build_eit(mux, mux.services[i], now, false), out);
				muxer.write_section(PID_EIT, build_eit(mux, mux.services[i], now, true), out);
			}
		}

		void write_video(u64 time_us, bytes& out)
		{
			const u32 seconds = video_frame / FPS;

			for (u32 i = 0; i < mux.num_services; i++)
			{
				const service_info& s = mux.services[i];

				if (s.type != 0x01)
				{
					continue;
				}

				auto& [cached_second, coded] = pictures[i];

				if (coded.empty() || cached_second != seconds)
				{
					draw_picture(s, seconds, *pic);
					coded = encode_mpeg2(*pic, video_frame, FRAME_RATE_CODE, FPS);
					cached_second = seconds;
				}

				bytes pes = pes_header(0xe0, coded.size(), ticks(time_us) + PTS_DELAY);
				append(pes, coded);
				muxer.packetize(video_pid(i), pes, true, ticks(time_us), out);
			}

			video_frame++;
		}

		void write_audio(u64 time_us, bytes& out)
		{
			for (u32 i = 0; i < mux.num_services; i++)
			{
				const service_info& s = mux.services[i];
				const bytes frame = build_audio_frame(s.tune, audio_frame);
				bytes pes = pes_header(0xc0, frame.size(), ticks(time_us) + PTS_DELAY);
				append(pes, frame);

				// Radio services carry their PCR on the audio PID
				const s64 pcr = s.type == 0x01 || audio_frame % 2 ? -1 : ticks(time_us);
				muxer.packetize(audio_pid(i), pes, true, pcr, out);
			}

			audio_frame++;
		}
	};

	stream_generator::stream_generator(const mux_info& mux)
		: m_impl(new impl(mux))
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
			const u64 next = std::min({ s.next_video_us, s.next_audio_us, s.next_psi_us, s.next_si_us });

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
			else if (next == s.next_video_us)
			{
				s.write_video(next, out);
				s.next_video_us += 1000000 / FPS;
			}
			else
			{
				s.write_audio(next, out);
				s.next_audio_us += AUDIO_FRAME_US;
			}
		}
	}
}
