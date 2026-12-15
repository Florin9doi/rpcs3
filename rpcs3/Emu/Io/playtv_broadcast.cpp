#include "stdafx.h"
#include "playtv_broadcast.h"

#include <algorithm>
#include <cmath>
#include <ctime>
#include <map>

namespace playtv
{
	namespace
	{
		using bytes = std::vector<u8>;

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

		void put16(bytes& b, u32 v)
		{
			b.push_back(static_cast<u8>(v >> 8));
			b.push_back(static_cast<u8>(v));
		}

		void put32(bytes& b, u32 v)
		{
			put16(b, v >> 16);
			put16(b, v);
		}

		void append(bytes& b, const bytes& more)
		{
			b.insert(b.end(), more.begin(), more.end());
		}

		class bit_writer
		{
		public:
			void bit(u32 b)
			{
				m_cur = static_cast<u8>((m_cur << 1) | (b & 1));

				if (++m_bits == 8)
				{
					m_buf.push_back(m_cur);
					m_cur = 0;
					m_bits = 0;
				}
			}

			void u(int n, u32 v)
			{
				for (int i = n - 1; i >= 0; i--)
				{
					bit((v >> i) & 1);
				}
			}

			// A VLC given as a string of '0' and '1'
			void code(const char* c)
			{
				for (; *c; c++)
				{
					bit(*c == '1');
				}
			}

			void align_zero()
			{
				while (m_bits)
				{
					bit(0);
				}
			}

			bytes& data() { return m_buf; }

		private:
			bytes m_buf;
			u8 m_cur = 0;
			int m_bits = 0;
		};

		// MPEG-2 systems

		constexpr usz TS_PACKET_SIZE = 188;

		u32 crc32_mpeg(const u8* data, usz size)
		{
			u32 crc = 0xffffffff;

			for (usz i = 0; i < size; i++)
			{
				crc ^= static_cast<u32>(data[i]) << 24;

				for (int b = 0; b < 8; b++)
				{
					crc = (crc & 0x80000000) ? (crc << 1) ^ 0x04c11db7 : crc << 1;
				}
			}

			return crc;
		}

		// A section with the long syntax, version 0, its CRC appended
		bytes psi_section(u8 table_id, u16 extension, const bytes& body, u8 section_number = 0, u8 last_section_number = 0)
		{
			bytes s;
			s.push_back(table_id);
			const usz length = 5 + body.size() + 4;
			put16(s, static_cast<u32>(0x8000 | 0x3000 | (table_id >= 0x40 ? 0x4000 : 0) | length));
			put16(s, extension);
			s.push_back(0xc1); // version 0, current
			s.push_back(section_number);
			s.push_back(last_section_number);
			append(s, body);
			put32(s, crc32_mpeg(s.data(), s.size()));
			return s;
		}

		bytes descriptor(u8 tag, const bytes& body)
		{
			bytes d{tag, static_cast<u8>(body.size())};
			append(d, body);
			return d;
		}

		bytes text(const char* s)
		{
			return bytes(s, s + std::strlen(s));
		}

		class ts_muxer
		{
		public:
			// Splits a payload into packets, the last one padded through its adaptation field
			void packetize(u16 pid, const bytes& payload, bool pusi, s64 pcr, bytes& out)
			{
				usz pos = 0;
				bool first = true;

				while (pos < payload.size() || first)
				{
					u8 pkt[TS_PACKET_SIZE];
					pkt[0] = 0x47;
					pkt[1] = static_cast<u8>(((first && pusi) ? 0x40 : 0) | (pid >> 8));
					pkt[2] = static_cast<u8>(pid);

					bytes adaptation;

					if (first && pcr >= 0)
					{
						const u64 base = static_cast<u64>(pcr) & 0x1ffffffffull;
						adaptation.push_back(0x10); // PCR_flag
						adaptation.push_back(static_cast<u8>(base >> 25));
						adaptation.push_back(static_cast<u8>(base >> 17));
						adaptation.push_back(static_cast<u8>(base >> 9));
						adaptation.push_back(static_cast<u8>(base >> 1));
						adaptation.push_back(static_cast<u8>(((base & 1) << 7) | 0x7e));
						adaptation.push_back(0);
					}

					const usz room = TS_PACKET_SIZE - 4 - (adaptation.empty() ? 0 : 1 + adaptation.size());
					const usz take = std::min(room, payload.size() - pos);

					if (take < room)
					{
						usz stuff = room - take;

						if (adaptation.empty())
						{
							stuff--;

							if (stuff > 0)
							{
								adaptation.push_back(0);
								stuff--;
							}
						}

						adaptation.insert(adaptation.end(), stuff, 0xff);
					}

					const bool has_adaptation = !adaptation.empty() || take + 4 < TS_PACKET_SIZE;
					pkt[3] = static_cast<u8>((has_adaptation ? 0x30 : 0x10) | (m_cc[pid] & 0xf));
					m_cc[pid]++;

					usz p = 4;

					if (has_adaptation)
					{
						pkt[p++] = static_cast<u8>(adaptation.size());
						std::memcpy(pkt + p, adaptation.data(), adaptation.size());
						p += adaptation.size();
					}

					std::memcpy(pkt + p, payload.data() + pos, take);
					ensure(p + take == TS_PACKET_SIZE);
					out.insert(out.end(), pkt, pkt + TS_PACKET_SIZE);
					pos += take;
					first = false;
				}
			}

			// One section after a pointer field, the last packet filled with 0xFF
			void write_section(u16 pid, const bytes& section, bytes& out)
			{
				bytes payload{0}; // pointer_field
				append(payload, section);
				constexpr usz per_packet = TS_PACKET_SIZE - 4;
				payload.resize((payload.size() + per_packet - 1) / per_packet * per_packet, 0xff);
				packetize(pid, payload, true, -1, out);
			}

		private:
			u8 m_cc[0x2000]{};
		};

		// Test card

		constexpr int WIDTH = 720;
		constexpr int HEIGHT = 576;
		constexpr int FPS = 25;

		struct picture
		{
			u8 y[WIDTH * HEIGHT];
			u8 cb[WIDTH * HEIGHT / 4];
			u8 cr[WIDTH * HEIGHT / 4];
		};

		struct rgb
		{
			int r, g, b;
		};

		void to_ycbcr(rgb c, u8* y, u8* cb, u8* cr)
		{
			*y = static_cast<u8>(std::clamp((66 * c.r + 129 * c.g + 25 * c.b + 128) / 256 + 16, 16, 235));
			*cb = static_cast<u8>(std::clamp((-38 * c.r - 74 * c.g + 112 * c.b + 128) / 256 + 128, 16, 240));
			*cr = static_cast<u8>(std::clamp((112 * c.r - 94 * c.g - 18 * c.b + 128) / 256 + 128, 16, 240));
		}

		void fill_rect(picture& pic, int x0, int y0, int w, int h, rgb c)
		{
			u8 yv, cbv, crv;
			to_ycbcr(c, &yv, &cbv, &crv);
			const int x1 = std::min(x0 + w, WIDTH);
			const int y1 = std::min(y0 + h, HEIGHT);
			x0 = std::max(x0, 0);
			y0 = std::max(y0, 0);

			for (int y = y0; y < y1; y++)
			{
				std::memset(pic.y + y * WIDTH + x0, yv, x1 - x0);
			}

			for (int y = y0 / 2; y < (y1 + 1) / 2; y++)
			{
				std::memset(pic.cb + y * (WIDTH / 2) + x0 / 2, cbv, (x1 - x0 + 1) / 2);
				std::memset(pic.cr + y * (WIDTH / 2) + x0 / 2, crv, (x1 - x0 + 1) / 2);
			}
		}

		// 5x7 glyphs for 0-9 and ':', one byte per row, the low 5 bits
		const u8 font[11][7] =
		{
			{ 0x0e, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0e },
			{ 0x04, 0x0c, 0x04, 0x04, 0x04, 0x04, 0x0e },
			{ 0x0e, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1f },
			{ 0x1f, 0x02, 0x04, 0x02, 0x01, 0x11, 0x0e },
			{ 0x02, 0x06, 0x0a, 0x12, 0x1f, 0x02, 0x02 },
			{ 0x1f, 0x10, 0x1e, 0x01, 0x01, 0x11, 0x0e },
			{ 0x06, 0x08, 0x10, 0x1e, 0x11, 0x11, 0x0e },
			{ 0x1f, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08 },
			{ 0x0e, 0x11, 0x11, 0x0e, 0x11, 0x11, 0x0e },
			{ 0x0e, 0x11, 0x11, 0x0f, 0x01, 0x02, 0x0c },
			{ 0x00, 0x0c, 0x0c, 0x00, 0x0c, 0x0c, 0x00 },
		};

		void draw_text(picture& pic, int x, int y, int scale, const char* str, rgb c)
		{
			for (const char* p = str; *p; p++)
			{
				const int glyph = *p == ':' ? 10 : *p - '0';

				if (glyph >= 0 && glyph <= 10)
				{
					for (int row = 0; row < 7; row++)
					{
						for (int col = 0; col < 5; col++)
						{
							if (font[glyph][row] & (0x10 >> col))
							{
								fill_rect(pic, x + col * scale, y + row * scale, scale, scale, c);
							}
						}
					}
				}

				x += 6 * scale;
			}
		}

		constexpr rgb black{0, 0, 0};
		constexpr rgb white{255, 255, 255};

		// The picture is coded with one value per 8x8 block (16x16 for colour), so everything is on 16 pixel boundaries
		void draw_background(int pattern, picture& pic)
		{
			switch (pattern % 4)
			{
			case 0:
			{
				// 75% colour bars
				static const rgb bars[7] =
				{
					{ 191, 191, 191 }, { 191, 191, 0 }, { 0, 191, 191 }, { 0, 191, 0 },
					{ 191, 0, 191 }, { 191, 0, 0 }, { 0, 0, 191 },
				};
				static const int edges[8] = { 0, 112, 208, 304, 416, 512, 608, 720 };

				for (int i = 0; i < 7; i++)
				{
					fill_rect(pic, edges[i], 0, edges[i + 1] - edges[i], 432, bars[i]);
					fill_rect(pic, edges[i], 432, edges[i + 1] - edges[i], 144, bars[6 - i]);
				}
				break;
			}
			case 1:
			{
				// Grey ramp above, hue ramp below
				for (int x = 0; x < WIDTH; x += 16)
				{
					const int v = x * 255 / (WIDTH - 16);
					fill_rect(pic, x, 0, 16, 288, { v, v, v });
					fill_rect(pic, x, 288, 16, 288, { v, 255 - v, 128 });
				}
				break;
			}
			case 2:
			{
				// A checkerboard of 144 pixel squares
				for (int y = 0; y < HEIGHT; y += 144)
				{
					for (int x = 0; x < WIDTH; x += 144)
					{
						const bool odd = ((x + y) / 144) & 1;
						fill_rect(pic, x, y, 144, 144, odd ? rgb{ 32, 64, 160 } : rgb{ 224, 192, 32 });
					}
				}
				break;
			}
			default:
			{
				// A vertical rainbow
				for (int y = 0; y < HEIGHT; y += 16)
				{
					const int t = y * 6 * 256 / HEIGHT;
					const int seg = t / 256, f = t % 256;
					rgb c;

					switch (seg)
					{
					case 0: c = { 255, f, 0 }; break;
					case 1: c = { 255 - f, 255, 0 }; break;
					case 2: c = { 0, 255, f }; break;
					case 3: c = { 0, 255 - f, 255 }; break;
					case 4: c = { f, 0, 255 }; break;
					default: c = { 255, 0, 255 - f }; break;
					}

					fill_rect(pic, 0, y, WIDTH, 16, c);
				}
				break;
			}
			}
		}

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

		// MPEG-2 video (ISO/IEC 13818-2): intra frames coded with the DC coefficients only

		const char* const dc_luma_size_codes[12] =
		{
			"100", "00", "01", "101", "110", "1110", "11110", "111110", "1111110", "11111110", "111111110", "111111111"
		};

		const char* const dc_chroma_size_codes[12] =
		{
			"00", "01", "10", "110", "1110", "11110", "111110", "1111110", "11111110", "111111110", "1111111110", "1111111111"
		};

		void write_dc(bit_writer& bw, int diff, bool chroma)
		{
			const int abs_diff = std::abs(diff);
			int size = 0;

			while ((1 << size) <= abs_diff)
			{
				size++;
			}

			bw.code(chroma ? dc_chroma_size_codes[size] : dc_luma_size_codes[size]);

			if (size)
			{
				bw.u(size, diff > 0 ? diff : diff + (1 << size) - 1);
			}

			bw.code("10"); // End of block (table B.14)
		}

		int block_average(const u8* plane, int stride, int x, int y)
		{
			int sum = 0;

			for (int j = 0; j < 8; j++)
			{
				for (int i = 0; i < 8; i++)
				{
					sum += plane[(y + j) * stride + x + i];
				}
			}

			return (sum + 32) / 64;
		}

		bytes encode_mpeg2(const picture& pic, u32 frame)
		{
			bit_writer bw;

			// Sequence header
			bw.u(32, 0x000001b3);
			bw.u(12, WIDTH);
			bw.u(12, HEIGHT);
			bw.u(4, 3);       // aspect ratio 16:9
			bw.u(4, 3);       // 25 fps
			bw.u(18, 15000000 / 400); // bit rate
			bw.u(1, 1);
			bw.u(10, 112);    // vbv_buffer_size
			bw.u(1, 0);       // constrained_parameters_flag
			bw.u(1, 0);       // load_intra_quantiser_matrix
			bw.u(1, 0);       // load_non_intra_quantiser_matrix
			bw.align_zero();

			// Sequence extension: Main profile at Main level, progressive, 4:2:0
			bw.u(32, 0x000001b5);
			bw.u(4, 1);
			bw.u(8, 0x48);
			bw.u(1, 1);       // progressive_sequence
			bw.u(2, 1);       // chroma_format 4:2:0
			bw.u(2, 0);
			bw.u(2, 0);
			bw.u(12, 0);
			bw.u(1, 1);
			bw.u(8, 0);
			bw.u(1, 0);       // low_delay
			bw.u(2, 0);
			bw.u(5, 0);
			bw.align_zero();

			// GOP header, every picture is its own closed GOP
			const u32 seconds = frame / FPS;
			bw.u(32, 0x000001b8);
			bw.u(1, 0);
			bw.u(5, (seconds / 3600) % 24);
			bw.u(6, (seconds / 60) % 60);
			bw.u(1, 1);
			bw.u(6, seconds % 60);
			bw.u(6, frame % FPS);
			bw.u(1, 1);       // closed_gop
			bw.u(1, 0);       // broken_link
			bw.align_zero();

			// Picture header
			bw.u(32, 0x00000100);
			bw.u(10, 0);      // temporal_reference
			bw.u(3, 1);       // I picture
			bw.u(16, 0xffff); // vbv_delay
			bw.u(1, 0);
			bw.align_zero();

			// Picture coding extension
			bw.u(32, 0x000001b5);
			bw.u(4, 8);
			bw.u(16, 0xffff); // f_codes
			bw.u(2, 0);       // intra_dc_precision: 8 bits
			bw.u(2, 3);       // frame picture
			bw.u(1, 0);       // top_field_first
			bw.u(1, 1);       // frame_pred_frame_dct
			bw.u(1, 0);       // concealment_motion_vectors
			bw.u(1, 0);       // q_scale_type
			bw.u(1, 0);       // intra_vlc_format
			bw.u(1, 0);       // alternate_scan
			bw.u(1, 0);       // repeat_first_field
			bw.u(1, 1);       // chroma_420_type
			bw.u(1, 1);       // progressive_frame
			bw.u(1, 0);       // composite_display_flag
			bw.align_zero();

			// One slice per macroblock row
			for (int my = 0; my < HEIGHT / 16; my++)
			{
				bw.u(32, 0x00000101 + my);
				bw.u(5, 8);   // quantiser_scale_code
				bw.u(1, 0);   // extra_bit_slice

				int pred_y = 128, pred_cb = 128, pred_cr = 128;

				for (int mx = 0; mx < WIDTH / 16; mx++)
				{
					bw.code("1"); // macroblock_address_increment 1
					bw.code("1"); // macroblock_type: intra

					for (int b = 0; b < 4; b++)
					{
						const int dc = block_average(pic.y, WIDTH, mx * 16 + (b & 1) * 8, my * 16 + (b >> 1) * 8);
						write_dc(bw, dc - pred_y, false);
						pred_y = dc;
					}

					const int cb = block_average(pic.cb, WIDTH / 2, mx * 8, my * 8);
					write_dc(bw, cb - pred_cb, true);
					pred_cb = cb;

					const int cr = block_average(pic.cr, WIDTH / 2, mx * 8, my * 8);
					write_dc(bw, cr - pred_cr, true);
					pred_cr = cr;
				}

				bw.align_zero();
			}

			return std::move(bw.data());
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

		u8 bcd(u32 v)
		{
			return static_cast<u8>(((v / 10) << 4) | (v % 10));
		}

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

		bytes pes_header(u8 stream_id, usz payload_size, s64 pts)
		{
			bytes h{0x00, 0x00, 0x01, stream_id};
			put16(h, stream_id >= 0xe0 ? 0 : static_cast<u32>(3 + 5 + payload_size));
			h.push_back(0x80);
			h.push_back(0x80); // PTS only
			h.push_back(5);
			const u64 p = static_cast<u64>(pts) & 0x1ffffffffull;
			h.push_back(static_cast<u8>(0x21 | ((p >> 29) & 0x0e)));
			put16(h, static_cast<u32>(((p >> 14) & 0xfffe) | 1));
			put16(h, static_cast<u32>(((p << 1) & 0xfffe) | 1));
			return h;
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
		std::unique_ptr<picture> pic = std::make_unique<picture>();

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
					coded = encode_mpeg2(*pic, video_frame);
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
