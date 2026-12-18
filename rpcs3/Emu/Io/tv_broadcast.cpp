#include "stdafx.h"
#include "tv_broadcast.h"

#include <algorithm>

namespace tv
{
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

	u8 bcd(u32 v)
	{
		return static_cast<u8>(((v / 10) << 4) | (v % 10));
	}

	void bit_writer::bit(u32 b)
	{
		m_cur = static_cast<u8>((m_cur << 1) | (b & 1));

		if (++m_bits == 8)
		{
			m_buf.push_back(m_cur);
			m_cur = 0;
			m_bits = 0;
		}
	}

	void bit_writer::u(int n, u32 v)
	{
		for (int i = n - 1; i >= 0; i--)
		{
			bit((v >> i) & 1);
		}
	}

	void bit_writer::code(const char* c)
	{
		for (; *c; c++)
		{
			bit(*c == '1');
		}
	}

	void bit_writer::align_zero()
	{
		while (m_bits)
		{
			bit(0);
		}
	}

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

	bytes psi_section(u8 table_id, u16 extension, const bytes& body, u8 section_number, u8 last_section_number)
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

	bytes short_section_with_crc(u8 table_id, const bytes& body)
	{
		bytes s;
		s.push_back(table_id);
		put16(s, static_cast<u32>(0x3000 | (body.size() + 4)));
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

	void ts_muxer::packetize(u16 pid, const bytes& payload, bool pusi, s64 pcr, bytes& out)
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

	void ts_muxer::write_section(u16 pid, const bytes& section, bytes& out)
	{
		bytes payload{0}; // pointer_field
		append(payload, section);
		constexpr usz per_packet = TS_PACKET_SIZE - 4;
		payload.resize((payload.size() + per_packet - 1) / per_packet * per_packet, 0xff);
		packetize(pid, payload, true, -1, out);
	}

	picture::picture(int width, int height)
		: width(width), height(height), y(width * height), cb(width * height / 4), cr(width * height / 4)
	{
	}

	namespace
	{
		void to_ycbcr(rgb c, u8* y, u8* cb, u8* cr)
		{
			*y = static_cast<u8>(std::clamp((66 * c.r + 129 * c.g + 25 * c.b + 128) / 256 + 16, 16, 235));
			*cb = static_cast<u8>(std::clamp((-38 * c.r - 74 * c.g + 112 * c.b + 128) / 256 + 128, 16, 240));
			*cr = static_cast<u8>(std::clamp((112 * c.r - 94 * c.g - 18 * c.b + 128) / 256 + 128, 16, 240));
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

		int align16(int v)
		{
			return v / 16 * 16;
		}
	}

	void fill_rect(picture& pic, int x0, int y0, int w, int h, rgb c)
	{
		u8 yv, cbv, crv;
		to_ycbcr(c, &yv, &cbv, &crv);
		const int x1 = std::min(x0 + w, pic.width);
		const int y1 = std::min(y0 + h, pic.height);
		x0 = std::max(x0, 0);
		y0 = std::max(y0, 0);

		if (x1 <= x0 || y1 <= y0)
		{
			return;
		}

		for (int y = y0; y < y1; y++)
		{
			std::memset(pic.y.data() + y * pic.width + x0, yv, x1 - x0);
		}

		for (int y = y0 / 2; y < (y1 + 1) / 2; y++)
		{
			std::memset(pic.cb.data() + y * (pic.width / 2) + x0 / 2, cbv, (x1 - x0 + 1) / 2);
			std::memset(pic.cr.data() + y * (pic.width / 2) + x0 / 2, crv, (x1 - x0 + 1) / 2);
		}
	}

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

	// The picture is coded with one value per 8x8 block (16x16 for colour), so everything is on 16 pixel boundaries
	void draw_background(int pattern, picture& pic)
	{
		const int width = pic.width;
		const int height = pic.height;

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
			const int split = align16(height * 3 / 4);

			for (int i = 0; i < 7; i++)
			{
				const int x0 = align16(edges[i] * width / 720);
				const int x1 = align16(edges[i + 1] * width / 720);
				fill_rect(pic, x0, 0, x1 - x0, split, bars[i]);
				fill_rect(pic, x0, split, x1 - x0, height - split, bars[6 - i]);
			}
			break;
		}
		case 1:
		{
			// Grey ramp above, hue ramp below
			const int split = align16(height / 2);

			for (int x = 0; x < width; x += 16)
			{
				const int v = x * 255 / (width - 16);
				fill_rect(pic, x, 0, 16, split, { v, v, v });
				fill_rect(pic, x, split, 16, height - split, { v, 255 - v, 128 });
			}
			break;
		}
		case 2:
		{
			// A checkerboard of 144 pixel squares
			for (int y = 0; y < height; y += 144)
			{
				for (int x = 0; x < width; x += 144)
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
			for (int y = 0; y < height; y += 16)
			{
				const int t = y * 6 * 256 / height;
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

				fill_rect(pic, 0, y, width, 16, c);
			}
			break;
		}
		}
	}

	namespace
	{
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
	}

	bytes encode_mpeg2(const picture& pic, u32 frame, u8 frame_rate_code, u32 fps)
	{
		bit_writer bw;

		// Sequence header
		bw.u(32, 0x000001b3);
		bw.u(12, pic.width);
		bw.u(12, pic.height);
		bw.u(4, 3);       // aspect ratio 16:9
		bw.u(4, frame_rate_code);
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
		const u32 seconds = frame / fps;
		bw.u(32, 0x000001b8);
		bw.u(1, 0);
		bw.u(5, (seconds / 3600) % 24);
		bw.u(6, (seconds / 60) % 60);
		bw.u(1, 1);
		bw.u(6, seconds % 60);
		bw.u(6, frame % fps);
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
		for (int my = 0; my < pic.height / 16; my++)
		{
			bw.u(32, 0x00000101 + my);
			bw.u(5, 8);   // quantiser_scale_code
			bw.u(1, 0);   // extra_bit_slice

			int pred_y = 128, pred_cb = 128, pred_cr = 128;

			for (int mx = 0; mx < pic.width / 16; mx++)
			{
				bw.code("1"); // macroblock_address_increment 1
				bw.code("1"); // macroblock_type: intra

				for (int b = 0; b < 4; b++)
				{
					const int dc = block_average(pic.y.data(), pic.width, mx * 16 + (b & 1) * 8, my * 16 + (b >> 1) * 8);
					write_dc(bw, dc - pred_y, false);
					pred_y = dc;
				}

				const int cb = block_average(pic.cb.data(), pic.width / 2, mx * 8, my * 8);
				write_dc(bw, cb - pred_cb, true);
				pred_cb = cb;

				const int cr = block_average(pic.cr.data(), pic.width / 2, mx * 8, my * 8);
				write_dc(bw, cr - pred_cr, true);
				pred_cr = cr;
			}

			bw.align_zero();
		}

		return std::move(bw.data());
	}
}
