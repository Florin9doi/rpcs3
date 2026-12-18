#pragma once

#include "util/types.hpp"
#include <vector>

// Building blocks of the synthetic broadcasts the emulated TV tuners receive (PlayTV, torne): MPEG-2 transport
// streams, PSI sections, and a test card coded as MPEG-2 video.
// Parts of it are adapted from psp-usb-accessory (T-DMB and 1seg tuners), GPL-2.0-or-later.
namespace tv
{
	using bytes = std::vector<u8>;

	void put16(bytes& b, u32 v);
	void put32(bytes& b, u32 v);
	void append(bytes& b, const bytes& more);
	u8 bcd(u32 v);

	class bit_writer
	{
	public:
		void bit(u32 b);
		void u(int n, u32 v);

		// A VLC given as a string of '0' and '1'
		void code(const char* c);
		void align_zero();

		bytes& data() { return m_buf; }

	private:
		bytes m_buf;
		u8 m_cur = 0;
		int m_bits = 0;
	};

	// MPEG-2 systems (ISO/IEC 13818-1)

	constexpr usz TS_PACKET_SIZE = 188;

	u32 crc32_mpeg(const u8* data, usz size);

	// A section with the long syntax, version 0, its CRC appended
	bytes psi_section(u8 table_id, u16 extension, const bytes& body, u8 section_number = 0, u8 last_section_number = 0);

	// A section with the short syntax and a CRC (like the TOT)
	bytes short_section_with_crc(u8 table_id, const bytes& body);

	bytes descriptor(u8 tag, const bytes& body);

	// A PES header with a PTS
	bytes pes_header(u8 stream_id, usz payload_size, s64 pts);

	class ts_muxer
	{
	public:
		// Splits a payload into packets, the last one padded through its adaptation field
		void packetize(u16 pid, const bytes& payload, bool pusi, s64 pcr, bytes& out);

		// One section after a pointer field, the last packet filled with 0xFF
		void write_section(u16 pid, const bytes& section, bytes& out);

	private:
		u8 m_cc[0x2000]{};
	};

	// Test card

	struct rgb
	{
		int r, g, b;
	};

	constexpr rgb black{0, 0, 0};
	constexpr rgb white{255, 255, 255};

	// A 4:2:0 picture, its dimensions multiples of 16
	struct picture
	{
		picture(int width, int height);

		int width;
		int height;
		std::vector<u8> y;
		std::vector<u8> cb;
		std::vector<u8> cr;
	};

	void fill_rect(picture& pic, int x0, int y0, int w, int h, rgb c);

	// Digits and ':' in a 5x7 font, each dot scale pixels wide
	void draw_text(picture& pic, int x, int y, int scale, const char* str, rgb c);

	// One of four backgrounds, on 16 pixel boundaries
	void draw_background(int pattern, picture& pic);

	// MPEG-2 video (ISO/IEC 13818-2) of the picture as an intra frame coded with the DC coefficients only, its own closed GOP.
	// frame_rate_code as in table 6-4, fps the rounded rate for the time code.
	bytes encode_mpeg2(const picture& pic, u32 frame, u8 frame_rate_code, u32 fps);
}
