#include "stdafx.h"
#include "escpr_renderer.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>

LOG_CHANNEL(escpr_log, "ESC/P-R");

namespace
{
	constexpr u8 ESC = 0x1b;

	// ESC class length32 name[4]
	constexpr usz raster_header_size = 10;

	// Sanity limits
	constexpr u32 max_command_size = 16 * 1024 * 1024;
	constexpr s32 max_page_dimension = 20'000;

	u16 read_le16(const u8* p) { return static_cast<u16>(p[0] | p[1] << 8); }
	u32 read_le32(const u8* p) { return p[0] | p[1] << 8 | p[2] << 16 | static_cast<u32>(p[3]) << 24; }
	u16 read_be16(const u8* p) { return static_cast<u16>(p[0] << 8 | p[1]); }
	u32 read_be32(const u8* p) { return static_cast<u32>(p[0]) << 24 | p[1] << 16 | p[2] << 8 | p[3]; }

	// The hosts convert their pictures to the color space of the printer: the primaries of Adobe RGB (1998) with a gamma of 1.8.
	// Convert them back to sRGB in place.
	void to_srgb(u8* rgb, usz pixels)
	{
		constexpr u32 steps = 4096;

		struct tables
		{
			std::array<f32, 256> linear;
			std::array<u8, steps + 1> srgb;

			tables()
			{
				for (u32 i = 0; i < linear.size(); i++)
				{
					linear[i] = std::pow(i / 255.f, 1.8f);
				}

				for (u32 i = 0; i <= steps; i++)
				{
					const f32 value = i / f32{steps};
					const f32 encoded = value <= 0.0031308f ? 12.92f * value : 1.055f * std::pow(value, 1 / 2.4f) - 0.055f;
					srgb[i] = static_cast<u8>(encoded * 255.f + 0.5f);
				}
			}
		};

		static const tables t;

		const auto encode = [](f32 value)
		{
			return t.srgb[static_cast<u32>(std::clamp(value, 0.f, 1.f) * steps + 0.5f)];
		};

		for (usz i = 0; i < pixels; i++, rgb += 3)
		{
			const f32 r = t.linear[rgb[0]];
			const f32 g = t.linear[rgb[1]];
			const f32 b = t.linear[rgb[2]];

			rgb[0] = encode(1.3984f * r - 0.3984f * g);
			rgb[1] = encode(g);
			rgb[2] = encode(1.0429f * b - 0.0429f * g);
		}
	}

	// Run length encoding in units of whole pixels: n < 0x80: n + 1 literal pixels, otherwise 257 - n times the next pixel
	void unpack_pixels(const u8* data, usz size, usz pixel_size, std::vector<u8>& out)
	{
		out.clear();

		for (usz pos = 0; pos < size;)
		{
			const u8 code = data[pos++];

			if (code < 0x80)
			{
				const usz bytes = std::min<usz>((code + 1) * pixel_size, size - pos);
				out.insert(out.end(), data + pos, data + pos + bytes);
				pos += bytes;
				continue;
			}

			if (size - pos < pixel_size)
			{
				return;
			}

			for (u32 i = 0; i < 257u - code; i++)
			{
				out.insert(out.end(), data + pos, data + pos + pixel_size);
			}

			pos += pixel_size;
		}
	}
}

escpr_renderer::escpr_renderer(std::unique_ptr<printer_page_output> output)
	: m_output(std::move(output))
{
}

void escpr_renderer::feed(const u8* data, usz size)
{
	m_buffer.insert(m_buffer.end(), data, data + size);

	usz pos = 0;

	while (pos < m_buffer.size())
	{
		const usz used = parse(m_buffer.data() + pos, m_buffer.size() - pos);

		if (!used)
		{
			break;
		}

		pos += used;
	}

	m_buffer.erase(m_buffer.begin(), m_buffer.begin() + pos);
}

void escpr_renderer::reset()
{
	end_page();

	m_buffer.clear();
	m_mode = mode::escp;
	m_palette.clear();
	m_use_palette = false;
	m_page_count = 0;
	m_paper_width = m_paper_height = 0;
	m_margin_left = m_margin_top = 0;
	m_area_width = m_area_height = 0;
}

usz escpr_renderer::parse(const u8* data, usz size)
{
	if (m_mode == mode::remote)
	{
		return parse_remote(data, size);
	}

	// Padding, form feeds...
	if (data[0] != ESC)
	{
		return 1;
	}

	if (size < 2)
	{
		return 0;
	}

	if (m_mode == mode::raster && data[1] >= 'a' && data[1] <= 'z')
	{
		return parse_raster(data, size);
	}

	return parse_escp(data, size);
}

usz escpr_renderer::parse_escp(const u8* data, usz size)
{
	switch (data[1])
	{
	case 0x01: // "@EJL ...\n" lines
	{
		usz pos = 2;

		while (pos < size && data[pos] == '@')
		{
			const void* end = std::memchr(data + pos, '\n', size - pos);

			if (!end)
			{
				return 0;
			}

			pos = static_cast<const u8*>(end) - data + 1;
		}

		return pos;
	}
	case '@': // Reset
	{
		m_mode = mode::escp;
		return 2;
	}
	case '(': // ESC ( command length16 parameters
	{
		if (size < 5 || size < 5u + read_le16(data + 3))
		{
			return 0;
		}

		const u16 length = read_le16(data + 3);

		if (data[2] == 'R' && length)
		{
			// The name follows a zero byte
			const std::string_view name(reinterpret_cast<const char*>(data + 6), length - 1);

			if (name.starts_with("REMOTE1"))
			{
				m_mode = mode::remote;
			}
			else if (name.starts_with("ESCPR")) // ESCPRJ for JPEG
			{
				m_mode = mode::raster;
			}
			else
			{
				escpr_log.warning("Unknown mode '%s'", name);
			}
		}

		return 5 + length;
	}
	default:
	{
		escpr_log.warning("Unknown command ESC 0x%02x", data[1]);
		return 2;
	}
	}
}

usz escpr_renderer::parse_remote(const u8* data, usz size)
{
	if (size < 4)
	{
		return 0;
	}

	// ESC 0 0 0 leaves the remote mode
	if (data[0] == ESC && !data[1] && !data[2] && !data[3])
	{
		m_mode = mode::escp;
		return 4;
	}

	const usz length = read_le16(data + 2);

	if (size < 4 + length)
	{
		return 0;
	}

	escpr_log.trace("Remote command %c%c: %s", data[0], data[1], fmt::buf_to_hexstring(data + 4, length));
	return 4 + length;
}

usz escpr_renderer::parse_raster(const u8* data, usz size)
{
	if (size < raster_header_size)
	{
		return 0;
	}

	const u32 length = read_le32(data + 2);

	if (length > max_command_size)
	{
		escpr_log.error("Invalid command ESC %c (length=0x%x)", data[1], length);
		return 2;
	}

	if (size < raster_header_size + length)
	{
		return 0;
	}

	raster_command({reinterpret_cast<const char*>(data + 6), 4}, data + raster_header_size, length);
	return raster_header_size + length;
}

void escpr_renderer::raster_command(std::string_view name, const u8* data, usz size)
{
	if (name == "dsnd")
	{
		draw_band(data, size);
		return;
	}

	// Without the pictures and palettes
	escpr_log.notice("%s (size=%d): %s", name, size, fmt::buf_to_hexstring(data, std::min<usz>(size, 32)));

	if (name == "setq")
	{
		set_quality(data, size);
	}
	else if (name == "setj")
	{
		set_job(data, size);
	}
	else if (name == "sttp")
	{
		begin_page();
	}
	else if (name == "jsnd")
	{
		if (m_in_page && size > 2 && m_content != page_content::rows)
		{
			if (m_content == page_content::none)
			{
				m_content = page_content::jpeg;
				m_output->begin_jpeg(m_page_count);
			}

			// The size of the data is repeated in front of it
			const usz count = std::min<usz>(read_be16(data), size - 2);
			m_output->write_jpeg(data + 2, count);
		}
	}
	else if (name == "endp")
	{
		end_page();
	}
	else if (name == "endj")
	{
		end_page();
		m_page_count = 0;
		m_mode = mode::escp;
	}
	else if (name != "seta" && name != "sets") // Automatic photo fix, paper source
	{
		escpr_log.warning("Unknown raster command '%s'", name);
	}
}

void escpr_renderer::set_quality(const u8* data, usz size)
{
	// Media type, quality, monochrome, brightness, contrast, saturation, color plane, palette size (16 bits)
	if (size < 9)
	{
		return;
	}

	m_use_palette = data[6] != 0;
	m_palette.assign(data + 9, data + size);
	to_srgb(m_palette.data(), m_palette.size() / 3);
}

void escpr_renderer::set_job(const u8* data, usz size)
{
	// Paper width and height, top and left margin (16 bits, signed), width and height of the printable area, resolution, direction
	if (size < 22)
	{
		return;
	}

	m_paper_width  = static_cast<s32>(read_be32(data));
	m_paper_height = static_cast<s32>(read_be32(data + 4));
	m_margin_top   = static_cast<s16>(read_be16(data + 8));
	m_margin_left  = static_cast<s16>(read_be16(data + 10));
	m_area_width   = static_cast<s32>(read_be32(data + 12));
	m_area_height  = static_cast<s32>(read_be32(data + 16));

	escpr_log.notice("Paper: %dx%d, printable area: %dx%d at %d,%d, resolution: %d", m_paper_width, m_paper_height,
		m_area_width, m_area_height, m_margin_left, m_margin_top, data[20]);
}

void escpr_renderer::begin_page()
{
	end_page();

	const auto valid = [](s32 width, s32 height)
	{
		return width > 0 && height > 0 && width <= max_page_dimension && height <= max_page_dimension;
	};

	if (!valid(m_paper_width, m_paper_height) || !valid(m_area_width, m_area_height))
	{
		escpr_log.error("Invalid page size: paper %dx%d, printable area %dx%d", m_paper_width, m_paper_height, m_area_width, m_area_height);
		return;
	}

	// Show the whole sheet. Borderless pictures are a bit larger than the paper, keep what would be sprayed over its edges.
	m_origin_x = std::max(m_margin_left, 0);
	m_origin_y = std::max(m_margin_top, 0);
	const s32 width  = std::max(m_paper_width - std::min(m_margin_left, 0), m_origin_x + m_area_width);
	const s32 height = std::max(m_paper_height - std::min(m_margin_top, 0), m_origin_y + m_area_height);

	m_page_count++;
	m_width = width;
	m_height = height;
	m_y = 0;
	m_content = page_content::none;
	m_in_page = true;
}

void escpr_renderer::begin_rows()
{
	m_content = page_content::rows;
	m_row.assign(usz{3} * m_width, 0xff);
	m_output->begin_page(m_page_count, m_width, m_height);
}

// Output the rows above y
void escpr_renderer::advance_to(u32 y)
{
	if (m_y >= y)
	{
		return;
	}

	m_output->write_row(m_row);
	std::fill(m_row.begin(), m_row.end(), 0xff);

	while (++m_y < y)
	{
		m_output->write_row(m_row);
	}
}

void escpr_renderer::draw_band(const u8* data, usz size)
{
	// x, y, compression, size of the data
	if (!m_in_page || size < 7 || m_content == page_content::jpeg)
	{
		return;
	}

	const u32 x = m_origin_x + read_be16(data);
	const u32 y = m_origin_y + read_be16(data + 2);
	const bool compressed = data[4] != 0;
	const usz count = std::min<usz>(read_be16(data + 5), size - 7);
	const usz pixel_size = m_use_palette ? 1 : 3;

	const u8* src = data + 7;
	usz src_size = count;

	thread_local std::vector<u8> unpacked;

	if (compressed)
	{
		unpack_pixels(src, count, pixel_size, unpacked);
		src = unpacked.data();
		src_size = unpacked.size();
	}

	if (x >= m_width || y >= m_height)
	{
		return;
	}

	if (m_content == page_content::none)
	{
		begin_rows();
	}

	if (y < m_y)
	{
		// The paper only moves forward
		escpr_log.error("Row %d was sent after row %d", y, m_y);
		return;
	}

	advance_to(y);

	const usz pixels = std::min<usz>(src_size / pixel_size, m_width - x);
	u8* dst = m_row.data() + usz{3} * x;

	if (!m_use_palette)
	{
		std::memcpy(dst, src, pixels * 3);
		to_srgb(dst, pixels);
		return;
	}

	for (usz i = 0; i < pixels; i++)
	{
		const usz entry = usz{3} * src[i];

		if (entry + 3 <= m_palette.size())
		{
			std::memcpy(dst + i * 3, m_palette.data() + entry, 3);
		}
	}
}

void escpr_renderer::end_page()
{
	if (!m_in_page)
	{
		return;
	}

	m_in_page = false;

	if (m_content == page_content::none)
	{
		begin_rows(); // Blank page
	}

	if (m_content == page_content::rows)
	{
		advance_to(m_height);
	}

	m_output->end_page();
	m_row = {};
}
