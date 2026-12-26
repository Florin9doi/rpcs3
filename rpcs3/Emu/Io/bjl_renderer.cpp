#include "stdafx.h"
#include "bjl_renderer.h"

#include <algorithm>
#include <cmath>

LOG_CHANNEL(bjl_log, "BJL");

namespace
{
	constexpr u32 DOTS_PER_PIXEL = 2; // 600 dpi are saved as 300 dpi
	constexpr u32 MAX_DOTS = 20000;   // Per side

	constexpr std::string_view INK_NAMES = "CMYKcmk";

	// Colors of overlapping inks. They were fitted to a chart printed with the driver of the PS3,
	// so that the prints look like the original pictures.
	struct ink_colors
	{
		static constexpr std::array<u32, bjl_renderer::ink_count> nodes = { 5, 5, 5, 3 };

		std::string_view inks;
		std::array<std::array<u8, 8>, bjl_renderer::ink_count> weights; // Amount of ink of each dot level
		std::array<f32, bjl_renderer::ink_count> curves;                // Exponents from the amount to the position in the table
		std::array<u8, 5 * 5 * 5 * 3 * 3> colors;                       // RGB, the last ink changes first
	};

	// Dye black (k) on glossy paper
	constexpr ink_colors photo_colors =
	{
		.inks = "CMYk",
		.weights =
		{{
			{ 0, 13, 41, 210, 255, 255, 255, 255 },
			{ 0, 26, 47, 94, 200, 255, 255, 255 },
			{ 0, 146, 255, 255, 255, 255, 255, 255 },
			{ 0, 252, 254, 255, 255, 255, 255, 255 },
		}},
		.curves = { 0.580f, 0.626f, 0.715f, 0.599f },
		.colors =
		{{
			255, 255, 255, 126, 130, 128, 4, 4, 1, 255, 255, 205, 126, 141, 101, 4, 28, 0, 255, 255, 151, 127, 157, 72, 6, 60, 1, 255, 255, 61, 129, 177, 35, 10, 99, 2, 255, 255, 0, 131, 199, 0, 15, 142, 0,
			255, 205, 255, 126, 92, 131, 5, 0, 7, 255, 182, 186, 125, 93, 97, 7, 11, 3, 254, 182, 109, 124, 104, 62, 13, 32, 3, 255, 184, 61, 127, 122, 33, 21, 64, 2, 249, 165, 0, 129, 140, 1, 27, 104, 0,
			255, 97, 255, 128, 48, 138, 8, 0, 19, 255, 81, 215, 127, 49, 104, 12, 3, 7, 253, 65, 98, 126, 53, 60, 24, 13, 2, 250, 64, 33, 130, 67, 26, 38, 33, 2, 239, 71, 0, 132, 82, 0, 43, 65, 0,
			255, 23, 255, 133, 16, 147, 16, 0, 37, 255, 61, 214, 134, 26, 110, 25, 0, 18, 247, 67, 105, 135, 32, 61, 39, 3, 5, 255, 51, 42, 142, 32, 21, 52, 13, 1, 255, 30, 0, 147, 30, 0, 60, 27, 0,
			255, 0, 255, 139, 0, 159, 28, 0, 59, 255, 0, 203, 143, 0, 116, 38, 0, 37, 255, 0, 97, 146, 1, 61, 50, 0, 18, 241, 0, 28, 146, 0, 16, 62, 0, 4, 237, 0, 0, 154, 0, 0, 77, 0, 0,
			135, 255, 255, 66, 129, 128, 0, 6, 0, 140, 253, 225, 66, 140, 109, 0, 28, 2, 150, 255, 149, 67, 156, 81, 0, 61, 7, 139, 255, 98, 68, 176, 48, 3, 99, 5, 140, 255, 0, 70, 199, 2, 8, 138, 0,
			127, 150, 255, 72, 78, 125, 1, 0, 1, 106, 139, 140, 65, 83, 87, 0, 0, 0, 109, 137, 114, 58, 96, 74, 5, 28, 8, 105, 141, 81, 61, 116, 48, 14, 56, 4, 115, 154, 4, 64, 147, 3, 16, 95, 0,
			154, 36, 255, 84, 31, 129, 2, 1, 12, 136, 73, 166, 73, 47, 88, 0, 0, 0, 120, 67, 94, 57, 51, 74, 17, 0, 0, 115, 71, 54, 58, 75, 37, 40, 6, 0, 112, 55, 0, 57, 96, 0, 27, 49, 0,
			185, 0, 255, 96, 8, 143, 7, 1, 36, 120, 51, 169, 82, 28, 103, 12, 0, 20, 94, 74, 55, 76, 40, 69, 34, 0, 0, 87, 75, 38, 79, 23, 8, 50, 0, 0, 129, 29, 0, 89, 8, 0, 46, 10, 0,
			168, 0, 255, 99, 0, 160, 18, 0, 65, 159, 0, 183, 98, 1, 121, 25, 0, 52, 151, 0, 121, 96, 0, 80, 34, 0, 34, 132, 0, 20, 84, 0, 0, 40, 0, 0, 110, 0, 0, 99, 0, 0, 59, 0, 0,
			22, 255, 255, 18, 132, 130, 0, 12, 2, 4, 255, 255, 15, 144, 120, 0, 34, 5, 6, 255, 185, 16, 159, 95, 0, 65, 11, 0, 255, 78, 16, 177, 56, 2, 97, 8, 0, 255, 0, 18, 196, 8, 7, 130, 1,
			76, 166, 255, 38, 79, 122, 0, 0, 1, 79, 148, 142, 40, 91, 81, 0, 4, 0, 69, 146, 102, 42, 98, 80, 4, 39, 15, 48, 181, 97, 41, 111, 57, 1, 52, 0, 11, 163, 0, 39, 138, 0, 8, 79, 0,
			105, 0, 255, 56, 25, 122, 0, 0, 10, 76, 58, 169, 58, 62, 65, 0, 0, 2, 53, 57, 86, 58, 51, 80, 19, 19, 19, 117, 21, 65, 49, 34, 13, 6, 10, 0, 78, 17, 0, 42, 55, 0, 8, 27, 0,
			131, 0, 255, 70, 7, 141, 2, 1, 37, 83, 28, 158, 66, 35, 97, 2, 0, 28, 48, 49, 68, 60, 32, 75, 15, 0, 20, 73, 24, 38, 53, 0, 16, 28, 0, 0, 67, 7, 0, 54, 0, 0, 27, 1, 0,
			122, 0, 255, 71, 0, 160, 9, 0, 69, 100, 0, 166, 68, 0, 121, 10, 0, 62, 84, 0, 119, 75, 0, 97, 12, 0, 52, 99, 0, 62, 59, 0, 17, 18, 0, 0, 77, 0, 0, 63, 0, 0, 38, 0, 0,
			0, 255, 255, 1, 139, 132, 0, 23, 10, 0, 255, 255, 0, 150, 124, 0, 47, 14, 0, 255, 201, 1, 162, 105, 0, 73, 18, 0, 255, 127, 0, 174, 73, 0, 95, 14, 0, 251, 86, 1, 184, 37, 2, 116, 5,
			15, 174, 255, 14, 82, 126, 1, 6, 11, 0, 146, 166, 18, 98, 87, 1, 20, 14, 0, 151, 114, 17, 105, 83, 0, 39, 14, 0, 142, 86, 2, 109, 49, 0, 50, 0, 0, 139, 14, 0, 110, 0, 0, 64, 0,
			8, 0, 255, 29, 22, 127, 2, 0, 21, 102, 29, 198, 54, 57, 70, 0, 0, 20, 52, 49, 73, 36, 48, 72, 0, 4, 12, 57, 52, 56, 5, 41, 8, 0, 8, 0, 0, 45, 0, 0, 33, 0, 0, 18, 0,
			123, 0, 255, 52, 5, 146, 0, 0, 44, 65, 29, 133, 56, 22, 99, 0, 0, 38, 57, 31, 75, 33, 7, 60, 0, 0, 25, 55, 17, 41, 26, 4, 22, 6, 0, 8, 29, 10, 2, 20, 4, 0, 10, 1, 0,
			123, 0, 255, 56, 0, 160, 1, 0, 71, 83, 0, 174, 42, 0, 112, 0, 0, 58, 74, 0, 99, 33, 0, 63, 0, 0, 34, 72, 0, 54, 41, 0, 33, 8, 0, 12, 53, 0, 2, 38, 0, 1, 18, 0, 0,
			0, 255, 250, 0, 145, 134, 0, 37, 21, 0, 241, 207, 0, 151, 119, 0, 62, 30, 0, 228, 181, 0, 156, 107, 0, 83, 34, 0, 234, 158, 0, 164, 93, 0, 95, 29, 0, 240, 140, 0, 170, 74, 0, 102, 16,
			0, 169, 255, 0, 78, 135, 0, 12, 25, 0, 143, 127, 4, 94, 95, 0, 34, 36, 0, 118, 117, 0, 97, 82, 0, 61, 47, 0, 152, 108, 0, 102, 71, 0, 64, 36, 0, 160, 87, 0, 104, 43, 0, 58, 12,
			0, 0, 255, 0, 4, 141, 0, 0, 34, 6, 40, 126, 7, 40, 94, 0, 3, 38, 0, 65, 80, 0, 49, 61, 0, 40, 55, 0, 82, 67, 0, 47, 46, 0, 37, 40, 0, 85, 40, 0, 47, 19, 0, 24, 9,
			29, 0, 255, 0, 0, 156, 0, 0, 52, 21, 0, 137, 0, 0, 94, 0, 0, 48, 25, 19, 75, 9, 9, 57, 0, 10, 43, 19, 29, 43, 8, 15, 33, 0, 12, 27, 8, 32, 13, 4, 17, 7, 0, 7, 5,
			119, 0, 249, 27, 0, 156, 0, 0, 70, 87, 0, 149, 0, 0, 100, 0, 0, 59, 59, 0, 81, 19, 0, 58, 0, 0, 37, 41, 0, 37, 20, 0, 28, 0, 0, 18, 25, 0, 0, 14, 0, 0, 1, 0, 0,
		}},
	};

	// Pigment black (K) on plain paper
	constexpr ink_colors plain_colors =
	{
		.inks = "CMYK",
		.weights =
		{{
			{ 0, 92, 255, 255, 255, 255, 255, 255 },
			{ 0, 27, 255, 255, 255, 255, 255, 255 },
			{ 0, 255, 255, 255, 255, 255, 255, 255 },
			{ 0, 255, 255, 255, 255, 255, 255, 255 },
		}},
		.curves = { 0.556f, 0.355f, 0.543f, 0.158f },
		.colors =
		{{
			255, 255, 255, 125, 125, 124, 0, 0, 0, 252, 255, 215, 131, 131, 102, 8, 5, 0, 252, 253, 143, 133, 132, 65, 13, 7, 0, 255, 255, 14, 124, 124, 17, 18, 8, 1, 80, 146, 0, 79, 92, 0, 31, 12, 0,
			255, 236, 255, 128, 105, 120, 0, 0, 0, 248, 192, 180, 137, 99, 93, 20, 9, 1, 242, 192, 114, 141, 96, 56, 30, 8, 1, 245, 186, 23, 139, 88, 12, 39, 6, 0, 231, 154, 0, 138, 76, 0, 64, 11, 3,
			255, 190, 255, 128, 77, 115, 0, 0, 0, 253, 64, 229, 146, 56, 94, 38, 15, 1, 240, 25, 36, 155, 49, 43, 53, 14, 4, 255, 67, 42, 158, 47, 11, 61, 7, 0, 255, 95, 0, 168, 50, 0, 91, 11, 6,
			255, 132, 255, 131, 48, 121, 5, 0, 0, 250, 51, 220, 147, 28, 89, 29, 6, 0, 255, 15, 104, 165, 24, 46, 49, 7, 0, 255, 20, 24, 170, 21, 11, 68, 5, 0, 255, 44, 0, 173, 25, 0, 91, 7, 4,
			255, 0, 255, 131, 3, 127, 2, 0, 0, 255, 0, 254, 150, 0, 108, 16, 0, 0, 253, 0, 95, 173, 0, 73, 40, 0, 1, 253, 0, 71, 167, 0, 29, 55, 0, 0, 255, 0, 0, 165, 0, 0, 75, 0, 0,
			194, 253, 255, 84, 128, 127, 0, 4, 0, 204, 249, 232, 82, 127, 105, 0, 4, 0, 193, 247, 144, 78, 124, 66, 0, 0, 0, 172, 234, 44, 73, 120, 24, 0, 2, 0, 210, 255, 0, 73, 121, 0, 6, 9, 0,
			191, 182, 246, 85, 80, 120, 0, 0, 2, 127, 147, 145, 77, 87, 88, 2, 13, 0, 123, 130, 110, 84, 100, 68, 0, 0, 0, 95, 113, 55, 74, 85, 6, 0, 0, 0, 72, 108, 0, 64, 74, 0, 39, 21, 5,
			184, 59, 255, 89, 27, 115, 14, 0, 0, 114, 80, 140, 99, 54, 94, 63, 32, 21, 91, 99, 88, 139, 106, 112, 59, 32, 18, 102, 82, 82, 116, 78, 21, 21, 8, 0, 109, 46, 0, 93, 50, 0, 74, 35, 15,
			205, 3, 255, 99, 5, 119, 15, 0, 10, 105, 70, 150, 91, 15, 50, 15, 0, 0, 70, 72, 31, 120, 59, 40, 13, 1, 0, 63, 52, 38, 137, 51, 3, 44, 15, 0, 129, 92, 0, 107, 44, 0, 68, 26, 6,
			225, 0, 255, 110, 0, 127, 11, 0, 23, 159, 0, 185, 120, 0, 102, 0, 0, 0, 149, 0, 136, 182, 0, 159, 20, 0, 0, 148, 0, 3, 118, 0, 0, 4, 0, 0, 143, 0, 0, 94, 4, 0, 38, 6, 0,
			41, 255, 255, 27, 130, 126, 0, 12, 0, 11, 248, 253, 17, 120, 102, 0, 9, 0, 21, 242, 192, 14, 114, 68, 0, 0, 0, 13, 255, 102, 17, 116, 42, 0, 0, 0, 0, 255, 0, 14, 123, 12, 0, 10, 0,
			71, 156, 229, 31, 70, 118, 0, 13, 4, 71, 101, 102, 13, 68, 71, 0, 22, 0, 53, 93, 83, 21, 97, 45, 0, 1, 0, 50, 104, 41, 57, 109, 46, 0, 0, 0, 0, 135, 0, 0, 90, 0, 0, 25, 0,
			105, 2, 241, 43, 9, 123, 25, 18, 32, 51, 53, 60, 25, 16, 99, 25, 16, 34, 134, 97, 121, 114, 104, 164, 40, 59, 12, 121, 93, 50, 123, 118, 92, 8, 38, 0, 0, 15, 0, 12, 60, 0, 18, 47, 0,
			98, 12, 237, 58, 0, 130, 26, 1, 42, 53, 30, 111, 25, 0, 98, 19, 0, 26, 106, 92, 95, 8, 11, 95, 0, 0, 0, 96, 28, 39, 112, 75, 58, 33, 44, 0, 28, 48, 0, 49, 53, 4, 36, 47, 2,
			112, 0, 194, 81, 0, 137, 31, 0, 67, 55, 0, 123, 74, 4, 139, 47, 4, 60, 33, 0, 109, 71, 0, 152, 28, 0, 3, 57, 0, 17, 63, 0, 0, 0, 0, 0, 0, 37, 0, 35, 20, 0, 21, 19, 0,
			0, 255, 255, 2, 125, 122, 0, 19, 2, 0, 147, 153, 0, 97, 82, 0, 18, 2, 0, 135, 108, 0, 87, 56, 0, 10, 2, 0, 97, 143, 0, 82, 57, 0, 12, 2, 0, 155, 188, 0, 92, 61, 0, 19, 0,
			5, 160, 227, 4, 68, 115, 1, 11, 16, 53, 79, 90, 0, 59, 65, 0, 13, 5, 27, 120, 114, 0, 85, 51, 0, 7, 0, 8, 134, 117, 4, 95, 49, 0, 20, 0, 0, 103, 45, 0, 79, 0, 0, 35, 0,
			41, 15, 255, 13, 12, 126, 8, 6, 38, 46, 58, 0, 0, 20, 72, 0, 0, 23, 59, 74, 80, 30, 77, 110, 0, 28, 10, 82, 83, 81, 46, 95, 80, 10, 52, 0, 22, 49, 3, 0, 64, 0, 0, 54, 0,
			31, 0, 209, 25, 0, 134, 15, 1, 65, 8, 15, 101, 0, 0, 95, 0, 0, 47, 16, 34, 79, 0, 19, 84, 0, 0, 30, 48, 37, 45, 35, 54, 52, 11, 44, 17, 15, 36, 0, 15, 53, 5, 11, 59, 4,
			159, 0, 207, 64, 0, 149, 22, 0, 97, 9, 0, 132, 21, 0, 119, 19, 1, 79, 0, 0, 54, 0, 0, 80, 0, 0, 45, 11, 7, 17, 12, 14, 23, 0, 21, 19, 0, 32, 0, 10, 35, 0, 10, 44, 2,
			0, 180, 248, 0, 102, 117, 0, 23, 7, 0, 154, 166, 0, 90, 84, 1, 23, 12, 0, 176, 92, 0, 90, 58, 1, 21, 19, 0, 152, 79, 0, 81, 58, 0, 22, 21, 0, 107, 166, 0, 68, 85, 0, 26, 19,
			0, 115, 112, 0, 59, 95, 0, 12, 31, 0, 87, 132, 0, 61, 81, 2, 26, 37, 0, 117, 91, 0, 74, 69, 5, 40, 50, 0, 120, 54, 0, 75, 55, 1, 44, 41, 0, 69, 73, 0, 62, 49, 0, 46, 28,
			0, 19, 230, 0, 18, 121, 0, 6, 52, 0, 40, 78, 0, 39, 82, 0, 31, 59, 0, 26, 67, 0, 61, 75, 7, 63, 72, 0, 54, 50, 0, 65, 55, 3, 66, 50, 0, 50, 25, 0, 58, 29, 0, 62, 28,
			0, 0, 161, 2, 3, 129, 3, 4, 85, 0, 9, 123, 0, 28, 95, 0, 34, 74, 0, 47, 51, 0, 65, 64, 0, 68, 64, 1, 40, 29, 0, 58, 40, 0, 70, 44, 0, 35, 5, 0, 54, 13, 0, 70, 19,
			0, 0, 184, 9, 0, 149, 7, 2, 117, 0, 0, 110, 0, 11, 101, 2, 21, 91, 0, 0, 38, 0, 25, 54, 0, 40, 65, 0, 13, 11, 0, 36, 25, 0, 55, 37, 0, 26, 0, 0, 47, 2, 0, 68, 9,
		}},
	};

	constexpr std::array<const ink_colors*, 2> color_tables = { &photo_colors, &plain_colors };

	u32 read_be16(const u8* data)
	{
		return data[0] << 8 | data[1];
	}

	s32 read_be32(const u8* data)
	{
		return static_cast<s32>(read_be16(data) << 16 | read_be16(data + 2));
	}
}

bjl_renderer::bjl_renderer(std::unique_ptr<printer_page_output> output)
	: m_output(std::move(output))
{
}

void bjl_renderer::feed(const u8* data, usz size)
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

void bjl_renderer::reset()
{
	end_page();

	m_buffer.clear();
	m_planes.clear();
	m_formats = {};
	m_width = 0;
	m_height = 0;
	m_page_count = 0;
	m_state = job_state::none;
}

usz bjl_renderer::parse(const u8* data, usz size)
{
	constexpr u8 FF = 0x0c;
	constexpr u8 ESC = 0x1b;

	if (data[0] == FF)
	{
		if (m_width)
		{
			begin_page(); // Could be a blank one
			end_page();
		}

		return 1;
	}

	if (data[0] != ESC)
	{
		return 1; // Padding, or text between BJLSTART and BJLEND
	}

	if (size < 2)
	{
		return 0;
	}

	if (data[1] == '@')
	{
		// Sent at the start of the job too
		if (m_state == job_state::printing && m_page_count && !m_in_page)
		{
			m_state = job_state::completed;
		}

		return 2;
	}

	if (data[1] != '(' && data[1] != '[')
	{
		bjl_log.warning("Unknown command ESC 0x%02x", data[1]);
		return 2;
	}

	if (size < 5)
	{
		return 0;
	}

	// The high byte is not valid for ESC [
	const usz length = data[1] == '(' ? data[3] | data[4] << 8 : data[3];

	if (size < 5 + length)
	{
		return 0;
	}

	if (data[1] == '(')
	{
		command(data[2], data + 5, length);
	}

	return 5 + length;
}

void bjl_renderer::command(u8 name, const u8* data, usz size)
{
	if (m_state != job_state::printing)
	{
		m_state = job_state::printing;
		m_page_count = 0;
	}

	switch (name)
	{
	case 'd': // Resolution
	{
		if (size >= 4 && (read_be16(data) != 600 || read_be16(data + 2) != 600))
		{
			bjl_log.error("Unsupported resolution: %dx%d", read_be16(data), read_be16(data + 2));
		}
		break;
	}
	case 't': // Dot formats, 3 bytes for each ink
	{
		m_formats = {};

		for (usz i = 0; i < m_formats.size() && 3 + i * 3 < size; i++)
		{
			const u8 format = data[3 + i * 3];
			m_formats[i] = { .bits = static_cast<u8>(format & 0x0f), .packed = (format & 0x20) != 0 };
		}
		break;
	}
	case 'p': // Page
	{
		set_page(data, size);
		break;
	}
	case 'J': // Lines per block
	{
		if (size >= 1 && data[0] && data[0] % DOTS_PER_PIXEL == 0)
		{
			end_block();
			m_block.clear();
			m_block_lines = data[0];
		}
		else
		{
			bjl_log.error("Unsupported block size: %d", size ? data[0] : 0);
		}
		break;
	}
	case 'L': // Order of the planes
	{
		set_planes({ reinterpret_cast<const char*>(data), size });
		break;
	}
	case 'F': // A plane of the current block
	{
		draw_plane(data, size);
		break;
	}
	case 'e': // Skip blocks
	{
		const u32 count = size >= 2 ? read_be16(data) : 0;

		if (count && m_width)
		{
			begin_page();

			for (u32 i = 0; i < count && m_line < m_height; i++)
			{
				end_block();
			}
		}
		break;
	}
	default:
	{
		bjl_log.trace("ESC ( %c, %d bytes", name, size);
		break;
	}
	}
}

void bjl_renderer::set_page(const u8* data, usz size)
{
	end_page();
	m_width = 0;
	m_height = 0;

	if (size < 0x2e)
	{
		bjl_log.error("Unsupported page setup (%d bytes)", size);
		return;
	}

	// Printed area relative to the paper. Borderless prints are larger than the paper.
	const u32 unit = read_be16(data + 0x0c);
	const s32 left = read_be32(data + 0x0e);
	const s32 top = read_be32(data + 0x12);
	const s32 width = read_be32(data + 0x16);
	const s32 height = read_be32(data + 0x1a);
	const s32 paper_width = read_be32(data + 0x26);
	const s32 paper_height = read_be32(data + 0x2a);

	const auto valid = [](s32 value, s32 min) { return value >= min && value <= static_cast<s32>(MAX_DOTS); };
	constexpr s32 min_margin = -static_cast<s32>(MAX_DOTS);

	if (unit != 600 || !valid(left, min_margin) || !valid(top, min_margin) || !valid(width, 1) || !valid(height, 1) || !valid(paper_width, 0) || !valid(paper_height, 0))
	{
		bjl_log.error("Unsupported page: %dx%d at %d,%d on %dx%d, unit=%d", width, height, left, top, paper_width, paper_height, unit);
		return;
	}

	const auto pixels = [](s32 dots) { return (static_cast<u32>(std::max(dots, 0)) + DOTS_PER_PIXEL - 1) / DOTS_PER_PIXEL; };

	m_width = width;
	m_height = height;
	m_left = pixels(left);
	m_top = pixels(top);
	m_page_width = std::max(m_left + pixels(width), pixels(paper_width - std::min(left, 0)));
	m_page_height = std::max(m_top + pixels(height), pixels(paper_height - std::min(top, 0)));

	bjl_log.notice("Page: %dx%d at %d,%d on %dx%d", width, height, left, top, paper_width, paper_height);
}

void bjl_renderer::set_planes(std::string_view planes)
{
	end_page();
	m_planes = planes;
	m_plane = 0;

	const auto table = std::find_if(color_tables.begin(), color_tables.end(), [&](const ink_colors* colors)
	{
		return std::all_of(planes.begin(), planes.end(), [&](char ink) { return colors->inks.find(ink) != umax; });
	});

	if (table == color_tables.end())
	{
		bjl_log.error("Unsupported inks: %s", m_planes);
		m_colors = 0; // Prints the known ones
	}
	else
	{
		m_colors = table - color_tables.begin();
	}

	for (usz i = 0; i < ink_count; i++)
	{
		for (usz j = 0; j < m_curves[i].size(); j++)
		{
			const f32 amount = std::min(j / 1020.f, 1.f);
			m_curves[i][j] = std::pow(amount, color_tables[m_colors]->curves[i]) * (ink_colors::nodes[i] - 1);
		}
	}
}

// Every line is compressed with PackBits and ends with 0x80
void bjl_renderer::draw_plane(const u8* data, usz size)
{
	if (!m_width || m_planes.empty())
	{
		return;
	}

	begin_page();

	const char name = m_planes[m_plane];
	const usz ink = color_tables[m_colors]->inks.find(name);
	const usz slot = INK_NAMES.find(name);

	if (ink != umax && slot != umax)
	{
		const auto& weights = color_tables[m_colors]->weights[ink];
		const ink_format format = m_formats[slot];
		const usz stride = m_rows[0].size();

		u32 line = 0;
		u32 x = 0;

		const auto draw_dot = [&](u32 level)
		{
			if (level && x < m_width)
			{
				m_block[line / DOTS_PER_PIXEL * stride + x / DOTS_PER_PIXEL * ink_count + ink] += weights[std::min<u32>(level, 7)];
			}

			x++;
		};

		const auto draw_byte = [&](u32 value)
		{
			if (format.packed)
			{
				for (u32 i = 0; i < 5; i++, value /= 3)
				{
					draw_dot(value % 3);
				}
			}
			else if (format.bits)
			{
				for (s32 shift = 8 - format.bits; shift >= 0; shift -= format.bits)
				{
					draw_dot(value >> shift & ((1u << format.bits) - 1));
				}
			}
		};

		for (usz i = 0; i < size && line < m_block_lines;)
		{
			const u8 code = data[i++];

			if (code == 0x80)
			{
				line++;
				x = 0;
			}
			else if (code & 0x80)
			{
				for (u32 j = 0; j < 257u - code && i < size; j++)
				{
					draw_byte(data[i]);
				}

				i++;
			}
			else
			{
				for (u32 j = 0; j <= code && i < size; j++)
				{
					draw_byte(data[i++]);
				}
			}
		}
	}

	if (++m_plane >= m_planes.size())
	{
		end_block();
	}
}

void bjl_renderer::end_block()
{
	m_plane = 0;

	if (!m_in_page)
	{
		return;
	}

	const usz stride = m_rows[0].size();

	for (u32 line = 0; line < m_block_lines && m_line < m_height; line += DOTS_PER_PIXEL, m_line += DOTS_PER_PIXEL)
	{
		push_row(m_block.data() + line / DOTS_PER_PIXEL * stride);
	}

	std::fill(m_block.begin(), m_block.end(), 0);
}

void bjl_renderer::begin_page()
{
	if (m_in_page)
	{
		return;
	}

	const usz stride = usz{(m_width + DOTS_PER_PIXEL - 1) / DOTS_PER_PIXEL} * ink_count;

	m_block.assign(stride * m_block_lines / DOTS_PER_PIXEL, 0);

	for (auto& row : m_rows)
	{
		row.assign(stride, 0);
	}

	m_in_page = true;
	m_plane = 0;
	m_line = 0;
	m_rows_written = 0;
	m_output->begin_page(++m_page_count, m_page_width, m_page_height);

	m_rgb.assign(usz{m_page_width} * 3, 0xff);

	for (u32 i = 0; i < m_top; i++)
	{
		write_row(m_rgb);
	}
}

void bjl_renderer::end_page()
{
	if (!m_in_page)
	{
		return;
	}

	if (m_plane)
	{
		end_block();
	}

	if (m_line)
	{
		// The last row is still waiting for the next one
		const std::vector<u16> blank(m_rows[0].size());
		push_row(blank.data());
	}

	m_rgb.assign(usz{m_page_width} * 3, 0xff);

	while (m_rows_written < m_page_height)
	{
		write_row(m_rgb);
	}

	m_output->end_page();
	m_in_page = false;
}

// Writes the row before this one
void bjl_renderer::push_row(const u16* row)
{
	std::rotate(m_rows.begin(), m_rows.begin() + 1, m_rows.end());
	std::copy_n(row, m_rows[2].size(), m_rows[2].begin());

	if (m_rows_written == m_top && !m_line)
	{
		return; // First one
	}

	const ink_colors& table = *color_tables[m_colors];
	const usz stride = m_rows[0].size();

	// The dots are larger than the pixels
	const auto get_column = [&](usz index) -> u32
	{
		return m_rows[0][index] + m_rows[1][index] * 2 + m_rows[2][index];
	};

	u8* rgb = m_rgb.data() + usz{m_left} * 3;

	for (usz x = 0; x < stride; x += ink_count, rgb += 3)
	{
		std::array<u32, ink_count> node{};
		std::array<f32, ink_count> fraction{};
		u32 total = 0;

		for (usz i = 0; i < ink_count; i++)
		{
			const u32 amount = (x ? get_column(x + i - ink_count) : 0) + get_column(x + i) * 2 + (x + ink_count < stride ? get_column(x + i + ink_count) : 0);
			const f32 position = m_curves[i][std::min<usz>(amount / 16, m_curves[i].size() - 1)];

			node[i] = std::min(static_cast<u32>(position), ink_colors::nodes[i] - 2);
			fraction[i] = position - node[i];
			total += amount;
		}

		if (!total)
		{
			std::fill_n(rgb, 3, u8{0xff});
			continue;
		}

		// Interpolate between the surrounding colors
		std::array<f32, 3> color{};

		for (u32 corner = 0; corner < 1u << ink_count; corner++)
		{
			f32 weight = 1.f;
			usz index = 0;

			for (usz i = 0; i < ink_count; i++)
			{
				const u32 next = corner >> i & 1;
				weight *= next ? fraction[i] : 1.f - fraction[i];
				index = index * ink_colors::nodes[i] + node[i] + next;
			}

			if (weight > 0.f)
			{
				for (usz i = 0; i < 3; i++)
				{
					color[i] += weight * table.colors[index * 3 + i];
				}
			}
		}

		for (usz i = 0; i < 3; i++)
		{
			rgb[i] = static_cast<u8>(std::clamp(color[i] + 0.5f, 0.f, 255.f));
		}
	}

	write_row(m_rgb);
}

void bjl_renderer::write_row(const std::vector<u8>& row)
{
	if (m_rows_written < m_page_height)
	{
		m_output->write_row(row);
		m_rows_written++;
	}
}
