#pragma once

#include "Emu/Io/printer_page_writer.h"

#include <array>
#include <memory>
#include <string>
#include <vector>

// Canon BJ raster (BJL) interpreter.
//
// The hosts send the finished dots of every ink, which are turned back into colors here: a job consists of
// commands of the form ESC ( command length16 parameters, and a form feed after each page.
// The pages are written while they are received, only a block of lines is kept in memory.
class bjl_renderer
{
public:
	enum class job_state
	{
		none,
		printing,
		completed, // Until the next job
	};

	static constexpr usz ink_count = 4;
	using ink_curve = std::array<f32, 1024>;

	explicit bjl_renderer(std::unique_ptr<printer_page_output> output);

	void feed(const u8* data, usz size);

	// Forget everything about the current job, an unfinished page is completed with blank lines
	void reset();

	job_state state() const { return m_state; }

private:
	struct ink_format
	{
		u8 bits = 0;         // Per dot, 0 if unused
		bool packed = false; // 5 dots with 3 levels per byte
	};

	// Returns the consumed bytes, 0 if there is not enough data yet
	usz parse(const u8* data, usz size);

	void command(u8 name, const u8* data, usz size);
	void set_page(const u8* data, usz size);
	void set_planes(std::string_view planes);
	void draw_plane(const u8* data, usz size);
	void end_block();
	void begin_page();
	void end_page();
	void push_row(const u16* row);
	void write_row(const std::vector<u8>& row);

	std::unique_ptr<printer_page_output> m_output;
	std::vector<u8> m_buffer;
	job_state m_state = job_state::none;

	std::array<ink_format, 7> m_formats{}; // CMYKcmk
	std::string m_planes;                  // Ink of every plane of a block
	usz m_plane = 0;
	u32 m_block_lines = 16;
	usz m_colors = 0;                      // Index of the color table
	std::array<ink_curve, ink_count> m_curves{};

	// In dots
	u32 m_width = 0;
	u32 m_height = 0;

	// In pixels
	u32 m_left = 0;
	u32 m_top = 0;
	u32 m_page_width = 0;
	u32 m_page_height = 0;

	bool m_in_page = false;
	u32 m_page_count = 0;
	u32 m_line = 0;          // Received lines of dots
	u32 m_rows_written = 0;

	std::vector<u16> m_block;                // Amount of every ink for the pixels of the current block
	std::array<std::vector<u16>, 3> m_rows;  // The last rows, the ink spreads to the adjacent ones
	std::vector<u8> m_rgb;
};
