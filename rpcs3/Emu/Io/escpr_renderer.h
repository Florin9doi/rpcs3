#pragma once

#include "util/types.hpp"

#include <memory>
#include <string>
#include <string_view>
#include <vector>

// Epson ESC/P-R (ESC/P raster) interpreter.
//
// Unlike ESC/P2, which sends the dots of every ink, ESC/P-R sends plain RGB pictures: a job is
// "ESC ( R" ESCPR (enter raster mode), then commands of the form ESC class length32 name[4] parameters:
// setq (quality), setj (page geometry), sttp / dsnd... / endp (one page) and endj.
class escpr_renderer
{
public:
	// Receives the pages while they are being printed, from top to bottom. Nothing but the current row is kept in memory.
	class page_output
	{
	public:
		virtual ~page_output() = default;

		virtual void begin_page(u32 number, u32 width, u32 height) = 0; // The number is 1-based
		virtual void write_row(const std::vector<u8>& row) = 0;         // RGB, 8 bits per channel
		virtual void end_page() = 0;                                    // After all rows

		// Part of a JPEG file, between begin_jpeg and end_page. Sent by some hosts instead of the rows.
		virtual void begin_jpeg(u32 number) = 0;
		virtual void write_jpeg(const u8* data, usz size) = 0;
	};

	explicit escpr_renderer(std::unique_ptr<page_output> output);

	void feed(const u8* data, usz size);

	// Forget everything about the current job, an unfinished page is printed
	void reset();

	// A page is being printed
	bool is_printing() const { return m_in_page; }

private:
	enum class mode
	{
		escp,   // Plain ESC/P commands
		remote, // Two letter commands (REMOTE1)
		raster, // ESC/P-R commands
	};

	// These return the consumed bytes, 0 if there is not enough data yet
	usz parse(const u8* data, usz size);
	usz parse_escp(const u8* data, usz size);
	usz parse_remote(const u8* data, usz size);
	usz parse_raster(const u8* data, usz size);

	void raster_command(std::string_view name, const u8* data, usz size);
	void set_quality(const u8* data, usz size);
	void set_job(const u8* data, usz size);
	void draw_band(const u8* data, usz size);
	void begin_page();
	void end_page();
	void begin_rows();
	void advance_to(u32 y);

	std::unique_ptr<page_output> m_output;
	std::vector<u8> m_buffer;
	mode m_mode = mode::escp;

	std::vector<u8> m_palette;
	bool m_use_palette = false;

	// Page geometry in pixels. The printable area overlaps the edges of the paper for borderless prints.
	s32 m_paper_width = 0;
	s32 m_paper_height = 0;
	s32 m_margin_left = 0;
	s32 m_margin_top = 0;
	s32 m_area_width = 0;
	s32 m_area_height = 0;

	bool m_in_page = false;
	s32 m_origin_x = 0; // Position of the printable area in the picture
	s32 m_origin_y = 0;
	u32 m_page_count = 0;

	enum class page_content
	{
		none, // Nothing received yet
		rows,
		jpeg,
	};

	page_content m_content = page_content::none;
	u32 m_width = 0;
	u32 m_height = 0;
	u32 m_y = 0;            // The row in m_row, the ones above are in the output already
	std::vector<u8> m_row;
};
