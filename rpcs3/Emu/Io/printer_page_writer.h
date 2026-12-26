#pragma once

#include "util/types.hpp"

#include <memory>
#include <string_view>
#include <vector>

// Receives the pages of an emulated printer while they are being printed, from top to bottom.
// Nothing but the current rows has to be kept in memory.
class printer_page_output
{
public:
	virtual ~printer_page_output() = default;

	virtual void begin_page(u32 number, u32 width, u32 height) = 0; // The number is 1-based
	virtual void write_row(const std::vector<u8>& row) = 0;         // RGB, 8 bits per channel
	virtual void end_page() = 0;                                    // After all rows

	// Part of a JPEG file, between begin_jpeg and end_page. Sent by some hosts instead of the rows.
	virtual void begin_jpeg(u32 number) = 0;
	virtual void write_jpeg(const u8* data, usz size) = 0;
};

// Saves the pages as pictures in the "prints" folder. The name is the prefix of the files and has to outlive the writer.
std::unique_ptr<printer_page_output> make_printer_page_writer(std::string_view name);
