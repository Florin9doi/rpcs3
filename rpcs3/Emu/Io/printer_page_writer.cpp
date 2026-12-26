#include "stdafx.h"
#include "printer_page_writer.h"

#include "Utilities/File.h"
#include "Utilities/date_time.h"

#include "png.h"

LOG_CHANNEL(printer_log, "Printer");

namespace
{
	// Saves the pages as pictures, row by row
	class page_writer final : public printer_page_output
	{
	public:
		explicit page_writer(std::string_view name)
			: m_name(name)
		{
		}

		~page_writer() override
		{
			close_png();
		}

		void begin_page(u32 number, u32 width, u32 height) override
		{
			if (!open_file(number, "png"))
			{
				return;
			}

			m_png = png_create_write_struct(PNG_LIBPNG_VER_STRING, nullptr, nullptr, nullptr);
			m_info = m_png ? png_create_info_struct(m_png) : nullptr;

			if (!m_info)
			{
				printer_log.error("Failed to initialize libpng");
				close_png();
				return;
			}

			png_set_write_fn(m_png, this,
				[](png_structp png, png_bytep data, png_size_t size) { static_cast<page_writer*>(png_get_io_ptr(png))->write(data, size); },
				[](png_structp) {});

			png_set_compression_level(m_png, 3);
			png_set_IHDR(m_png, m_info, width, height, 8, PNG_COLOR_TYPE_RGB, PNG_INTERLACE_NONE, PNG_COMPRESSION_TYPE_DEFAULT, PNG_FILTER_TYPE_DEFAULT);
			png_write_info(m_png, m_info);
		}

		void write_row(const std::vector<u8>& row) override
		{
			if (m_png)
			{
				png_write_row(m_png, row.data());
			}
		}

		void begin_jpeg(u32 number) override
		{
			open_file(number, "jpg");
		}

		void write_jpeg(const u8* data, usz size) override
		{
			write(data, size);
		}

		void end_page() override
		{
			if (m_png)
			{
				png_write_end(m_png, m_info);
				close_png();
			}

			if (m_file)
			{
				m_file.close();
				printer_log.success("Printed '%s'", m_path);
			}
		}

	private:
		bool open_file(u32 number, std::string_view extension)
		{
			const std::string dir = fs::get_config_dir() + "prints/";

			if (!fs::create_path(dir) && fs::g_tls_error != fs::error::exist)
			{
				printer_log.error("Failed to create '%s' (%s)", dir, fs::g_tls_error);
				return false;
			}

			m_path = fmt::format("%s%s_%s_p%d.%s", dir, m_name, date_time::current_time_narrow<'-'>(), number, extension);

			if (!m_file.open(m_path, fs::rewrite))
			{
				printer_log.error("Failed to create '%s' (%s)", m_path, fs::g_tls_error);
				return false;
			}

			return true;
		}

		void write(const u8* data, usz size)
		{
			if (m_file && m_file.write(data, size) != size)
			{
				printer_log.error("Failed to write to '%s' (%s)", m_path, fs::g_tls_error);
				m_file.close(); // Ignore the rest of the page
			}
		}

		void close_png()
		{
			if (m_png)
			{
				png_destroy_write_struct(&m_png, &m_info);
			}

			m_png = nullptr;
			m_info = nullptr;
		}

		const std::string_view m_name;
		std::string m_path;
		fs::file m_file;
		png_structp m_png = nullptr;
		png_infop m_info = nullptr;
	};
}

std::unique_ptr<printer_page_output> make_printer_page_writer(std::string_view name)
{
	return std::make_unique<page_writer>(name);
}
