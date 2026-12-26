#include "stdafx.h"
#include "EpsonPrinter.h"
#include "Emu/Cell/lv2/sys_usbd.h"
#include "Utilities/File.h"
#include "Utilities/date_time.h"

#include "png.h"

LOG_CHANNEL(printer_log, "Printer");

struct usb_device_epson_printer::model
{
	struct ink
	{
		u8 cartridge;
		u8 color;
	};

	u16 product_id;
	std::string_view name;      // As in the list of the PS3 (vsh/etc/print/epson.pmd)
	std::string_view file_name; // Prefix of the saved pages
	std::string_view media;     // S size { T type qualities / } /, qualities: 1 draft, 2 normal, 4 high, 0x80 photo paper
	std::array<ink, 6> inks;

	// IEEE 1284 device ID. The PS3 looks for ESCPR in the command sets and for the model in its list.
	std::string device_id() const
	{
		return fmt::format("MFG:EPSON;CMD:ESCPL2,BDC,D4,D4PX,ESCPR1;MDL:%s;CLS:PRINTER;DES:EPSON %s;", name, name);
	}
};

namespace
{
	constexpr usb_device_epson_printer::model picturemate_2005 =
	{
		.product_id = 0x0005,
		.name = "PictureMate 2005",
		.file_name = "PictureMate",
		.media = "S\x0aT\x0b\x82//"sv, // 4x6", premium glossy
		.inks = {{ {0x01, 0x00}, {0x03, 0x01}, {0x04, 0x02}, {0x05, 0x03}, {0x0c, 0x09}, {0x0d, 0x0a} }}, // K, C, M, Y, red, blue
	};

	constexpr usb_device_epson_printer::model stylus_photo_rx580 =
	{
		.product_id = 0x0827,
		.name = "Stylus Photo RX580",
		.file_name = "StylusPhotoRX580",
		.media =
			"S\x1c" "T\x0b\x87/T\x26\x86//" // 5x7"
			"S\x00" "T\x00\x06/T\x0b\x87/T\x05\x86/T\x26\x86/T\x5b\x04/T\x2b\x87//" // A4
			"S\x01" "T\x00\x06/T\x0b\x87/T\x05\x86/T\x26\x86/T\x2b\x87//" // Letter
			"S\x0a" "T\x0b\x87/T\x26\x86/T\x2b\x87//" // 4x6"
			"S\x0c" "T\x26\x86/T\x0b\x87//" // 8x10"
			"S\x2b" "T\x0b\x87//"sv, // 16:9
		.inks = {{ {0x01, 0x00}, {0x03, 0x01}, {0x04, 0x02}, {0x05, 0x03}, {0x06, 0x04}, {0x07, 0x05} }}, // K, C, M, Y, light C, light M
	};

	constexpr u8 ENDPOINT_OUT = 0x01;
	constexpr u8 ENDPOINT_IN  = 0x82;

	// USB printer class requests
	enum : u8
	{
		REQUEST_GET_DEVICE_ID   = 0x00,
		REQUEST_GET_PORT_STATUS = 0x01,
		REQUEST_SOFT_RESET      = 0x02,
	};

	// Enters the packet mode, followed by 10 more bytes. It is a valid packet itself.
	constexpr std::string_view enter_packet_mode = "\0\0\0\x1b\x01@EJL 1284.4\n"sv;
	constexpr std::string_view exit_packet_mode_tail = "@EJL     \n"sv;
	constexpr usz enter_packet_mode_size = 27;

	// Init transaction, without the revision
	constexpr std::string_view init_packet = "\0\0\0\x08\x01\0\0"sv;
	constexpr usz init_packet_size = 8;

	constexpr usz packet_header_size = 6;

	// IEEE 1284.4 transactions
	enum : u8
	{
		D4_INIT             = 0x00,
		D4_OPEN_CHANNEL     = 0x01,
		D4_CLOSE_CHANNEL    = 0x02,
		D4_CREDIT           = 0x03,
		D4_CREDIT_REQUEST   = 0x04,
		D4_EXIT             = 0x08,
		D4_GET_SOCKET_ID    = 0x09,
		D4_GET_SERVICE_NAME = 0x0a,
		D4_ENTER            = 0x45, // The E of @EJL
		D4_ERROR            = 0x7f,
		D4_REPLY            = 0x80,
	};

	enum : u8
	{
		SOCKET_TRANSACTION = 0x00,
		SOCKET_CONTROL     = 0x02,
		SOCKET_DATA        = 0x40,
	};

	constexpr std::pair<std::string_view, u8> services[] =
	{
		{ "EPSON-CTRL", SOCKET_CONTROL },
		{ "EPSON-DATA", SOCKET_DATA },
	};

	u16 read_be16(const u8* p)
	{
		return static_cast<u16>(p[0] << 8 | p[1]);
	}

	std::string_view as_string(const u8* data, usz size)
	{
		return {reinterpret_cast<const char*>(data), size};
	}

	// Saves the pages as pictures, row by row
	class page_writer final : public escpr_renderer::page_output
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

usb_device_epson_printer::usb_device_epson_printer(const model& model, const std::array<u8, 7>& location)
	: usb_device_emulated(location)
	, m_model(model)
	, m_renderer(std::make_unique<page_writer>(model.file_name))
{
	device = UsbDescriptorNode(USB_DESCRIPTOR_DEVICE,
		UsbDeviceDescriptor {
			.bcdUSB             = 0x0110,
			.bDeviceClass       = 0x00,
			.bDeviceSubClass    = 0x00,
			.bDeviceProtocol    = 0x00,
			.bMaxPacketSize0    = 0x40,
			.idVendor           = 0x04b8,
			.idProduct          = model.product_id,
			.bcdDevice          = 0x0100,
			.iManufacturer      = 0x01,
			.iProduct           = 0x02,
			.iSerialNumber      = 0x03,
			.bNumConfigurations = 0x01});

	auto& config0 = device.add_node(UsbDescriptorNode(USB_DESCRIPTOR_CONFIG,
		UsbDeviceConfiguration {
			.wTotalLength        = 0x0020,
			.bNumInterfaces      = 0x01,
			.bConfigurationValue = 0x01,
			.iConfiguration      = 0x00,
			.bmAttributes        = 0xc0,
			.bMaxPower           = 0x01}));

	config0.add_node(UsbDescriptorNode(USB_DESCRIPTOR_INTERFACE,
		UsbDeviceInterface {
			.bInterfaceNumber   = 0x00,
			.bAlternateSetting  = 0x00,
			.bNumEndpoints      = 0x02,
			.bInterfaceClass    = 0x07, // Printer
			.bInterfaceSubClass = 0x01,
			.bInterfaceProtocol = 0x02, // Bidirectional
			.iInterface         = 0x00}));

	for (const u8 endpoint : { ENDPOINT_OUT, ENDPOINT_IN })
	{
		config0.add_node(UsbDescriptorNode(USB_DESCRIPTOR_ENDPOINT,
			UsbDeviceEndpoint {
				.bEndpointAddress = endpoint,
				.bmAttributes     = 0x02,
				.wMaxPacketSize   = 0x0040,
				.bInterval        = 0x00}));
	}

	add_string("EPSON");
	add_string("USB Printer");
	add_string(std::string(model.name));
}

usb_device_epson_printer::~usb_device_epson_printer()
{
	reset(); // Completes the file of an unfinished page
}

std::shared_ptr<usb_device> usb_device_epson_printer::make_picturemate(u32, const std::array<u8, 7>& location)
{
	return std::make_shared<usb_device_epson_printer>(picturemate_2005, location);
}

std::shared_ptr<usb_device> usb_device_epson_printer::make_rx580(u32, const std::array<u8, 7>& location)
{
	return std::make_shared<usb_device_epson_printer>(stylus_photo_rx580, location);
}

u16 usb_device_epson_printer::get_num_emu_devices()
{
	return 1;
}

bool usb_device_epson_printer::open_device()
{
	std::lock_guard lock(m_mutex);
	reset();
	return true;
}

void usb_device_epson_printer::reset()
{
	m_renderer.reset();
	m_packet_mode = false;
	m_received.clear();
	m_to_host.clear();
	m_control_replies.clear();
	m_control_credit = 0;
}

void usb_device_epson_printer::control_transfer(u8 bmRequestType, u8 bRequest, u16 wValue, u16 wIndex, u16 wLength, u32 buf_size, u8* buf, UsbTransfer* transfer)
{
	constexpr u8 class_in  = 0U | LIBUSB_ENDPOINT_IN | LIBUSB_REQUEST_TYPE_CLASS | LIBUSB_RECIPIENT_INTERFACE;
	constexpr u8 class_out = 0U | LIBUSB_ENDPOINT_OUT | LIBUSB_REQUEST_TYPE_CLASS | LIBUSB_RECIPIENT_INTERFACE;

	if (bmRequestType != class_in && bmRequestType != class_out)
	{
		if (bRequest == LIBUSB_REQUEST_SET_INTERFACE)
		{
			// First request of the driver after attaching
			std::lock_guard lock(m_mutex);
			reset();
		}

		usb_device_emulated::control_transfer(bmRequestType, bRequest, wValue, wIndex, wLength, buf_size, buf, transfer);
		return;
	}

	transfer->fake = true;
	transfer->expected_count = 0;
	transfer->expected_result = HC_CC_NOERR;
	transfer->expected_time = get_timestamp() + 1000;

	switch (bRequest)
	{
	case REQUEST_GET_DEVICE_ID:
	{
		// Starts with its size (big endian)
		const std::string device_id = m_model.device_id();
		const u16 size = static_cast<u16>(device_id.size() + 2);
		std::vector<u8> reply = { static_cast<u8>(size >> 8), static_cast<u8>(size) };
		reply.insert(reply.end(), device_id.begin(), device_id.end());

		if (buf)
		{
			transfer->expected_count = std::min(buf_size, ::size32(reply));
			std::memcpy(buf, reply.data(), transfer->expected_count);
		}
		break;
	}
	case REQUEST_GET_PORT_STATUS:
	{
		if (buf && buf_size)
		{
			buf[0] = 0x18; // Selected, no error, paper loaded
			transfer->expected_count = 1;
		}
		break;
	}
	case REQUEST_SOFT_RESET:
	{
		std::lock_guard lock(m_mutex);
		reset();
		break;
	}
	default:
	{
		printer_log.error("Unhandled class request 0x%02x", bRequest);
		break;
	}
	}
}

void usb_device_epson_printer::interrupt_transfer(u32 buf_size, u8* buf, u32 endpoint, UsbTransfer* transfer)
{
	transfer->fake = true;
	transfer->expected_result = HC_CC_NOERR;
	transfer->expected_count = 0;
	transfer->expected_time = get_timestamp() + 1000;

	std::lock_guard lock(m_mutex);

	if (endpoint == ENDPOINT_OUT)
	{
		receive(buf, buf_size);
		transfer->expected_count = buf_size;
		return;
	}

	// Reads without data have to end too: the PS3 gives up on them after a second but doesn't cancel them,
	// so they would swallow the next reply. It also reads until there is nothing left after opening a channel.
	if (m_to_host.empty())
	{
		return;
	}

	std::vector<u8>& data = m_to_host.front();
	const u32 count = std::min(buf_size, ::size32(data));
	std::memcpy(buf, data.data(), count);
	transfer->expected_count = count;

	if (count == data.size())
	{
		m_to_host.pop_front();
	}
	else
	{
		data.erase(data.begin(), data.begin() + count);
	}
}

void usb_device_epson_printer::receive(const u8* data, usz size)
{
	m_received.insert(m_received.end(), data, data + size);

	while (!m_received.empty())
	{
		const usz used = m_packet_mode ? parse_packet() : parse_plain();

		if (!used)
		{
			break;
		}

		m_received.erase(m_received.begin(), m_received.begin() + used);
	}
}

// Outside of the packet mode, returns the consumed bytes
usz usb_device_epson_printer::parse_plain()
{
	const std::string_view data = as_string(m_received.data(), m_received.size());

	if (const usz size = std::min(data.size(), enter_packet_mode.size()); data.substr(0, size) == enter_packet_mode.substr(0, size))
	{
		if (data.size() < enter_packet_mode_size)
		{
			return 0;
		}

		if (data.substr(enter_packet_mode.size(), exit_packet_mode_tail.size()) != exit_packet_mode_tail)
		{
			printer_log.notice("Entering packet mode");
			m_packet_mode = true;
			m_to_host.clear();
			send_packet(SOCKET_TRANSACTION, 1, { D4_ENTER | D4_REPLY, 0 });
		}

		return enter_packet_mode_size;
	}

	// A host which believes to be in packet mode already
	if (const usz size = std::min(data.size(), init_packet.size()); data.substr(0, size) == init_packet.substr(0, size))
	{
		if (data.size() < init_packet_size)
		{
			return 0;
		}

		m_packet_mode = true;
		return parse_packet();
	}

	m_renderer.feed(m_received.data(), m_received.size());
	return m_received.size();
}

usz usb_device_epson_printer::parse_packet()
{
	// Primary and secondary socket, size (big endian), credit, control
	if (m_received.size() < packet_header_size)
	{
		return 0;
	}

	const u8 socket = m_received[0];
	const usz size = read_be16(&m_received[2]);

	if (size < packet_header_size)
	{
		// Not a packet
		printer_log.error("Invalid packet (size=%d), leaving packet mode", size);
		m_packet_mode = false;
		return packet_header_size;
	}

	if (m_received.size() < size)
	{
		return 0;
	}

	const u8* payload = m_received.data() + packet_header_size;
	const usz payload_size = size - packet_header_size;

	switch (socket)
	{
	case SOCKET_TRANSACTION:
		if (payload_size)
		{
			transaction(payload, payload_size);
		}
		break;
	case SOCKET_CONTROL:
		m_control_credit += m_received[4];
		control_command(payload, payload_size);
		break;
	case SOCKET_DATA:
		m_renderer.feed(payload, payload_size);
		break;
	default:
		printer_log.error("Packet for unknown socket 0x%02x", socket);
		break;
	}

	return size;
}

void usb_device_epson_printer::send_packet(u8 socket, u8 credit, const std::vector<u8>& payload)
{
	const usz size = packet_header_size + payload.size();
	std::vector<u8> packet = { socket, socket, static_cast<u8>(size >> 8), static_cast<u8>(size), credit, 0 };
	packet.insert(packet.end(), payload.begin(), payload.end());

	printer_log.trace("Sending packet: %s", fmt::buf_to_hexstring(packet.data(), packet.size()));
	m_to_host.push_back(std::move(packet));
}

void usb_device_epson_printer::transaction(const u8* data, usz size)
{
	const u8 command = data[0];

	printer_log.trace("Transaction: %s", fmt::buf_to_hexstring(data, size));

	// Command, result, parameters
	std::vector<u8> reply = { static_cast<u8>(command | D4_REPLY), 0 };

	switch (command)
	{
	case D4_INIT:
	{
		m_control_replies.clear();
		m_control_credit = 0;
		reply.push_back(size > 1 ? data[1] : 0x10); // Revision
		break;
	}
	case D4_OPEN_CHANNEL:
	{
		if (size < 9)
			return;

		// Sockets, packet sizes in both directions, maximum credit: accept everything
		reply.insert(reply.end(), data + 1, data + 9);
		break;
	}
	case D4_CLOSE_CHANNEL:
	{
		if (size < 3)
			return;

		if (data[1] == SOCKET_CONTROL)
		{
			m_control_replies.clear();
			m_control_credit = 0;
		}
		else if (data[1] == SOCKET_DATA)
		{
			m_renderer.reset();
		}

		reply.insert(reply.end(), data + 1, data + 3);
		break;
	}
	case D4_CREDIT:
	{
		if (size < 5)
			return;

		if (data[1] == SOCKET_CONTROL)
		{
			m_control_credit += read_be16(data + 3);
		}

		reply.insert(reply.end(), data + 1, data + 3);
		break;
	}
	case D4_CREDIT_REQUEST:
	{
		if (size < 5)
			return;

		const u16 requested = read_be16(data + 3);
		const u16 granted = requested ? requested : 0x80;

		reply.insert(reply.end(), data + 1, data + 3);
		reply.push_back(static_cast<u8>(granted >> 8));
		reply.push_back(static_cast<u8>(granted));
		break;
	}
	case D4_GET_SOCKET_ID:
	{
		const std::string_view name = as_string(data + 1, size - 1);
		const auto found = std::find_if(std::begin(services), std::end(services), [&](const auto& service) { return service.first == name; });

		if (found == std::end(services))
		{
			printer_log.warning("Unknown service '%s'", name);
			reply[1] = 0x0a; // Service not supported
			reply.push_back(0);
		}
		else
		{
			reply.push_back(found->second);
		}

		reply.insert(reply.end(), name.begin(), name.end());
		break;
	}
	case D4_GET_SERVICE_NAME:
	{
		if (size < 2)
			return;

		const auto found = std::find_if(std::begin(services), std::end(services), [&](const auto& service) { return service.second == data[1]; });
		reply.push_back(data[1]);

		if (found == std::end(services))
		{
			reply[1] = 0x0a;
		}
		else
		{
			reply.insert(reply.end(), found->first.begin(), found->first.end());
		}
		break;
	}
	case D4_EXIT:
	case D4_ENTER:
	{
		break;
	}
	case D4_ERROR:
	{
		printer_log.error("Error reported by the host: %s", fmt::buf_to_hexstring(data, size));
		return;
	}
	default:
	{
		printer_log.error("Unknown transaction 0x%02x", command);
		reply[1] = 0x01;
		break;
	}
	}

	send_packet(SOCKET_TRANSACTION, 1, reply);

	if (command == D4_CREDIT)
	{
		// The reply to the credit has to be first
		send_control_replies();
	}
	else if (command == D4_EXIT)
	{
		m_packet_mode = false;
	}
}

// Commands are two letters, the size of the parameters (little endian) and the parameters
void usb_device_epson_printer::control_command(const u8* data, usz size)
{
	if (size < 4)
	{
		return;
	}

	const std::string name(as_string(data, 2));
	const u8 parameter = size > 4 ? data[4] : 0;

	printer_log.trace("Command '%s': %s", name, fmt::buf_to_hexstring(data + 2, size - 2));

	if (name == "st") // Status
	{
		m_control_replies.push_back(get_status());
	}
	else if (name == "di") // Device ID
	{
		m_control_replies.push_back(fmt::format("@EJL ID\r\n%s\r\n", m_model.device_id()));
	}
	else if (name == "pm" && parameter == 1) // Supported media
	{
		m_control_replies.push_back(fmt::format("@BDC PM\r\n%s\r\n", m_model.media));
	}
	else if (name == "rj" || name == "ch" || name == "ei" || name == "nc" || name == "pe" || name == "pj" || name == "xi")
	{
		// Reset the job, clean the head, end of the initialization, nozzle check, paper feed, paper eject, cancel...
		if (name == "rj")
		{
			m_renderer.reset();
		}

		m_control_replies.push_back(name + ":OK;\f");
	}
	else
	{
		printer_log.warning("Unsupported command '%s': %s", name, fmt::buf_to_hexstring(data + 2, size - 2));
		m_control_replies.push_back(name + ":NA;\f");
	}

	send_control_replies();
}

void usb_device_epson_printer::send_control_replies()
{
	while (m_control_credit && !m_control_replies.empty())
	{
		const std::string& reply = m_control_replies.front();
		send_packet(SOCKET_CONTROL, 0, std::vector<u8>(reply.begin(), reply.end()));
		m_control_replies.pop_front();
		m_control_credit--;
	}
}

std::string usb_device_epson_printer::get_status() const
{
	const u8 state = m_renderer.is_printing() ? 0x02 : 0x04; // Busy, idle

	// Fields: type, size, data
	std::vector<u8> fields = { 0x01, 0x01, state };

	// Ink: size of the entries, { cartridge, color, level in % }
	fields.insert(fields.end(), { 0x0f, static_cast<u8>(1 + m_model.inks.size() * 3), 0x03 });

	for (const model::ink& ink : m_model.inks)
	{
		fields.insert(fields.end(), { ink.cartridge, ink.color, 0x64 });
	}

	std::string status = "@BDC ST2\r\n";
	status.push_back(static_cast<char>(fields.size()));
	status.push_back(0);
	status.append(fields.begin(), fields.end());
	return status;
}
