#include "stdafx.h"
#include "CanonPrinter.h"
#include "Emu/Cell/lv2/sys_usbd.h"

LOG_CHANNEL(printer_log, "Printer");

struct usb_device_canon_printer::model
{
	u16 product_id;
	std::string_view name;
	std::string_view file_name; // Prefix of the saved pages

	// IEEE 1284 device ID
	std::string device_id() const
	{
		return fmt::format("MFG:Canon;CMD:BJL,BJRaster3,BSCCe;SOJ:TXT01;MDL:%s;CLS:PRINTER;DES:Canon %s;", name, name);
	}
};

namespace
{
	constexpr usb_device_canon_printer::model pixma_mp610 =
	{
		.product_id = 0x1725,
		.name = "MP610 series",
		.file_name = "PixmaMP610",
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

	// Vendor request, sent by the PS3 after every job, completed or not
	constexpr u8 REQUEST_VENDOR_RESET = 0x71;
}

usb_device_canon_printer::usb_device_canon_printer(const model& model, const std::array<u8, 7>& location)
	: usb_device_emulated(location)
	, m_model(model)
	, m_renderer(make_printer_page_writer(model.file_name))
{
	device = UsbDescriptorNode(USB_DESCRIPTOR_DEVICE,
		UsbDeviceDescriptor {
			.bcdUSB             = 0x0200,
			.bDeviceClass       = 0x00,
			.bDeviceSubClass    = 0x00,
			.bDeviceProtocol    = 0x00,
			.bMaxPacketSize0    = 0x40,
			.idVendor           = 0x04a9,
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

	add_string("Canon");
	add_string(std::string(model.name));
	add_string("000001");
}

usb_device_canon_printer::~usb_device_canon_printer()
{
	m_renderer.reset(); // Completes the file of an unfinished page
}

std::shared_ptr<usb_device> usb_device_canon_printer::make_mp610(u32, const std::array<u8, 7>& location)
{
	return std::make_shared<usb_device_canon_printer>(pixma_mp610, location);
}

u16 usb_device_canon_printer::get_num_emu_devices()
{
	return 1;
}

bool usb_device_canon_printer::open_device()
{
	std::lock_guard lock(m_mutex);
	m_renderer.reset();
	return true;
}

void usb_device_canon_printer::control_transfer(u8 bmRequestType, u8 bRequest, u16 wValue, u16 wIndex, u16 wLength, u32 buf_size, u8* buf, UsbTransfer* transfer)
{
	constexpr u8 type_mask = LIBUSB_REQUEST_TYPE_CLASS | LIBUSB_REQUEST_TYPE_VENDOR;

	if (!(bmRequestType & type_mask))
	{
		if (bRequest == LIBUSB_REQUEST_SET_INTERFACE)
		{
			// First request of the driver after attaching
			std::lock_guard lock(m_mutex);
			m_renderer.reset();
		}

		usb_device_emulated::control_transfer(bmRequestType, bRequest, wValue, wIndex, wLength, buf_size, buf, transfer);
		return;
	}

	transfer->fake = true;
	transfer->expected_count = 0;
	transfer->expected_result = HC_CC_NOERR;
	transfer->expected_time = get_timestamp() + 1000;

	if ((bmRequestType & type_mask) == LIBUSB_REQUEST_TYPE_VENDOR)
	{
		if (bRequest == REQUEST_VENDOR_RESET)
		{
			std::lock_guard lock(m_mutex);
			m_renderer.reset();
		}
		else
		{
			printer_log.error("Unhandled vendor request 0x%02x", bRequest);
		}

		return;
	}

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
		m_renderer.reset();
		break;
	}
	default:
	{
		printer_log.error("Unhandled class request 0x%02x", bRequest);
		break;
	}
	}
}

void usb_device_canon_printer::interrupt_transfer(u32 buf_size, u8* buf, u32 endpoint, UsbTransfer* transfer)
{
	transfer->fake = true;
	transfer->expected_result = HC_CC_NOERR;
	transfer->expected_count = 0;
	transfer->expected_time = get_timestamp() + 1000;

	std::lock_guard lock(m_mutex);

	if (endpoint == ENDPOINT_OUT)
	{
		m_renderer.feed(buf, buf_size);
		transfer->expected_count = buf_size;
		return;
	}

	// Starts with its size (big endian)
	const std::string status = get_status();
	const u16 size = static_cast<u16>(status.size() + 2);
	std::vector<u8> reply = { static_cast<u8>(size >> 8), static_cast<u8>(size) };
	reply.insert(reply.end(), status.begin(), status.end());

	transfer->expected_count = std::min(buf_size, ::size32(reply));
	std::memcpy(buf, reply.data(), transfer->expected_count);
	printer_log.trace("Status: %s", status);
}

std::string usb_device_canon_printer::get_status() const
{
	std::string_view job = "NO";

	switch (m_renderer.state())
	{
	case bjl_renderer::job_state::none: break;
	case bjl_renderer::job_state::printing: job = "PR"; break;
	case bjl_renderer::job_state::completed: job = "EC"; break;
	}

	// Job, busy, warning and operator call status. NO stands for no error, 4,00 for online.
	return fmt::format("DJS:%s;DBS:NO;DWS:NO;DOC:4,00,NO;", job);
}
