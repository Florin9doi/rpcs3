#include "stdafx.h"
#include "PSP.h"
#include <Utilities/Thread.h>
#include <algorithm>
#include <cstring>
#include <thread>

LOG_CHANNEL(psp_log);

usb_device_psp::usb_device_psp(const std::array<u8, 7>& location, const pspcm_descriptors* desc)
	: usb_device_emulated(location)
{
	device = UsbDescriptorNode(USB_DESCRIPTOR_DEVICE,
		UsbDeviceDescriptor {
			.bcdUSB             = 0x0200,
			.bDeviceClass       = 0x00,
			.bDeviceSubClass    = 0x00,
			.bDeviceProtocol    = 0x00,
			.bMaxPacketSize0    = 0x40,
			.idVendor           = 0x054c,
			.idProduct          = 0x01cb,
			.bcdDevice          = 0x0100,
			.iManufacturer      = 0x01,
			.iProduct           = 0x02,
			.iSerialNumber      = 0x00,
			.bNumConfigurations = 0x01});
	auto& config0 = device.add_node(UsbDescriptorNode(USB_DESCRIPTOR_CONFIG,
		UsbDeviceConfiguration {
			.wTotalLength        = 0x0027,
			.bNumInterfaces      = 0x01,
			.bConfigurationValue = 0x01,
			.iConfiguration      = 0x00,
			.bmAttributes        = 0xc0,
			.bMaxPower           = 0x01}));
	config0.add_node(UsbDescriptorNode(USB_DESCRIPTOR_INTERFACE,
		UsbDeviceInterface {
			.bInterfaceNumber   = 0x00,
			.bAlternateSetting  = 0x00,
			.bNumEndpoints      = 0x03,
			.bInterfaceClass    = 0xff,
			.bInterfaceSubClass = 0x01,
			.bInterfaceProtocol = 0xff,
			.iInterface         = 0x03}));
	config0.add_node(UsbDescriptorNode(USB_DESCRIPTOR_ENDPOINT,
		UsbDeviceEndpoint {
			.bEndpointAddress = 0x81,
			.bmAttributes     = 0x02,
			.wMaxPacketSize   = 0x0040,
			.bInterval        = 0x00}));
	config0.add_node(UsbDescriptorNode(USB_DESCRIPTOR_ENDPOINT,
		UsbDeviceEndpoint {
			.bEndpointAddress = 0x02,
			.bmAttributes     = 0x02,
			.wMaxPacketSize   = 0x0040,
			.bInterval        = 0x00}));
	config0.add_node(UsbDescriptorNode(USB_DESCRIPTOR_ENDPOINT,
		UsbDeviceEndpoint {
			.bEndpointAddress = 0x83,
			.bmAttributes     = 0x03,
			.wMaxPacketSize   = 0x0008,
			.bInterval        = 0x08}));

	add_string("Sony");
	add_string("PSP Type D");
	if (desc && !load_descriptors(*desc))
	{
		psp_log.error("usb_device_psp: the descriptors of the PSP are not valid, using the built-in ones");
	}
	psp_log.trace("usb_device_psp::usb_device_psp()");
}

bool usb_device_psp::load_descriptors(const pspcm_descriptors& desc)
{
	const auto& d = desc.device;
	const auto& c = desc.config;
	if (d.size() != 18 || d[0] != 18 || d[1] != USB_DESCRIPTOR_DEVICE || c.size() < 9 || c[0] != 9 || c[1] != USB_DESCRIPTOR_CONFIG)
	{
		return false;
	}

	UsbDescriptorNode new_device(18, USB_DESCRIPTOR_DEVICE, d.data() + 2);
	UsbDescriptorNode new_config(9, USB_DESCRIPTOR_CONFIG, c.data() + 2);

	// The interfaces and endpoints are sub nodes of the configuration, in the order they are listed.
	for (usz pos = 9; pos < c.size();)
	{
		const u8 len = c[pos];
		if (len < 2 || pos + len > c.size())
		{
			return false;
		}
		new_config.add_node(UsbDescriptorNode(len, c[pos + 1], c.data() + pos + 2));
		pos += len;
	}

	new_device.add_node(new_config);
	device = std::move(new_device);
	strings = desc.strings;
	return true;
}

usb_device_psp::~usb_device_psp()
{
	psp_log.trace("usb_device_psp::~usb_device_psp()");
}

void usb_device_psp::control_transfer(u8 bmRequestType, u8 bRequest, u16 wValue, u16 wIndex, u16 wLength, u32 buf_size, u8* buf, UsbTransfer* transfer)
{
	transfer->fake = true;
	transfer->expected_count = buf_size;
	transfer->expected_result = HC_CC_NOERR;
	transfer->expected_time = get_timestamp();

	psp_log.trace("control_transfer: bmRequestType=%x, bRequest=%x, wLength=%x", bmRequestType, bRequest, wLength);

	switch (bmRequestType)
	{
	case LIBUSB_ENDPOINT_OUT | LIBUSB_REQUEST_TYPE_VENDOR | LIBUSB_RECIPIENT_INTERFACE: // 0x41
	case LIBUSB_ENDPOINT_IN | LIBUSB_REQUEST_TYPE_VENDOR | LIBUSB_RECIPIENT_INTERFACE:  // 0xc1
	{
		const bool device_to_host = (bmRequestType & LIBUSB_ENDPOINT_IN) != 0;

		// For a device to host request buf is where the answer goes, there is nothing to send from it.
		add_ctrl(bmRequestType, bRequest, wValue, wIndex, wLength, device_to_host ? nullptr : buf);

		pspcm_data resp{};
		bool answered = false;
		for (u32 retry = 0; retry < PSPCM_CTRL_TIMEOUT_MS; retry++)
		{
			if (m_ctrl_resp.pop(resp))
			{
				answered = true;
				break;
			}
			std::this_thread::sleep_for(1ms);
		}

		if (!answered)
		{
			psp_log.error("   no answer from the PSP, bRequest=%x", bRequest);
			if (device_to_host)
			{
				transfer->expected_count = 0;
			}
			break;
		}

		if (device_to_host)
		{
			// What the PSP sent, which can be less than the host asked for.
			const u32 sent = resp.totalLen > PSPCM_CTRL_HEADER_LEN ? resp.totalLen - PSPCM_CTRL_HEADER_LEN : 0;
			const u32 len = std::min({ sent, static_cast<u32>(resp.ctrl.wLength), PSPCM_MAX_DATA, buf_size });
			if (buf && len)
			{
				std::memcpy(buf, resp.ctrl.data, len);
			}
			transfer->expected_count = len;
		}

		psp_log.trace("    get_response reqType=%x  bRequest=%x, wLength=%x, len=%x", resp.ctrl.bmRequestType, resp.ctrl.bRequest, resp.ctrl.wLength, transfer->expected_count);
		break;
	}
	default:
		usb_device_emulated::control_transfer(bmRequestType, bRequest, wValue, wIndex, wLength, buf_size, buf, transfer);
		break;
	}
}

bool usb_device_psp::open_device()
{
	// Attached (again) to the guest, whatever the previous use left behind is gone
	abort_transfers();
	return usb_device_emulated::open_device();
}

void usb_device_psp::abort_transfers()
{
	std::lock_guard lock(m_in_mutex);
	for (in_endpoint& ep : m_in)
	{
		if (ep.transfer)
		{
			ep.transfer->expected_result = EHCI_CC_HALTED;
			complete_in(ep);
		}
		ep.packets.clear();
	}
}

void usb_device_psp::complete_in(in_endpoint& ep, u64 delay)
{
	ep.transfer->expected_count = ep.received;
	// Last: from here on the usb thread may complete the transfer, and it can be reused
	atomic_storage<u64>::release(ep.transfer->expected_time, get_timestamp() + delay);
	ep.transfer = nullptr;
}

// Moves what the PSP sent into the open transfer. As on the bus, a transfer takes packets until its buffer
// is full or a packet is shorter than wMaxPacketSize.
void usb_device_psp::fill_in(in_endpoint& ep, u32 max_packet)
{
	while (ep.transfer && !ep.packets.empty())
	{
		std::vector<u8>& packet = ep.packets.front();
		const u32 size = ::size32(packet);
		const u32 len = std::min(size, ep.buf_size - ep.received);
		if (len)
		{
			std::memcpy(ep.buf + ep.received, packet.data(), len);
			ep.received += len;
		}

		if (len < size)
		{
			// Doesn't fit, the rest is for the next transfer
			packet.erase(packet.begin(), packet.begin() + len);
		}
		else
		{
			ep.packets.pop_front();
		}

		if (size < max_packet || ep.received == ep.buf_size)
		{
			// The host only looks at an interrupt endpoint every bInterval ms. Without that, the PSP's "closed"
			// interrupt overtakes the bulk data sent just before it, and the guest drops the connection too early.
			complete_in(ep, &ep == &m_in[in_endpoint_index(PSPCM_EP_INTERRUPT_IN)] ? PSPCM_INTERRUPT_INTERVAL_US : 0);
		}
	}
}

u32 usb_device_psp::max_packet_size(u32 endpoint) const
{
	const UsbDeviceEndpoint* desc = find_endpoint(static_cast<u8>(endpoint));
	return desc ? +desc->wMaxPacketSize : PSPCM_MAX_DATA;
}

void usb_device_psp::request_in(u8 endpoint, in_endpoint& ep)
{
	ep.requested_at = now_ms();

	pspcm_data pk{};
	pk.magic = PSPCM_MAGIC;
	pk.totalLen = static_cast<u8>(PSPCM_HEADER_LEN + 1);
	pk.endpoint = endpoint;
	pk.bulk_data[0] = static_cast<u8>(std::min(ep.buf_size - ep.received, PSPCM_MAX_DATA));
	m_out_data.push(pk);
}

void usb_device_psp::interrupt_transfer(u32 buf_size, u8* buf, u32 endpoint, UsbTransfer* transfer)
{
	transfer->fake = true;
	transfer->expected_result = HC_CC_NOERR;
	transfer->expected_count = 0;
	transfer->expected_time = get_timestamp() + 1000;

	psp_log.trace("interrupt_transfer: ep=0x%x, buf_size=0x%x", endpoint, buf_size);
	switch (endpoint)
	{
	case PSPCM_EP_BULK_IN: // 0x81
	case PSPCM_EP_INTERRUPT_IN: // 0x83
	{
		std::lock_guard lock(m_in_mutex);
		in_endpoint& ep = m_in[in_endpoint_index(endpoint)];
		if (ep.transfer)
		{
			psp_log.error("interrupt_transfer: ep=0x%x already has an open transfer, dropping the old one", endpoint);
			ep.transfer->expected_result = EHCI_CC_HALTED;
			complete_in(ep);
		}

		// Open for as long as the PSP has nothing to send (it would NAK), there is no timeout
		transfer->expected_time = umax;
		ep.transfer = transfer;
		ep.buf = buf;
		ep.buf_size = buf ? buf_size : 0;
		ep.received = 0;
		fill_in(ep, max_packet_size(endpoint));
		if (ep.transfer)
		{
			request_in(static_cast<u8>(endpoint), ep);
		}
		break;
	}
	case PSPCM_EP_BULK_OUT: // 0x02
		add_data(endpoint, buf_size, buf);
		transfer->expected_count = buf_size;
		break;
	}
}

bool usb_device_psp::get_output(pspcm_data& pk)
{
	if (m_out_data.pop(pk))
	{
		return true;
	}

	// The PSP answers a request with one sceUsbbdReqSend. A transfer that takes more than that needs another.
	std::lock_guard lock(m_in_mutex);
	for (const u8 endpoint : { PSPCM_EP_BULK_IN, PSPCM_EP_INTERRUPT_IN })
	{
		in_endpoint& ep = m_in[in_endpoint_index(endpoint)];
		if (ep.transfer && now_ms() - ep.requested_at >= (ep.received ? PSPCM_IN_CONTINUE_MS : PSPCM_IN_REQUEST_TIMEOUT_MS))
		{
			request_in(endpoint, ep);
		}
	}
	return m_out_data.pop(pk);
}

bool usb_device_psp::add_from_psp(const pspcm_data& pk)
{
	switch (pk.endpoint)
	{
	case 0:
		m_ctrl_resp.push(pk);
		return true;
	case PSPCM_EP_BULK_IN:
	case PSPCM_EP_INTERRUPT_IN:
	{
		psp_log.trace("        add_from_psp: ep=0x%x, data=%s", pk.endpoint, fmt::buf_to_hexstring(reinterpret_cast<const u8*>(&pk), std::min<u32>(pk.totalLen, sizeof(pk))));

		const u32 len = std::min<u32>(pk.totalLen - PSPCM_HEADER_LEN, PSPCM_MAX_DATA);
		std::lock_guard lock(m_in_mutex);
		in_endpoint& ep = m_in[in_endpoint_index(pk.endpoint)];
		ep.packets.emplace_back(pk.bulk_data, pk.bulk_data + len);
		ep.requested_at = now_ms();
		fill_in(ep, max_packet_size(pk.endpoint));
		return true;
	}
	}
	return false;
}

void usb_device_psp::add_ctrl(u8 bmRequestType, u8 bRequest, u16 wValue, u16 wIndex, u16 wLength, u8* buf)
{
	// Only a host to device request has data. The packet keeps the real wLength.
	const u32 len = buf ? std::min<u32>(wLength, PSPCM_MAX_DATA) : 0;
	if (buf && wLength > PSPCM_MAX_DATA)
	{
		psp_log.error("add_ctrl: wLength=%x, only the first %x bytes are sent", wLength, PSPCM_MAX_DATA);
	}

	pspcm_data pk{};
	pk.magic = PSPCM_MAGIC;
	pk.totalLen = static_cast<u8>(PSPCM_CTRL_HEADER_LEN + len);
	pk.endpoint = 0;

	pk.ctrl.bmRequestType = bmRequestType;
	pk.ctrl.bRequest = bRequest;
	pk.ctrl.wValue = wValue;
	pk.ctrl.wIndex = wIndex;
	pk.ctrl.wLength = wLength;
	if (len)
	{
		std::memcpy(pk.ctrl.data, buf, len);
	}
	m_out_data.push(pk);
}

void usb_device_psp::add_data(u8 endpoint, u32 buf_size, u8* buf)
{
	// A transfer is sent as packets of wMaxPacketSize. One without data is a packet too.
	u32 pos = 0;
	do
	{
		const u32 len = std::min(buf_size - pos, PSPCM_MAX_DATA);

		pspcm_data pk{};
		pk.magic = PSPCM_MAGIC;
		pk.totalLen = static_cast<u8>(PSPCM_HEADER_LEN + len);
		pk.endpoint = endpoint;
		if (buf && len)
		{
			std::memcpy(pk.bulk_data, buf + pos, len);
		}
		m_out_data.push(pk);

		pos += len;
	}
	while (pos < buf_size);
}
