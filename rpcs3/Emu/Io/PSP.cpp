#include "stdafx.h"
#include "PSP.h"
#include "Emu/Cell/lv2/sys_usbd.h"

#include <algorithm>
#include <cstring>

LOG_CHANNEL(psp_log);

namespace
{
	// After a control request the PSP's driver needs a moment: it drops data for a port it hasn't bound yet.
	constexpr u64 OUT_HOLD_AFTER_CONTROL_US = 8000;
	// The host only looks at an interrupt endpoint every bInterval ms. Without that, the PSP's "closed" interrupt
	// overtakes the bulk data sent just before it, and the guest drops the connection too early.
	constexpr u64 INTERRUPT_HOLD_US = 8000;

	u16 get_u16(const std::vector<u8>& in, usz pos)
	{
		return static_cast<u16>(in[pos] | (in[pos + 1] << 8));
	}

	u32 get_u32(const std::vector<u8>& in, usz pos)
	{
		return get_u16(in, pos) | (static_cast<u32>(get_u16(in, pos + 2)) << 16);
	}

	void put_u16(std::vector<u8>& out, u16 value)
	{
		out.push_back(static_cast<u8>(value));
		out.push_back(static_cast<u8>(value >> 8));
	}

	void put_u32(std::vector<u8>& out, u32 value)
	{
		put_u16(out, static_cast<u16>(value));
		put_u16(out, static_cast<u16>(value >> 16));
	}
}

bool pspcm_descriptors::parse(const std::vector<u8>& payload)
{
	usz pos = 4; // version and flags

	const auto read_block = [&](std::vector<u8>& out) -> bool
	{
		if (pos + 2 > payload.size())
		{
			return false;
		}
		const usz len = get_u16(payload, pos);
		pos += 2;
		if (pos + len > payload.size())
		{
			return false;
		}
		out.assign(payload.begin() + pos, payload.begin() + pos + len);
		pos += len;
		return true;
	};

	if (!read_block(device) || !read_block(config) || pos >= payload.size())
	{
		return false;
	}

	strings.clear();
	for (u32 count = payload[pos++]; count; count--)
	{
		if (pos >= payload.size())
		{
			return false;
		}
		const usz len = payload[pos++];
		if (pos + len > payload.size())
		{
			return false;
		}
		strings.emplace_back(payload.begin() + pos, payload.begin() + pos + len);
		pos += len;
	}

	if (device.size() != 18 || device[0] != 18 || device[1] != USB_DESCRIPTOR_DEVICE ||
		config.size() < 9 || config[0] != 9 || config[1] != USB_DESCRIPTOR_CONFIG)
	{
		return false;
	}

	for (usz i = 9; i < config.size(); i += config[i])
	{
		if (config[i] < 2 || i + config[i] > config.size())
		{
			return false;
		}
	}
	return true;
}

usb_device_psp::usb_device_psp(const std::array<u8, 7>& location, const pspcm_descriptors& desc)
	: usb_device_emulated(location)
{
	device = UsbDescriptorNode(desc.device[0], desc.device[1], desc.device.data() + 2);

	// The interfaces and endpoints are sub nodes of the configuration, in the order they are listed.
	UsbDescriptorNode& config = device.add_node(UsbDescriptorNode(desc.config[0], desc.config[1], desc.config.data() + 2));
	for (usz pos = 9; pos < desc.config.size(); pos += desc.config[pos])
	{
		config.add_node(UsbDescriptorNode(desc.config[pos], desc.config[pos + 1], desc.config.data() + pos + 2));
	}

	for (const std::string& str : desc.strings)
	{
		add_string(str);
	}
}

usb_device_psp::~usb_device_psp()
{
}

void usb_device_psp::send(pspcm_type type, u8 endpoint, std::vector<u8> payload)
{
	m_output.push_back({ type, endpoint, m_session, std::move(payload) });
}

// Before time, the transfer isn't reported to the guest.
void usb_device_psp::complete(open_transfer& xfer, u32 count, u64 time)
{
	xfer.transfer->expected_count = count;
	// Last: from here on the usb thread may complete the transfer, and it can be reused
	atomic_storage<u64>::release(xfer.transfer->expected_time, std::max(time, get_timestamp()));
	xfer.transfer = nullptr;
}

void usb_device_psp::fail(open_transfer& xfer)
{
	xfer.transfer->expected_result = EHCI_CC_HALTED;
	complete(xfer, 0);
}

void usb_device_psp::fail_all(std::deque<open_transfer>& transfers)
{
	for (open_transfer& xfer : transfers)
	{
		fail(xfer);
	}
	transfers.clear();
}

void usb_device_psp::fail_transfers()
{
	for (control_request& req : m_control)
	{
		fail(req.xfer);
	}
	m_control.clear();

	for (u32 i = 0; i < max_endpoints; i++)
	{
		fail_all(m_out[i].transfers);
		fail_all(m_in[i].transfers);
	}
}

// The PSP forgot its requests: its credits, our tokens and the unread data are gone.
void usb_device_psp::forget_session()
{
	fail_transfers();
	m_out = {};
	m_in = {};
	m_configured = false;
	m_out_hold_time = 0;
}

void usb_device_psp::abort_transfers()
{
	std::lock_guard lock(m_mutex);
	fail_transfers();
}

// Attached to the guest, which starts the enumeration with a bus reset.
bool usb_device_psp::open_device()
{
	std::lock_guard lock(m_mutex);
	fail_transfers();

	// Before the first configuration it's no new session: the credits the PSP sent already stay valid
	if (m_configured)
	{
		forget_session();
		m_output.clear();
		if (++m_session == 0)
		{
			m_session = PSPCM_FIRST_SESSION;
		}
		psp_log.notice("Bus reset, session %d", m_session);
		send(pspcm_type::reset);
	}
	return true;
}

// What the guest was still waiting for on this pipe must not take the data of the next one.
void usb_device_psp::pipe_closed(u8 endpoint)
{
	std::lock_guard lock(m_mutex);
	const u32 index = endpoint & 0xf;
	if (index == 0)
	{
		for (control_request& req : m_control)
		{
			fail(req.xfer);
		}
		m_control.clear();
	}
	else
	{
		fail_all((endpoint & LIBUSB_ENDPOINT_IN) ? m_in[index].transfers : m_out[index].transfers);
	}
}

u32 usb_device_psp::max_packet_size(u8 endpoint) const
{
	const UsbDeviceEndpoint* desc = find_endpoint(endpoint);
	const u32 size = desc ? desc->wMaxPacketSize & 0x7ff : 0;
	return size ? size : 0x40;
}

void usb_device_psp::control_transfer(u8 bmRequestType, u8 bRequest, u16 wValue, u16 wIndex, u16 wLength, u32 buf_size, u8* buf, UsbTransfer* transfer)
{
	psp_log.trace("control_transfer: bmRequestType=0x%x, bRequest=0x%x, wValue=0x%x, wIndex=0x%x, wLength=0x%x", bmRequestType, bRequest, wValue, wIndex, wLength);

	constexpr u8 type_mask = 0x60;
	if ((bmRequestType & type_mask) == LIBUSB_REQUEST_TYPE_STANDARD)
	{
		// Answered from the descriptors. The PSP is only told about the configuration and the interface.
		usb_device_emulated::control_transfer(bmRequestType, bRequest, wValue, wIndex, wLength, buf_size, buf, transfer);

		std::lock_guard lock(m_mutex);
		if (bmRequestType == LIBUSB_RECIPIENT_DEVICE && bRequest == LIBUSB_REQUEST_SET_CONFIGURATION)
		{
			const u8 value = static_cast<u8>(wValue);
			if (value == 0 && m_configured)
			{
				forget_session();
			}
			m_configured = value != 0;
			send(pspcm_type::configure, 0, { value });
		}
		else if (bmRequestType == LIBUSB_RECIPIENT_INTERFACE && bRequest == LIBUSB_REQUEST_SET_INTERFACE)
		{
			send(pspcm_type::set_interface, 0, { static_cast<u8>(wIndex), static_cast<u8>(wValue) });
		}
		return;
	}

	transfer->fake = true;
	transfer->expected_result = HC_CC_NOERR;
	transfer->expected_count = 0;
	transfer->expected_time = umax; // open until the reply comes

	control_request req{};
	req.xfer = { transfer, buf, buf ? buf_size : 0 };
	req.payload = { bmRequestType, bRequest };
	put_u16(req.payload, wValue);
	put_u16(req.payload, wIndex);
	put_u16(req.payload, wLength);
	if (!(bmRequestType & LIBUSB_ENDPOINT_IN) && buf)
	{
		req.payload.insert(req.payload.end(), buf, buf + std::min<u32>(wLength, buf_size));
	}

	std::lock_guard lock(m_mutex);
	m_control.push_back(std::move(req));
	process_control();
}

// One control request at a time, as on the bus.
void usb_device_psp::process_control()
{
	if (m_control.empty() || m_control.front().sent)
	{
		return;
	}

	control_request& req = m_control.front();
	req.sent = true;
	req.id = ++m_control_id;

	std::vector<u8> payload;
	put_u16(payload, req.id);
	payload.insert(payload.end(), req.payload.begin(), req.payload.end());
	send(pspcm_type::control, 0, std::move(payload));
}

void usb_device_psp::on_control_reply(const std::vector<u8>& payload)
{
	if (payload.size() < 3 || m_control.empty() || !m_control.front().sent || m_control.front().id != get_u16(payload, 0))
	{
		psp_log.warning("Control reply without its request dropped");
		return;
	}

	control_request& req = m_control.front();
	if (payload[2] != 0)
	{
		psp_log.warning("The PSP refused the control request 0x%02x 0x%02x", req.payload[0], req.payload[1]);
		fail(req.xfer);
	}
	else if (req.payload[0] & LIBUSB_ENDPOINT_IN)
	{
		// What the PSP sent, which can be less than the host asked for.
		const u32 len = std::min({ ::size32(payload) - 3, static_cast<u32>(get_u16(req.payload, 6)), req.xfer.size });
		if (len)
		{
			std::memcpy(req.xfer.buf, payload.data() + 3, len);
		}
		complete(req.xfer, len);
	}
	else
	{
		complete(req.xfer, req.xfer.size);
	}

	m_control.pop_front();
	m_out_hold_time = get_timestamp() + OUT_HOLD_AFTER_CONTROL_US;
	process_control();
}

void usb_device_psp::interrupt_transfer(u32 buf_size, u8* buf, u32 endpoint, UsbTransfer* transfer)
{
	psp_log.trace("interrupt_transfer: ep=0x%x, buf_size=0x%x", endpoint, buf_size);

	transfer->fake = true;
	transfer->expected_result = HC_CC_NOERR;
	transfer->expected_count = 0;
	transfer->expected_time = umax; // open until the PSP takes or sends data

	std::lock_guard lock(m_mutex);
	open_transfer xfer{ transfer, buf, buf ? buf_size : 0 };
	const u8 address = static_cast<u8>(endpoint);
	if (!find_endpoint(address))
	{
		psp_log.error("interrupt_transfer: the PSP has no endpoint 0x%x", endpoint);
		fail(xfer);
	}
	else if (address & LIBUSB_ENDPOINT_IN)
	{
		m_in[address & 0xf].transfers.push_back(xfer);
		process_in(address);
	}
	else
	{
		m_out[address & 0xf].transfers.push_back(xfer);
		process_out(address);
	}
}

// Takes the guest's transfers packet by packet, as long as there is a credit. What goes to the PSP ends with a
// short packet or when it reaches the size of the credit.
void usb_device_psp::process_out(u8 endpoint)
{
	out_endpoint& ep = m_out[endpoint & 0xf];
	if (ep.transfers.empty() || !m_control.empty() || get_timestamp() < m_out_hold_time)
	{
		return;
	}

	const u32 max_packet = max_packet_size(endpoint);
	while (!ep.transfers.empty() && !ep.credits.empty())
	{
		open_transfer& xfer = ep.transfers.front();
		const credit cr = ep.credits.front();
		const u32 len = std::min(xfer.size - xfer.pos, max_packet);
		const u32 room = cr.size - std::min(cr.size, ::size32(ep.collected));
		if (len > room)
		{
			psp_log.warning("OUT transfer longer than the PSP's request (0x%x), cut", cr.size);
		}
		if (const u32 take = std::min(len, room))
		{
			ep.collected.insert(ep.collected.end(), xfer.buf + xfer.pos, xfer.buf + xfer.pos + take);
		}
		xfer.pos += len;

		const bool full = ep.collected.size() + max_packet > PSPCM_MAX_PAYLOAD - sizeof(u32);
		if (len < max_packet || ep.collected.size() >= cr.size || full)
		{
			std::vector<u8> payload;
			payload.reserve(sizeof(u32) + ep.collected.size());
			put_u32(payload, cr.id);
			payload.insert(payload.end(), ep.collected.begin(), ep.collected.end());
			send(pspcm_type::out, endpoint, std::move(payload));
			ep.collected.clear();
			ep.credits.pop_front();
		}

		if (xfer.pos == xfer.size)
		{
			complete(xfer, xfer.size);
			ep.transfers.pop_front();
		}
	}
}

// One transfer of the PSP ends one of the guest, also if it doesn't fill the buffer. What doesn't fit is for the next.
void usb_device_psp::process_in(u8 endpoint)
{
	in_endpoint& ep = m_in[endpoint & 0xf];
	while (!ep.transfers.empty() && !ep.data.empty())
	{
		open_transfer& xfer = ep.transfers.front();
		in_packet& packet = ep.data.front();
		const u32 len = static_cast<u32>(std::min<usz>(packet.data.size() - packet.pos, xfer.size));
		if (len)
		{
			std::memcpy(xfer.buf, packet.data.data() + packet.pos, len);
			packet.pos += len;
		}
		complete(xfer, len, packet.ready_time);
		ep.transfers.pop_front();

		if (packet.pos == packet.data.size())
		{
			ep.data.pop_front();
		}
	}

	if (!ep.transfers.empty() && !ep.token_sent)
	{
		std::vector<u8> payload;
		put_u32(payload, std::clamp(ep.transfers.front().size, max_packet_size(endpoint), PSPCM_MAX_PAYLOAD));
		send(pspcm_type::in_token, endpoint, std::move(payload));
		ep.token_sent = true;
	}
}

bool usb_device_psp::get_output(pspcm_message& msg)
{
	std::lock_guard lock(m_mutex);

	// OUT data held back after a control request
	for (u32 i = 1; i < max_endpoints; i++)
	{
		process_out(static_cast<u8>(i));
	}

	if (m_output.empty())
	{
		return false;
	}
	msg = std::move(m_output.front());
	m_output.pop_front();
	return true;
}

bool usb_device_psp::add_from_psp(const pspcm_message& msg)
{
	std::lock_guard lock(m_mutex);

	switch (msg.type)
	{
	case pspcm_type::control_reply:
	case pspcm_type::credit:
	case pspcm_type::revoke:
	case pspcm_type::in_data:
		break;
	default:
		return false;
	}

	if (msg.session != m_session)
	{
		psp_log.trace("Message 0x%02x of session %d dropped, now it's %d", static_cast<u8>(msg.type), msg.session, m_session);
		return true;
	}

	const u32 index = msg.endpoint & 0xf;
	switch (msg.type)
	{
	case pspcm_type::control_reply:
	{
		on_control_reply(msg.payload);
		break;
	}
	case pspcm_type::credit:
	{
		if (msg.payload.size() >= 8)
		{
			m_out[index].credits.push_back({ get_u32(msg.payload, 0), get_u32(msg.payload, 4) });
			process_out(static_cast<u8>(index));
		}
		break;
	}
	case pspcm_type::revoke:
	{
		if (msg.payload.size() >= 4)
		{
			out_endpoint& ep = m_out[index];
			const u32 id = get_u32(msg.payload, 0);
			if (!ep.credits.empty() && ep.credits.front().id == id)
			{
				ep.collected.clear(); // was for this credit
			}
			std::erase_if(ep.credits, [id](const credit& cr) { return cr.id == id; });
		}
		break;
	}
	case pspcm_type::in_data:
	{
		const u8 address = static_cast<u8>(index | LIBUSB_ENDPOINT_IN);
		const UsbDeviceEndpoint* desc = find_endpoint(address);
		const bool is_interrupt = desc && (desc->bmAttributes & LIBUSB_TRANSFER_TYPE_MASK) == LIBUSB_TRANSFER_TYPE_INTERRUPT;

		in_endpoint& ep = m_in[index];
		ep.token_sent = false;
		ep.data.push_back({ msg.payload, 0, is_interrupt ? get_timestamp() + INTERRUPT_HOLD_US : 0 });
		process_in(address);
		break;
	}
	default: break;
	}
	return true;
}
