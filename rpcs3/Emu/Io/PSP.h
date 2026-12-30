#pragma once

#include "Emu/Io/usb_device.h"

#include <array>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

// The PSP link protocol, version 1: PPSSPP is the USB device, this is the host's side of it, over TCP.
//
// Every message is an 8 bytes header (type, endpoint, session, payload length, little endian) and the payload.
// What crosses the link is whole transfers, credits and events, never single USB packets:
//  - The session numbers a USB session (bus reset to bus reset). The host picks it, in HELLO and RESET.
//    Messages of another session are dropped, that's how a reset discards what was in flight.
//  - OUT (host to PSP): the PSP sends a CREDIT (id, size) for each receive request of its driver. The host sends
//    one transfer per credit, and its guest's transfers wait while there is none.
//  - IN (PSP to host): the host sends an IN_TOKEN when its guest wants data, one IN_DATA answers it.
//  - Control requests carry an id, the reply names it. The standard ones are answered here.
enum class pspcm_type : u8
{
	// host to device
	hello         = 0x01, // u16 version, u16 flags, host name
	reset         = 0x02,
	configure     = 0x03, // u8 configuration
	set_interface = 0x04, // u8 interface, u8 alternate setting
	control       = 0x05, // u16 id, setup packet, data of a host to device request
	out           = 0x06, // u32 credit id, data
	in_token      = 0x07, // u32 maximum length
	ping          = 0x0e,
	pong          = 0x0f,
	// device to host
	device_hello  = 0x81, // u16 version, u16 flags, descriptors (see pspcm_descriptors::parse)
	busy          = 0x82, // another host is connected
	error         = 0x83, // u16 code, text
	control_reply = 0x85, // u16 id, u8 status (0: ok, 1: stall), data of a device to host request
	credit        = 0x86, // u32 id, u32 size
	revoke        = 0x87, // u32 id
	in_data       = 0x88, // data
	device_ping   = 0x8e,
	device_pong   = 0x8f,
};

struct pspcm_message
{
	pspcm_type type{};
	u8 endpoint = 0;
	u16 session = 0;
	std::vector<u8> payload;
};

constexpr u16 PSPCM_VERSION       = 1;
constexpr u32 PSPCM_HEADER_SIZE   = 8;
constexpr u32 PSPCM_MAX_PAYLOAD   = 0x10000;
constexpr u16 PSPCM_FIRST_SESSION = 1; // the one of the HELLO

// The descriptors of the device, from its HELLO.
struct pspcm_descriptors
{
	std::vector<u8> device;           // the 18 bytes
	std::vector<u8> config;           // the configuration followed by its interfaces and endpoints
	std::vector<std::string> strings; // from index 1, UTF-8

	// Reads the payload of a device_hello. False if it isn't valid.
	bool parse(const std::vector<u8>& payload);
};

// The emulated USB device: turns the transfers of the PS3 into messages and back. pspcm_manager owns the
// connection and carries the messages. A transfer the PSP isn't ready for stays open, as if the device
// answered NAK. There is no timeout.
class usb_device_psp : public usb_device_emulated
{
public:
	usb_device_psp(const std::array<u8, 7>& location, const pspcm_descriptors& desc);
	~usb_device_psp();

	bool open_device() override;
	void pipe_closed(u8 endpoint) override;
	void control_transfer(u8 bmRequestType, u8 bRequest, u16 wValue, u16 wIndex, u16 wLength, u32 buf_size, u8* buf, UsbTransfer* transfer) override;
	void interrupt_transfer(u32 buf_size, u8* buf, u32 endpoint, UsbTransfer* transfer) override;

	// The next message for the PSP. False if there is none.
	bool get_output(pspcm_message& msg);
	// A message from the PSP. False if it isn't one that belongs here.
	bool add_from_psp(const pspcm_message& msg);
	// Ends the open transfers with an error, when the PSP is gone.
	void abort_transfers();

private:
	static constexpr u32 max_endpoints = 16;

	struct open_transfer
	{
		UsbTransfer* transfer = nullptr;
		u8* buf = nullptr;
		u32 size = 0;
		u32 pos = 0; // OUT: how much was taken
	};

	struct control_request
	{
		open_transfer xfer;
		bool sent = false;
		u16 id = 0;
		std::vector<u8> payload; // of the message, without the id
	};

	struct credit
	{
		u32 id = 0;
		u32 size = 0;
	};

	struct out_endpoint
	{
		std::deque<open_transfer> transfers;
		std::deque<credit> credits;
		std::vector<u8> collected; // for the oldest credit
	};

	struct in_packet
	{
		std::vector<u8> data;
		usz pos = 0;
		u64 ready_time = 0;
	};

	struct in_endpoint
	{
		std::deque<open_transfer> transfers;
		std::deque<in_packet> data; // one entry for each transfer of the PSP, they are never joined
		bool token_sent = false;
	};

	// All of these need m_mutex
	void send(pspcm_type type, u8 endpoint = 0, std::vector<u8> payload = {});
	void complete(open_transfer& xfer, u32 count, u64 time = 0);
	void fail(open_transfer& xfer);
	void fail_all(std::deque<open_transfer>& transfers);
	void fail_transfers();
	void forget_session();
	void process_control();
	void process_out(u8 endpoint);
	void process_in(u8 endpoint);
	void on_control_reply(const std::vector<u8>& payload);

	u32 max_packet_size(u8 endpoint) const;

	std::mutex m_mutex;
	std::deque<pspcm_message> m_output;
	u16 m_session = PSPCM_FIRST_SESSION;
	bool m_configured = false;

	std::deque<control_request> m_control; // only the first one is sent
	u16 m_control_id = 0;
	u64 m_out_hold_time = 0; // no OUT data before

	std::array<out_endpoint, max_endpoints> m_out{};
	std::array<in_endpoint, max_endpoints> m_in{};
};
