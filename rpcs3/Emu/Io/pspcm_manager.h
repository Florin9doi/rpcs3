#pragma once

#include "Emu/Io/PSP.h"

#include <functional>
#include <memory>
#include <vector>

// The connection to the PSP emulator (PPSSPP): one TCP connection is one USB cable plugged in. Connects, exchanges
// the HELLOs, watches that the other side is alive, and carries the messages between it and the emulated USB
// device (usb_device_psp).
//
// Plugging the device in and out of the emulated USB bus belongs to the USB code, it is done by the
// two functions the manager is given.
class pspcm_manager
{
public:
	// Creates the device from the descriptors read from the PSP, plugs it in, and returns it.
	using connect_fn = std::function<std::shared_ptr<usb_device_psp>(const pspcm_descriptors&)>;
	// Unplugs the device.
	using disconnect_fn = std::function<void(const std::shared_ptr<usb_device_psp>&)>;

	pspcm_manager(connect_fn connect, disconnect_fn disconnect);
	~pspcm_manager();

	void operator()();

	static constexpr auto thread_name = "UsbPspCm manager"sv;

private:
	enum class link_state
	{
		connecting,    // the socket is open, the PSP's HELLO hasn't come
		connected,     // the device is plugged in
		disconnecting, // the PSP is gone, but the guest doesn't know yet: the device is unplugged at m_unplug_time
		disconnected,  // no socket and no device, tries to connect at m_retry_time
	};

	bool open_connection();
	void close_socket();
	void begin_disconnect();
	void finish_disconnect();
	void queue_message(const pspcm_message& msg);
	bool flush();
	bool receive();
	bool process_stream();
	bool process_message(const pspcm_message& msg);
	bool run_connection();

	connect_fn m_connect;
	disconnect_fn m_disconnect;

	link_state m_state = link_state::disconnected;
	u64 m_retry_time = 0;
	u64 m_unplug_time = 0;
	s64 m_socket = -1; // SOCKET or fd, -1 when there is none
	std::vector<u8> m_received; // bytes not yet forming a whole message
	std::vector<u8> m_unsent;   // bytes the socket didn't take yet
	u64 m_connect_time = 0;
	u64 m_last_send = 0;
	u64 m_last_receive = 0;
	bool m_refused = false; // the PSP answered BUSY or ERROR, or isn't understood: wait longer, log it once
	std::shared_ptr<usb_device_psp> m_psp_dev; // set while connected and disconnecting
};
