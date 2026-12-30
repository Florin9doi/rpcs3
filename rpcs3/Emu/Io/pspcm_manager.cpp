#include "stdafx.h"

#ifdef _WIN32
#include <WinSock2.h>
#include <WS2tcpip.h>
#else
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <unistd.h>
#include <cerrno>
#endif

#include "pspcm_manager.h"
#include "Emu/Cell/timers.hpp"
#include "Utilities/Thread.h"
#include <algorithm>
#include <cstring>

LOG_CHANNEL(pspcm_log);

namespace
{
#ifdef _WIN32
	using pspcm_socket_t = SOCKET;
	constexpr pspcm_socket_t PSPCM_INVALID_SOCKET = INVALID_SOCKET;
	void pspcm_close_socket(pspcm_socket_t s) { closesocket(s); }
	bool pspcm_would_block() { return WSAGetLastError() == WSAEWOULDBLOCK; }
#else
	using pspcm_socket_t = int;
	constexpr pspcm_socket_t PSPCM_INVALID_SOCKET = -1;
	void pspcm_close_socket(pspcm_socket_t s) { close(s); }
	bool pspcm_would_block() { return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR; }
#endif

#ifdef MSG_NOSIGNAL
	constexpr int PSPCM_SEND_FLAGS = MSG_NOSIGNAL; // a closed peer must not raise SIGPIPE
#else
	constexpr int PSPCM_SEND_FLAGS = 0;
#endif

	constexpr u16 PSPCM_PORT = 27015;

	// In microseconds
	constexpr u64 PSPCM_RETRY_TIME         = 500'000;
	constexpr u64 PSPCM_RETRY_REFUSED_TIME = 2'000'000;
	constexpr u64 PSPCM_HELLO_TIME         = 5'000'000;
	constexpr u64 PSPCM_PING_TIME          = 1'000'000;
	constexpr u64 PSPCM_DEAD_TIME          = 5'000'000;
	// A PSP game may leave the bus as soon as its last transfer is done (Prince of Persia: The Forgotten Sands, a real
	// PSP needs 17 to 34 ms). The PS3 game takes 66 to 105 ms to handle that transfer, a detach before is an error.
	constexpr u64 PSPCM_UNPLUG_TIME        = 100'000;

	pspcm_socket_t to_socket(s64 s) { return static_cast<pspcm_socket_t>(s); }
}

pspcm_manager::pspcm_manager(connect_fn connect, disconnect_fn disconnect)
	: m_connect(std::move(connect)), m_disconnect(std::move(disconnect))
{
#ifdef _WIN32
	WSADATA wsa_data;
	WSAStartup(MAKEWORD(2, 2), &wsa_data);
#endif
}

pspcm_manager::~pspcm_manager()
{
	close_socket();
	finish_disconnect();
#ifdef _WIN32
	WSACleanup();
#endif
}

bool pspcm_manager::open_connection()
{
	const pspcm_socket_t s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
	if (s == PSPCM_INVALID_SOCKET)
	{
		pspcm_log.error("Error creating the socket");
		return false;
	}

	sockaddr_in addr{};
	addr.sin_family = AF_INET;
	addr.sin_port = htons(PSPCM_PORT);
	addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);

	if (connect(s, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) != 0)
	{
		// PPSSPP only listens while its game has the USB driver started
		pspcm_close_socket(s);
		return false;
	}

	// The messages are small and the other side waits for them
	const int one = 1;
	setsockopt(s, IPPROTO_TCP, TCP_NODELAY, reinterpret_cast<const char*>(&one), sizeof(one));
#ifdef SO_NOSIGPIPE
	setsockopt(s, SOL_SOCKET, SO_NOSIGPIPE, reinterpret_cast<const char*>(&one), sizeof(one));
#endif

#ifdef _WIN32
	u_long mode = 1;
	ioctlsocket(s, FIONBIO, &mode);
#else
	fcntl(s, F_SETFL, fcntl(s, F_GETFL) | O_NONBLOCK);
#endif

	m_socket = static_cast<s64>(s);
	m_received.clear();
	m_unsent.clear();
	m_connect_time = m_last_receive = get_system_time();

	constexpr std::string_view name = "RPCS3";
	pspcm_message hello{ pspcm_type::hello, 0, PSPCM_FIRST_SESSION, { PSPCM_VERSION & 0xff, PSPCM_VERSION >> 8, 0, 0 } };
	hello.payload.insert(hello.payload.end(), name.begin(), name.end());
	queue_message(hello);
	return true;
}

void pspcm_manager::close_socket()
{
	if (to_socket(m_socket) != PSPCM_INVALID_SOCKET)
	{
		shutdown(to_socket(m_socket), 2 /* both directions */);
		pspcm_close_socket(to_socket(m_socket));
		m_socket = static_cast<s64>(PSPCM_INVALID_SOCKET);
	}
}

// The connection ended. The device stays plugged in for a moment, so the guest can handle what it received last.
void pspcm_manager::begin_disconnect()
{
	close_socket();

	if (!m_psp_dev)
	{
		finish_disconnect(); // the guest never saw it
		return;
	}

	pspcm_log.notice("PSP disconnecting");
	m_state = link_state::disconnecting;
	m_unplug_time = get_system_time() + PSPCM_UNPLUG_TIME;
}

// Unplugs the device from the guest.
void pspcm_manager::finish_disconnect()
{
	if (m_psp_dev)
	{
		pspcm_log.notice("PSP disconnected");
		m_disconnect(m_psp_dev);
		// After the pipes are closed, so no new transfer can start
		m_psp_dev->abort_transfers();
		m_psp_dev.reset();
	}

	m_state = link_state::disconnected;
	m_retry_time = get_system_time() + (m_refused ? PSPCM_RETRY_REFUSED_TIME : PSPCM_RETRY_TIME);
}

void pspcm_manager::queue_message(const pspcm_message& msg)
{
	pspcm_log.trace(">> 0x%02x ep=0x%02x session=%d size=0x%x", static_cast<u8>(msg.type), msg.endpoint, msg.session, msg.payload.size());

	const u32 size = ::size32(msg.payload);
	const u8 header[PSPCM_HEADER_SIZE]
	{
		static_cast<u8>(msg.type), msg.endpoint,
		static_cast<u8>(msg.session), static_cast<u8>(msg.session >> 8),
		static_cast<u8>(size), static_cast<u8>(size >> 8), static_cast<u8>(size >> 16), static_cast<u8>(size >> 24)
	};
	m_unsent.insert(m_unsent.end(), std::begin(header), std::end(header));
	m_unsent.insert(m_unsent.end(), msg.payload.begin(), msg.payload.end());
	m_last_send = get_system_time();
}

// Sends what the socket takes, the rest stays for the next time. False if the connection is closed.
bool pspcm_manager::flush()
{
	usz sent = 0;
	bool ok = true;
	while (sent < m_unsent.size())
	{
		const auto ret = ::send(to_socket(m_socket), reinterpret_cast<const char*>(m_unsent.data() + sent), static_cast<int>(m_unsent.size() - sent), PSPCM_SEND_FLAGS);
		if (ret <= 0)
		{
			ok = ret < 0 && pspcm_would_block();
			break;
		}
		sent += ret;
	}
	m_unsent.erase(m_unsent.begin(), m_unsent.begin() + sent);
	return ok;
}

// Handles everything that came. False if the connection has to be closed.
bool pspcm_manager::receive()
{
	while (true)
	{
		u8 buf[4096];
		const auto ret = ::recv(to_socket(m_socket), reinterpret_cast<char*>(buf), sizeof(buf), 0);
		if (ret <= 0)
		{
			return ret < 0 && pspcm_would_block();
		}

		m_last_receive = get_system_time();
		m_received.insert(m_received.end(), buf, buf + ret);
		if (!process_stream())
		{
			return false;
		}
	}
}

// The TCP stream has no message boundaries: takes the complete ones.
bool pspcm_manager::process_stream()
{
	usz pos = 0;
	while (m_received.size() - pos >= PSPCM_HEADER_SIZE)
	{
		const u8* header = m_received.data() + pos;
		const u32 size = header[4] | (header[5] << 8) | (header[6] << 16) | (static_cast<u32>(header[7]) << 24);
		if (size > PSPCM_MAX_PAYLOAD)
		{
			pspcm_log.error("Message 0x%02x is too long (0x%x bytes), closing the connection", header[0], size);
			m_refused = true;
			return false;
		}
		if (m_received.size() - pos < PSPCM_HEADER_SIZE + size)
		{
			break; // the rest comes later
		}

		pspcm_message msg{ static_cast<pspcm_type>(header[0]), header[1], static_cast<u16>(header[2] | (header[3] << 8)) };
		msg.payload.assign(header + PSPCM_HEADER_SIZE, header + PSPCM_HEADER_SIZE + size);
		pos += PSPCM_HEADER_SIZE + size;

		if (!process_message(msg))
		{
			return false;
		}
	}
	m_received.erase(m_received.begin(), m_received.begin() + pos);
	return true;
}

bool pspcm_manager::process_message(const pspcm_message& msg)
{
	pspcm_log.trace("<< 0x%02x ep=0x%02x session=%d size=0x%x", static_cast<u8>(msg.type), msg.endpoint, msg.session, msg.payload.size());

	switch (msg.type)
	{
	case pspcm_type::device_ping:
	{
		queue_message({ pspcm_type::pong });
		return true;
	}
	case pspcm_type::device_pong:
	{
		return true;
	}
	case pspcm_type::busy:
	{
		if (!std::exchange(m_refused, true))
		{
			pspcm_log.warning("Another host is connected to the PSP, waiting for it to leave");
		}
		return false;
	}
	case pspcm_type::error:
	{
		if (!std::exchange(m_refused, true))
		{
			const std::string text(msg.payload.begin() + std::min<usz>(2, msg.payload.size()), msg.payload.end());
			pspcm_log.error("The PSP reported an error: %s", text);
		}
		return false;
	}
	case pspcm_type::device_hello:
	{
		pspcm_descriptors desc;
		const bool version_ok = msg.payload.size() >= 4 && (msg.payload[0] | (msg.payload[1] << 8)) == PSPCM_VERSION;
		if (m_psp_dev || !version_ok || !desc.parse(msg.payload))
		{
			if (!std::exchange(m_refused, true))
			{
				pspcm_log.error("Unexpected or invalid HELLO from the PSP");
			}
			return false;
		}

		pspcm_log.notice("PSP connected");
		m_refused = false;
		m_psp_dev = m_connect(desc);
		if (!m_psp_dev)
		{
			return false;
		}
		m_state = link_state::connected;
		return true;
	}
	default:
	{
		if (!m_psp_dev)
		{
			return true; // nothing counts before the HELLO
		}
		if (!m_psp_dev->add_from_psp(msg))
		{
			if (!std::exchange(m_refused, true))
			{
				pspcm_log.error("Unexpected message 0x%02x, closing the connection", static_cast<u8>(msg.type));
			}
			return false;
		}
		return true;
	}
	}
}

// One round of the open connection. False if it has to be closed.
bool pspcm_manager::run_connection()
{
	if (!receive())
	{
		return false;
	}

	if (m_psp_dev)
	{
		pspcm_message msg{};
		while (m_psp_dev->get_output(msg))
		{
			queue_message(msg);
		}
	}

	const u64 now = get_system_time();
	if (now - m_last_receive > PSPCM_DEAD_TIME)
	{
		pspcm_log.warning("Nothing from the PSP for 5 s, closing the connection");
		return false;
	}
	if (!m_psp_dev && now - m_connect_time > PSPCM_HELLO_TIME)
	{
		pspcm_log.warning("No answer to the HELLO from the PSP, closing the connection");
		return false;
	}
	if (now - m_last_send > PSPCM_PING_TIME)
	{
		queue_message({ pspcm_type::ping });
	}
	return flush();
}

void pspcm_manager::operator()()
{
	while (thread_ctrl::state() != thread_state::aborting)
	{
		u64 wait_time = 1000;

		switch (m_state)
		{
		case link_state::connecting:
		case link_state::connected:
		{
			if (!run_connection())
			{
				begin_disconnect();
			}
			break;
		}
		case link_state::disconnecting:
		{
			// What the guest still sends is lost, there is nobody to answer
			pspcm_message msg{};
			while (m_psp_dev->get_output(msg))
			{
			}

			if (get_system_time() >= m_unplug_time)
			{
				finish_disconnect();
			}
			break;
		}
		case link_state::disconnected:
		{
			const u64 now = get_system_time();
			if (now < m_retry_time)
			{
				wait_time = m_retry_time - now;
			}
			else if (open_connection())
			{
				m_state = link_state::connecting;
				wait_time = 0;
			}
			else
			{
				m_refused = false;
				m_retry_time = now + PSPCM_RETRY_TIME;
			}
			break;
		}
		}

		if (wait_time)
		{
			thread_ctrl::wait_for(wait_time);
		}
	}

	close_socket();
	finish_disconnect();
}
