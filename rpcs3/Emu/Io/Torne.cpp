#include "stdafx.h"
#include "Torne.h"
#include "Emu/Cell/lv2/sys_usbd.h"
#include "Emu/Cell/lv2/sys_prx.h"
#include "Emu/IdManager.h"
#include "Emu/Memory/vm.h"
#include "Crypto/aes.h"
#include "Crypto/sha1.h"
#include "Utilities/StrUtil.h"

#include <atomic>
#include <random>

LOG_CHANNEL(torne_log, "Torne");

namespace
{
	// MB86H47 vendor requests
	enum : u8
	{
		REQUEST_API    = 0xb8, // [0, sequence, command, argument, word], completed on the interrupt endpoint
		REQUEST_MEMORY = 0xbc, // wValue: bank << 8 (| 1: masked GPIO write), wIndex: address
		REQUEST_I2C    = 0xbd, // wIndex: device << 7, wValue 15: bus status
	};

	// API commands
	enum : u8
	{
		API_AUTHENTICATED = 0x01,
		API_MODE          = 0x02,
		API_RESET         = 0x03,
		API_FIRMWARE      = 0x04, // argument 0: upload follows, 0x20: start it
		API_STREAM        = 0x05, // word: the state to go to
		API_SEQCOM        = 0x08, // a command in the mailbox
		API_CARD          = 0x0a,
	};

	// MB86H47 memory
	constexpr u32 MEM_VERSION     = 0x00010;
	constexpr u32 MEM_STATE       = 0x82008; // 0: no firmware, 0x10: idle firmware, 0x11: authenticated, 1: standby, 2: streaming, 4: stopped
	constexpr u32 MEM_VERSION2    = 0x8200e;
	constexpr u32 MEM_CARD_STATUS = 0x822ac; // bits 15-12: 1 starting, 2 resetting, 3 ready, 4 retry, 0 and 5 not ready
	                                         // Also the card's reply: 0x30, its length, then nonce, answer and status word, encrypted
	constexpr u32 MEM_CARD_COMMAND = 0x8219c; // A command for the card: nonce and APDU, encrypted
	constexpr u32 MEM_MAILBOX     = 0x83000;
	constexpr u32 MAILBOX_SIZE    = 0x200;
	constexpr u32 MEM_MAILBOX_ASYNC = 0x83200; // replies to requests with flag 1, announced by IRQ_SEQCOM
	constexpr u32 MEM_BOOT        = 0x90070;
	constexpr u32 MEM_IRQ_PENDING = 0x90074; // write 1 to clear
	constexpr u32 MEM_IRQ_ENABLE  = 0x90078;

	// Interrupt bits
	constexpr u16 IRQ_STATE = 0x0004;
	constexpr u16 IRQ_CARD  = 0x0200;
	constexpr u16 IRQ_CARD_REPLY = 0x0400;
	constexpr u16 IRQ_SEQCOM = 0x0800;

	constexpr u8 version_date[16] = { 0x20, 0x11, 0x03, 0x30, 0x52, 0x51, 0x00, 0x19, 0x20, 0x11, 0x03, 0x30, 0x52, 0x51, 0x00, 0x19 };

	// The device's identity, 0x403 (constant, so that what torne derives from it stays the same)
	constexpr u8 device_id[16] = { 'R', 'P', 'C', 'S', '3', ' ', 'C', 'E', 'C', 'H', '-', 'Z', 'D', '1', ' ', 'J' };

	// DiB8000 registers
	enum : u16
	{
		DIB8000_RESTART      = 0,
		DIB8000_POWER        = 384, // 32 bits
		DIB8000_AGC          = 390,
		DIB8000_LAYER_MOD    = 481, // 3 registers, A to C
		DIB8000_LAYER_CR     = 487,
		DIB8000_LAYER_SEG    = 493,
		DIB8000_LAYER_TI     = 499,
		DIB8000_PARTIAL      = 505,
		DIB8000_SOUND        = 508,
		DIB8000_NOISE        = 542, // Powers as a 10 bit mantissa and a signed 6 bit exponent (torne's C/N is the ratio of these two)
		DIB8000_SIGNAL       = 543,
		DIB8000_LEVEL        = 544,
		DIB8000_VITERBI      = 554, // 3 registers
		DIB8000_LOCK_STATUS  = 567,
		DIB8000_LOCK         = 568,
		DIB8000_TMCC_MODE    = 570,
		DIB8000_VENDOR_ID    = 896,
		DIB8000_DEVICE_ID    = 897,
		DIB8000_TUNER_DATA   = 1024, // the I2C master to the tuner: data FIFO,
		DIB8000_TUNER_CMD    = 1025, // command,
		DIB8000_TUNER_STATUS = 1026, // and status
		DIB8000_IRQ          = 1284, // autosearch: 1 failed, 2 found
	};

	u16 demod_default(u16 reg)
	{
		// Values read from a real demodulator before anything was written to them
		switch (reg)
		{
		case 0x0000: return 0x2000;
		case 0x00db: return 0x3332;
		case 0x0111: return 0x2000;
		case 0x0112: return 0x0184;
		case 0x011d: return 0x0020;
		case 0x012b: return 0x0002;
		case 0x0384: return 0x0003;
		case 0x038b: return 0x3000;
		case 0x038c: return 0x007a;
		case 0x0405: return 0x03ff;
		case 0x0505: return 0x0240;
		default: return 0;
		}
	}

	u16 tuner_default(u8 reg)
	{
		// Values read from a real tuner
		switch (reg)
		{
		case 0x07: return 0x040d;
		case 0x1a: return 0x0a23; // identification
		case 0x1d: return 0x0280; // calibration measurement
		default: return 0;
		}
	}

	// DiB0090 tuner registers
	constexpr u8 TUNER_BAND = 0x0b;   // low bits: 1 below 630 MHz, 2 above
	constexpr u8 TUNER_PLL_INT = 0x15;
	constexpr u8 TUNER_PLL_FRAC = 0x17;
	constexpr u8 TUNER_LAST = 0x24;   // the last register torne writes when tuning

	constexpr u64 SEARCH_TIME_US = 100'000;
	constexpr u64 LOCK_TIME_US = 200'000;
	constexpr u64 HOLD_US = 3600'000'000;

	// The stream comes in 192 byte units: a 4-byte arrival timestamp (27 MHz), then the packet. Nothing checks the
	// timestamp: PvrRecSvr and the game look for the sync bytes 192 bytes apart.
	constexpr usz PACKET_SIZE = 188;

	// The card's traffic is encrypted with AES-128-CBC, IV 0
	void session_crypt(const std::array<u8, 16>& key, u8* data, usz size, bool encrypt)
	{
		aes_context aes;
		u8 iv[16]{};

		if (encrypt)
		{
			aes_setkey_enc(&aes, key.data(), 128);
		}
		else
		{
			aes_setkey_dec(&aes, key.data(), 128);
		}

		aes_crypt_cbc(&aes, encrypt ? AES_ENCRYPT : AES_DECRYPT, size, iv, data, data);
	}

	// The B-CAS card: a card that can receive the free channels (the broadcast isn't scrambled)
	constexpr u8 card_id[6] = { 0x00, 0x00, 0x52, 0x50, 0x43, 0x53 };

	void complete(UsbTransfer* transfer, u32 count, u64 time)
	{
		// The USB thread completes a fake transfer once its time has come: set the time last
		transfer->expected_count = count;
		std::atomic_thread_fence(std::memory_order_release);
		transfer->expected_time = time;
	}
}

usb_device_torne::usb_device_torne(const std::array<u8, 7>& location)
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
			.idProduct          = 0x04b2,
			.bcdDevice          = 0x0100,
			.iManufacturer      = 0x01,
			.iProduct           = 0x02,
			.iSerialNumber      = 0x00,
			.bNumConfigurations = 0x01});
	auto& config0 = device.add_node(UsbDescriptorNode(USB_DESCRIPTOR_CONFIG,
		UsbDeviceConfiguration {
			.wTotalLength        = 0x002e,
			.bNumInterfaces      = 0x01,
			.bConfigurationValue = 0x01,
			.iConfiguration      = 0x00,
			.bmAttributes        = 0x80,
			.bMaxPower           = 0xfa}));
	config0.add_node(UsbDescriptorNode(USB_DESCRIPTOR_INTERFACE,
		UsbDeviceInterface {
			.bInterfaceNumber   = 0x00,
			.bAlternateSetting  = 0x00,
			.bNumEndpoints      = 0x04,
			.bInterfaceClass    = 0xff,
			.bInterfaceSubClass = 0x00,
			.bInterfaceProtocol = 0x00,
			.iInterface         = 0x00}));

	// Stream, firmware upload, interrupts and a second stream (encoded)
	const std::pair<u8, u8> endpoints[] = { { 0x81, 0x02 }, { 0x02, 0x02 }, { 0x83, 0x03 }, { 0x84, 0x02 } };

	for (const auto& [ep, type] : endpoints)
	{
		config0.add_node(UsbDescriptorNode(USB_DESCRIPTOR_ENDPOINT,
			UsbDeviceEndpoint {
				.bEndpointAddress = ep,
				.bmAttributes     = type,
				.wMaxPacketSize   = static_cast<u16>(type == 0x03 ? 0x0040 : 0x0200),
				.bInterval        = static_cast<u8>(type == 0x03 ? 0x01 : 0x00)}));
	}

	add_string("Sony");
	add_string("CECH-ZD1 J");

	for (u32 i = 0; i < sizeof(version_date); i++)
	{
		m_memory[MEM_VERSION + i] = version_date[i];
	}

	write16(MEM_VERSION2, 0x0302);
	write16(MEM_STATE, 0);
	write16(MEM_CARD_STATUS, 0);
}

usb_device_torne::~usb_device_torne()
{
}

std::shared_ptr<usb_device> usb_device_torne::make_instance(u32, const std::array<u8, 7>& location)
{
	return std::make_shared<usb_device_torne>(location);
}

u16 usb_device_torne::get_num_emu_devices()
{
	return 1;
}

u16 usb_device_torne::read16(u32 addr) const
{
	const auto byte = [this](u32 a) -> u8
	{
		const auto found = m_memory.find(a);
		return found != m_memory.end() ? found->second : 0;
	};

	return static_cast<u16>(byte(addr) << 8 | byte(addr + 1));
}

void usb_device_torne::write16(u32 addr, u16 value)
{
	m_memory[addr] = static_cast<u8>(value >> 8);
	m_memory[addr + 1] = static_cast<u8>(value);
}

void usb_device_torne::set_state(u16 state)
{
	torne_log.notice("Firmware state 0x%x", state);
	write16(MEM_STATE, state);
}

void usb_device_torne::set_card_status(u16 status)
{
	torne_log.notice("B-CAS card status 0x%04x", status);
	write16(MEM_CARD_STATUS, status);
}

void usb_device_torne::update(u64 now)
{
	// Apply the changes that are due, in order
	std::sort(m_events.begin(), m_events.end(), [](const event& a, const event& b) { return a.time < b.time; });

	usz done = 0;

	for (; done < m_events.size() && m_events[done].time <= now; done++)
	{
		if (m_events[done].action)
		{
			m_events[done].action();
		}

		m_irq_pending |= m_events[done].irq;
	}

	m_events.erase(m_events.begin(), m_events.begin() + done);
	write16(MEM_IRQ_PENDING, m_irq_pending);
}

void usb_device_torne::schedule(u64 time, u16 irq, std::function<void()> action)
{
	m_events.push_back({ time, irq, std::move(action) });

	if (irq)
	{
		send_message(time, { 0x20, 0x00, 0x00 });
	}
}

void usb_device_torne::send_message(u64 time, std::vector<u8> data)
{
	auto it = m_messages.begin();

	while (it != m_messages.end() && it->time <= time)
	{
		++it;
	}

	m_messages.insert(it, { time, std::move(data) });
	deliver_messages(get_timestamp());
}

void usb_device_torne::deliver_messages(u64 now)
{
	// A message due before the one the transfer holds takes its place, if that one isn't delivered yet
	if (m_intr_held && !m_messages.empty() && m_messages.front().time < m_intr_held->time && m_intr_held->time > now + 1'000)
	{
		m_messages.push_front(std::move(*m_intr_held));
		std::swap(m_messages[0], m_messages[1]);
		m_intr_held.reset();
	}
	else if (m_intr_held)
	{
		return;
	}

	if (!m_intr_transfer || m_messages.empty())
	{
		return;
	}

	message msg = std::move(m_messages.front());
	m_messages.pop_front();

	const u32 count = std::min<u32>(m_intr_size, static_cast<u32>(msg.data.size()));
	std::memcpy(m_intr_buf, msg.data.data(), count);
	complete(m_intr_transfer, count, std::max(msg.time, now));
	m_intr_held = std::move(msg);
}

void usb_device_torne::mem_write(u32 addr, const u8* data, u32 size, u64 now)
{
	if (addr == MEM_IRQ_PENDING && size >= 2)
	{
		m_irq_pending &= ~static_cast<u16>(data[0] << 8 | data[1]);
		write16(MEM_IRQ_PENDING, m_irq_pending);
		return;
	}

	for (u32 i = 0; i < size; i++)
	{
		m_memory[addr + i] = data[i];
	}

	if (addr == MEM_IRQ_ENABLE && read16(MEM_STATE) == 0)
	{
		// Interrupts enabled: the boot loader waits for firmware
		schedule(now + 1'000, IRQ_STATE, nullptr);
	}
	else if (addr == MEM_BOOT && size >= 2 && read16(MEM_BOOT) == 4)
	{
		// The idle firmware was uploaded (to endpoint 2), start it
		schedule(now + 50'000, IRQ_STATE, [this]() { set_state(0x10); });
	}
}

void usb_device_torne::api_command(const u8* data, u64 now)
{
	const u8 sequence = data[1];
	const u8 command = data[2];
	const u8 argument = data[3];
	const u16 word = static_cast<u16>(data[4] << 8 | data[5]);
	u64 completion = now + 1'000;
	u8 status = 0;

	torne_log.trace("API 0x%02x(0x%02x, 0x%04x)", command, argument, word);

	switch (command)
	{
	case API_AUTHENTICATED:
		schedule(now + 20'000, IRQ_STATE, [this]() { set_state(0x11); });
		break;
	case API_MODE:
		schedule(now + 5'000, IRQ_STATE, [this, argument]() { set_state(argument ? 0x12 : 0x10); });
		break;
	case API_RESET:
		schedule(now + 5'000, IRQ_STATE, [this]() { set_state(0x10); });
		break;
	case API_FIRMWARE:
		if (argument == 0x20)
		{
			// The operational firmware (or a new stream configuration) takes a while to start
			completion = now + 50'000;
			schedule(completion, IRQ_STATE, [this]() { set_state(1); });
		}
		break;
	case API_STREAM:
		schedule(now + 5'000, IRQ_STATE, [this, word]()
		{
			m_streaming = word == 2;

			if (m_streaming)
			{
				m_stream_start = get_timestamp();
				m_generator.reset();
				m_pending.clear();
			}

			set_state(word);
		});
		break;
	case API_SEQCOM:
		seqcom(now);
		break;
	case API_CARD:
		if (argument == 0)
		{
			// Start the card
			schedule(now + 5'000, IRQ_CARD, [this]() { set_card_status(0x1000); });
		}
		else if (argument == 1 && word == 1)
		{
			// Reset it
			schedule(now + 5'000, IRQ_CARD, [this]() { set_card_status(0x2000); });
			schedule(now + 300'000, IRQ_CARD, [this]() { set_card_status(0x3000); });
		}
		else if (argument == 1)
		{
			schedule(now + 5'000, IRQ_CARD, [this]() { set_card_status(0x1000); });
		}
		else if (argument == 0x10 && m_session_key_valid && word > 4 && word <= 0x112)
		{
			// A command for the card
			card_command(word, now);
		}
		else
		{
			torne_log.error("B-CAS card command 0x%02x(0x%04x) failed", argument, word);
			status = 0x80;
		}
		break;
	default:
		torne_log.warning("Unhandled API command 0x%02x(0x%02x, 0x%04x)", command, argument, word);
		break;
	}

	send_message(completion, { 0x10, 0x00, 0x03, sequence, command, status });
}

void usb_device_torne::seqcom(u64 now)
{
	// The request: command, flags (1: reply later, 2: encrypt the reply, 4: the payload is encrypted), status, size in words, then a nonce and the payload
	const u16 command = read16(MEM_MAILBOX);
	const u8 flags = m_memory[MEM_MAILBOX + 2];

	static std::mt19937 rng{ std::random_device{}() };
	const auto random_bytes = [](usz size)
	{
		std::vector<u8> b(size);

		for (u8& v : b)
		{
			v = static_cast<u8>(rng());
		}

		return b;
	};

	std::vector<u8> payload;

	switch (command)
	{
	case 0x101: // Authentication: a challenge for the host
		payload = random_bytes(32);
		std::memcpy(m_challenge.data(), payload.data(), 32);
		payload.insert(payload.end(), { 0x01, 0x00, 0x00, 0x00 });
		break;
	case 0x102: // The host's answer to it, from which both sides derive the session key
	{
		u8 answer[20];

		for (u32 i = 0; i < 20; i++)
		{
			answer[i] = m_memory[MEM_MAILBOX + 16 + i];
		}

		m_session_key_valid = derive_session_key(answer);
		break;
	}
	case 0x201: // Runtime authentication: a challenge for the host
		payload = random_bytes(32);
		break;
	case 0x403: // The device's identity
		payload.assign(std::begin(device_id), std::end(device_id));
		break;
	case 0x701: // Media session: the key packets with scrambling control 1 are encrypted with (the stream is sent in the clear)
		payload = random_bytes(16);
		break;
	case 0x402:
	case 0x502:
	case 0x702:
		payload.resize(16);
		break;
	case 0x60c:
	case 0x611:
		payload.resize(8);
		break;
	case 0x801:
		payload.resize(20);
		break;
	case 0x603:
	case 0x614:
		payload.resize(0x12c);
		break;
	case 0x605:
	case 0x606:
	case 0x607:
	case 0x608:
	case 0x612:
	case 0x613:
		payload.resize(0x6c + 0x12c);
		break;
	case 0x202: // The host's answers, accepted
	case 0x703:
	case 0x601: // Card commands without a reply payload
	case 0x602:
	case 0x604:
	case 0x60d:
	case 0x60e:
		break;
	default:
		torne_log.warning("Unhandled SeqCom command 0x%03x (flags=%d)", command, flags);
		break;
	}

	torne_log.trace("SeqCom 0x%03x (flags=%d)", command, flags);

	// The reply, not encrypted (flags 0): same layout, the nonce 0xffffffff
	std::vector<u8> reply(16 + payload.size());
	reply[0] = static_cast<u8>(command >> 8);
	reply[1] = static_cast<u8>(command);
	const u32 words = static_cast<u32>(payload.size() / 4);
	reply[8] = static_cast<u8>(words >> 24);
	reply[9] = static_cast<u8>(words >> 16);
	reply[10] = static_cast<u8>(words >> 8);
	reply[11] = static_cast<u8>(words);
	std::memset(reply.data() + 12, 0xff, 4);
	std::memcpy(reply.data() + 16, payload.data(), payload.size());
	reply.resize((reply.size() + 63) / 64 * 64);

	if (flags & 1)
	{
		// The reply comes later, in the second mailbox, announced by an interrupt
		schedule(now + 10'000, IRQ_SEQCOM, [this, reply = std::move(reply)]()
		{
			for (u32 i = 0; i < reply.size() && i < MAILBOX_SIZE; i++)
			{
				m_memory[MEM_MAILBOX_ASYNC + i] = reply[i];
			}
		});
		return;
	}

	for (u32 i = 0; i < reply.size() && i < MAILBOX_SIZE; i++)
	{
		m_memory[MEM_MAILBOX + i] = reply[i];
	}
}

bool usb_device_torne::derive_session_key(const u8* host_hash)
{
	// The device and PvrRecSvr share a table of 16 secrets, which only PvrRecSvr holds here: read it from the loaded module.
	// Offsets are in PvrRecSvr's data segment (virtual address 0x3b680 in the file).
	constexpr u32 DATA_VADDR = 0x3b680;
	constexpr u32 SECRETS = 0x3b954;      // 16 entries of 32 bytes, encrypted until PvrRecSvr decrypts them in place
	constexpr u32 SELECTOR = 0x3bb74;     // 28 bytes hashed to pick an entry
	constexpr u32 SELECTOR_END = 0x3bb59; // and one more byte
	constexpr u32 DECRYPTED = 0x3bbac;    // 1 once the entries are decrypted
	constexpr u32 SECRETS_KEY = 0x3bbad;  // the key they are encrypted with

	u32 data = 0;

	idm::select<lv2_obj, lv2_prx>([&](u32, lv2_prx& prx)
	{
		if (!data && prx.name.find("PvrRecSvr") != umax && prx.segs.size() >= 2 && prx.segs[1].size >= SECRETS_KEY + 16 - DATA_VADDR)
		{
			data = prx.segs[1].addr - DATA_VADDR;
		}
	});

	if (!data || !vm::check_addr(data + DATA_VADDR, vm::page_readable, SECRETS_KEY + 16 - DATA_VADDR))
	{
		torne_log.error("PvrRecSvr is not loaded: the B-CAS card can't be used");
		return false;
	}

	std::array<u8, 512> secrets;
	std::memcpy(secrets.data(), vm::base(data + SECRETS), secrets.size());

	if (!vm::read8(data + DECRYPTED))
	{
		aes_context aes;
		u8 iv[16]{};
		aes_setkey_dec(&aes, vm::_ptr<u8>(data + SECRETS_KEY), 128);
		aes_crypt_cbc(&aes, AES_DECRYPT, secrets.size(), iv, secrets.data(), secrets.data());
	}

	// The entry: picked by a hash of the selector, the first byte of the authentication reply (its command) and one more
	u8 selector[30];
	std::memcpy(selector, vm::base(data + SELECTOR), 28);
	selector[28] = 0x01;
	selector[29] = vm::read8(data + SELECTOR_END);

	u8 hash[20];
	sha1(selector, sizeof(selector), hash);
	const u8* secret = secrets.data() + (hash[19] & 15) * 32;

	// The host proved it knows it: its answer is the hash of the challenge and the secret
	u8 input[64];
	std::memcpy(input, m_challenge.data(), 32);
	std::memcpy(input + 32, secret, 32);
	sha1(input, 64, hash);

	if (std::memcmp(hash, host_hash, 20) != 0)
	{
		torne_log.error("Authentication answer doesn't match: the B-CAS card can't be used");
		return false;
	}

	// The session key: four pieces of the hash of the answer and the secret
	std::memcpy(input, host_hash, 20);
	std::memcpy(input + 20, secret, 32);
	sha1(input, 52, hash);

	for (u32 i = 0, offsets[4] = { 16, 6, 11, 0 }; i < 4; i++)
	{
		std::memcpy(m_session_key.data() + i * 4, hash + offsets[i], 4);
	}

	torne_log.notice("Authenticated");
	return true;
}

void usb_device_torne::card_command(u16 size, u64 now)
{
	// The command: a nonce and the APDU, padded to the block size
	std::vector<u8> command((size + 15) / 16 * 16);

	for (u32 i = 0; i < command.size(); i++)
	{
		command[i] = m_memory[MEM_CARD_COMMAND + i];
	}

	session_crypt(m_session_key, command.data(), command.size(), false);

	const std::vector<u8> apdu(command.begin() + 4, command.begin() + size);
	std::vector<u8> reply = card_answer(apdu);

	// The reply: a nonce, the answer and the status word, encrypted
	reply.insert(reply.begin(), command.begin(), command.begin() + 4);
	const u8 length = static_cast<u8>(reply.size());
	reply.resize((reply.size() + 15) / 16 * 16);
	session_crypt(m_session_key, reply.data(), reply.size(), true);
	reply.insert(reply.begin(), { 0x30, length });

	schedule(now + 20'000, IRQ_CARD_REPLY, [this, reply = std::move(reply)]()
	{
		for (u32 i = 0; i < reply.size(); i++)
		{
			m_memory[MEM_CARD_STATUS + i] = reply[i];
		}
	});
}

std::vector<u8> usb_device_torne::card_answer(const std::vector<u8>& apdu)
{
	// B-CAS commands (ARIB STD-B25): CLA 0x90, INS, P1, P2, Lc and data. The answer: protocol unit number, unit length,
	// the card instruction, a return code, data, then the status word.
	const u8 ins = apdu.size() >= 2 ? apdu[1] : 0;
	std::vector<u8> data;
	u16 return_code = 0x2100; // Normal

	switch (apdu.size() >= 2 && apdu[0] == 0x90 ? ins : 0)
	{
	case 0x30: // INT: the initial settings
		data = { 0x00, 0x05 }; // CA system ID: B-CAS
		data.insert(data.end(), std::begin(card_id), std::end(card_id));
		data.push_back(0x01); // Card type
		data.push_back(0x50); // Message partition length
		data.resize(data.size() + 32); // System key
		data.resize(data.size() + 8);  // Initial CBC value
		data.insert(data.end(), { 0x01, 0x03, 0x01 }); // One system management ID: digital terrestrial TV (torne needs 0x0201 or 0x0301)
		break;
	case 0x32: // IDI: the card IDs
		data = { 0x01, 'T', 0x01 }; // One ID, maker, version
		data.insert(data.end(), std::begin(card_id), std::end(card_id));
		data.insert(data.end(), { 0x00, 0x00 }); // Check code
		break;
	default:
		// Anything else needs keys the card doesn't have (the broadcast isn't scrambled)
		torne_log.warning("B-CAS card: unhandled command %s", fmt::buf_to_hexstring(apdu.data(), apdu.size()));
		return_code = 0xa1fe;
		break;
	}

	torne_log.notice("B-CAS card command 0x%02x", ins);

	std::vector<u8> answer = { 0x00, static_cast<u8>(data.size() + 4), 0x00, 0x00, static_cast<u8>(return_code >> 8), static_cast<u8>(return_code) };
	answer.insert(answer.end(), data.begin(), data.end());
	answer.insert(answer.end(), { 0x90, 0x00 });
	return answer;
}

bool usb_device_torne::locked(u64 now) const
{
	return m_channel && m_search_time && now - m_search_time >= LOCK_TIME_US;
}

u16 usb_device_torne::demod_read(u16 reg, u64 now) const
{
	const bool lock = locked(now);

	switch (reg)
	{
	case DIB8000_VENDOR_ID: return 0x01b3; // DiBcom
	case DIB8000_DEVICE_ID: return 0x8002; // DiB8000
	case DIB8000_TUNER_DATA: return m_bridge_data;
	case DIB8000_TUNER_STATUS: return 0x01e0; // done, acknowledged
	case DIB8000_IRQ:
		if (!m_search_time) return 0x0130;
		if (now - m_search_time < SEARCH_TIME_US) return 0;
		return m_channel ? 0x0002 : 0x0001;
	case DIB8000_LOCK:
	case DIB8000_LOCK_STATUS:
		// Signal, FEC, equalizer and TMCC sync, lock
		return lock ? 0x313e : 0;
	case DIB8000_NOISE: return lock ? (1 << 6) : 0;     // 1
	case DIB8000_SIGNAL: return lock ? (1000 << 6) : 0; // 1000: C/N 30 dB
	case DIB8000_LEVEL: return lock ? (655 << 6 | (-18 & 0x3f)) : 0; // 655 * 2^-26: 50 dB
	case DIB8000_VITERBI:
	case DIB8000_VITERBI + 1:
	case DIB8000_VITERBI + 2:
		return lock ? 1 : 0;
	case DIB8000_AGC: return 0x4000;
	case DIB8000_POWER: return 0x0200;
	case DIB8000_POWER + 1: return 0x0000;
	default:
		break;
	}

	if (lock)
	{
		// Mode 3, guard interval 1/8, all 13 segments in layer A: 64-QAM, code rate 3/4
		switch (reg)
		{
		case DIB8000_TMCC_MODE: return 0x0032;
		case DIB8000_PARTIAL: return 0;
		case DIB8000_SOUND: return 0;
		case DIB8000_LAYER_MOD: return 3;
		case DIB8000_LAYER_CR: return 3;
		case DIB8000_LAYER_SEG: return 13;
		case DIB8000_LAYER_TI: return 2;
		case DIB8000_LAYER_MOD + 1:
		case DIB8000_LAYER_MOD + 2:
		case DIB8000_LAYER_CR + 1:
		case DIB8000_LAYER_CR + 2:
		case DIB8000_LAYER_SEG + 1:
		case DIB8000_LAYER_SEG + 2:
		case DIB8000_LAYER_TI + 1:
		case DIB8000_LAYER_TI + 2:
			return 0;
		default:
			break;
		}
	}

	const auto found = m_demod_regs.find(reg);
	return found != m_demod_regs.end() ? found->second : demod_default(reg);
}

void usb_device_torne::demod_write(u16 reg, u16 value, u64 now)
{
	const u16 old = demod_read(reg, now);
	m_demod_regs[reg] = value;

	switch (reg)
	{
	case DIB8000_RESTART:
		if (value != old)
		{
			// The autosearch restarts
			m_search_time = now;
		}
		break;
	case DIB8000_TUNER_DATA:
		m_bridge_fifo.push_back(value);
		break;
	case DIB8000_TUNER_CMD:
		bridge_command(value);
		break;
	default:
		break;
	}
}

void usb_device_torne::bridge_command(u16 cmd)
{
	// The FIFO holds two bytes per word. Bit 1: read, bits 3-2: bytes to write (the register, then the value)
	std::vector<u8> data;

	for (const u16 w : m_bridge_fifo)
	{
		data.push_back(static_cast<u8>(w >> 8));
		data.push_back(static_cast<u8>(w));
	}

	m_bridge_fifo.clear();

	if (cmd & 2)
	{
		m_bridge_data = tuner_read(m_tuner_pointer);
		torne_log.trace("Tuner read 0x%02x -> 0x%04x", m_tuner_pointer, m_bridge_data);
		return;
	}

	const u32 count = (cmd >> 2) & 3;

	if (count >= 1 && !data.empty())
	{
		m_tuner_pointer = data[0];
	}

	if (count >= 3 && data.size() >= 3)
	{
		tuner_write(data[0], static_cast<u16>(data[1] << 8 | data[2]));
	}
}

u16 usb_device_torne::tuner_read(u8 reg) const
{
	if (reg == 0x1d)
	{
		return tuner_default(reg);
	}

	const auto found = m_tuner_regs.find(reg);
	return found != m_tuner_regs.end() ? found->second : tuner_default(reg);
}

void usb_device_torne::tuner_write(u8 reg, u16 value)
{
	torne_log.trace("Tuner write 0x%02x = 0x%04x", reg, value);
	m_tuner_regs[reg] = value;

	if (reg == TUNER_LAST)
	{
		retune();
	}
}

void usb_device_torne::retune()
{
	// The PLL: steps of 3 MHz in the low band, 6 MHz in the high one, from 248.143 MHz
	const u32 band = tuner_read(TUNER_BAND) & 3;
	const u32 integer = tuner_read(TUNER_PLL_INT);
	const u32 fraction = tuner_read(TUNER_PLL_FRAC);
	u32 frequency = 0;

	if (band && integer)
	{
		const u64 step = 3000ull << (band - 1);
		frequency = static_cast<u32>(248143 + step * integer + step * fraction / 65280);
	}

	if (frequency == m_frequency_khz)
	{
		return;
	}

	m_frequency_khz = frequency;
	m_channel = frequency ? torne::find_channel(frequency) : nullptr;
	m_generator.reset();
	m_pending.clear();
	m_stream_start = get_timestamp();

	torne_log.notice("Tuned to %u kHz: %s", frequency, m_channel ? fmt::format("%s (UHF %u)", m_channel->name, m_channel->physical) : std::string("no signal"));
}

void usb_device_torne::control_transfer(u8 bmRequestType, u8 bRequest, u16 wValue, u16 wIndex, u16 wLength, u32 buf_size, u8* buf, UsbTransfer* transfer)
{
	if ((bmRequestType & LIBUSB_REQUEST_TYPE_VENDOR) != LIBUSB_REQUEST_TYPE_VENDOR)
	{
		usb_device_emulated::control_transfer(bmRequestType, bRequest, wValue, wIndex, wLength, buf_size, buf, transfer);
		return;
	}

	const u64 now = get_timestamp();
	transfer->fake = true;
	transfer->expected_count = buf_size;
	transfer->expected_result = HC_CC_NOERR;
	transfer->expected_time = now + 1'000;

	const bool in = bmRequestType & LIBUSB_ENDPOINT_IN;

	std::lock_guard lock(m_mutex);
	update(now);

	switch (bRequest)
	{
	case REQUEST_MEMORY:
	{
		const u32 addr = ((wValue >> 8) & 0xf) << 16 | wIndex;

		if (wValue & 0xff)
		{
			// GPIO: values and masks
			break;
		}

		if (in)
		{
			for (u32 i = 0; i < buf_size; i++)
			{
				const auto found = m_memory.find(addr + i);
				buf[i] = found != m_memory.end() ? found->second : 0;
			}
		}
		else
		{
			mem_write(addr, buf, buf_size, now);
		}
		break;
	}
	case REQUEST_API:
		if (!in && buf_size >= 6)
		{
			api_command(buf, now);
		}
		break;
	case REQUEST_I2C:
	{
		const u32 dev = wIndex >> 7;

		if (in && wValue == 15)
		{
			// Bus status: done, acknowledged
			if (buf_size >= 2)
			{
				buf[0] = 0x08;
				buf[1] = 0x08;
			}
			break;
		}

		if (dev != 0x90 && dev != 0x12)
		{
			torne_log.warning("I2C access to unknown device 0x%02x", dev);
			std::memset(buf, 0xff, in ? buf_size : 0);
			break;
		}

		if (in)
		{
			const u16 value = demod_read(m_demod_pointer, now);

			if (buf_size >= 2)
			{
				buf[0] = static_cast<u8>(value >> 8);
				buf[1] = static_cast<u8>(value);
			}
		}
		else if (buf_size >= 4)
		{
			demod_write(static_cast<u16>(buf[0] << 8 | buf[1]), static_cast<u16>(buf[2] << 8 | buf[3]), now);
		}
		else if (buf_size >= 2)
		{
			m_demod_pointer = static_cast<u16>(buf[0] << 8 | buf[1]);
		}
		break;
	}
	default:
		torne_log.warning("Unhandled vendor request 0x%02x (type=0x%02x, value=0x%04x, index=0x%04x, size=%d)", bRequest, bmRequestType, wValue, wIndex, buf_size);
		break;
	}
}

void usb_device_torne::stream(u32 buf_size, u8* buf, UsbTransfer* transfer, u64 now)
{
	if (!m_streaming || !locked(now))
	{
		complete(transfer, 0, now + 50'000);
		return;
	}

	if (!m_generator)
	{
		m_generator = std::make_unique<torne::stream_generator>(*m_channel);
		m_stream_start = now;
		m_generated_us = 0;
	}

	// The endpoint is a stream of bytes: fill the transfer, and complete it when the last of them would have arrived
	while (m_pending.size() < buf_size)
	{
		std::vector<u8> packets;
		m_generated_us += 5'000;
		m_generator->generate_until(m_generated_us, packets);

		for (usz i = 0; i + PACKET_SIZE <= packets.size(); i += PACKET_SIZE)
		{
			const u32 timestamp = static_cast<u32>(m_generated_us * 27) & 0x3fffffff;
			m_pending.insert(m_pending.end(), { static_cast<u8>(timestamp >> 24), static_cast<u8>(timestamp >> 16), static_cast<u8>(timestamp >> 8), static_cast<u8>(timestamp) });
			m_pending.insert(m_pending.end(), packets.begin() + i, packets.begin() + i + PACKET_SIZE);
		}
	}

	std::memcpy(buf, m_pending.data(), buf_size);
	m_pending.erase(m_pending.begin(), m_pending.begin() + buf_size);

	// Behind (nobody read for a while): catch up rather than send old data quickly
	if (m_stream_start + m_generated_us + 100'000 < now)
	{
		m_stream_start = now - m_generated_us;
	}

	complete(transfer, buf_size, std::max(now + 100, m_stream_start + m_generated_us));
}

void usb_device_torne::interrupt_transfer(u32 buf_size, u8* buf, u32 endpoint, UsbTransfer* transfer)
{
	const u64 now = get_timestamp();
	transfer->fake = true;
	transfer->expected_result = HC_CC_NOERR;
	transfer->expected_count = 0;
	transfer->expected_time = now + HOLD_US;

	std::lock_guard lock(m_mutex);
	update(now);

	switch (endpoint)
	{
	case 0x02:
		// Firmware: its contents don't matter
		complete(transfer, buf_size, now + 1'000);
		break;
	case 0x81:
		stream(buf_size, buf, transfer, now);
		break;
	case 0x83:
		// Held until there's a message
		m_intr_transfer = transfer;
		m_intr_buf = buf;
		m_intr_size = buf_size;
		m_intr_held.reset();
		deliver_messages(now);
		break;
	default:
		// The encoded stream: nothing
		complete(transfer, 0, now + 50'000);
		break;
	}
}
