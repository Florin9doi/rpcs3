#include "stdafx.h"
#include "PlayTV.h"
#include "Emu/Cell/lv2/sys_usbd.h"

LOG_CHANNEL(playtv_log, "PlayTV");

namespace
{
	// DiB0700 vendor requests
	enum : u8
	{
		REQUEST_SET_USB_XFER_LEN = 0x00,
		REQUEST_I2C_READ         = 0x02,
		REQUEST_I2C_WRITE        = 0x03,
		REQUEST_SET_CLOCK        = 0x0b,
		REQUEST_SET_GPIO         = 0x0c,
		REQUEST_ENABLE_VIDEO     = 0x0f,
		REQUEST_SET_I2C_PARAM    = 0x10,
		REQUEST_GET_VERSION      = 0x15,
	};

	constexpr u8 TUNER_I2C_ADDR = 0xc0;
	constexpr u8 EEPROM_I2C_ADDR = 0xa0;

	// Firmware version reply of a real tuner
	constexpr u8 firmware_version[16] = { 0x00, 0x00, 0x00, 0x66, 0x00, 0x00, 0x00, 0x11, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00 };

	// EEPROM of a real tuner: USB IDs and strings (SONY, SCEH-0036, dummy serial number)
	constexpr u8 eeprom_data[128] =
	{
		0xd0, 0x15, 0x14, 0x03, 0x00, 0x00, 0x01, 0x05, 0x04, 0x03, 0x09, 0x04, 0x0a, 0x03, 0x53, 0x4f,
		0x4e, 0x59, 0x14, 0x03, 0x53, 0x43, 0x45, 0x48, 0x2d, 0x30, 0x30, 0x33, 0x36, 0x16, 0x03, 0x58,
		0x59, 0x5a, 0x30, 0x30, 0x30, 0x41, 0x42, 0x43, 0x44, 0x02, 0x03, 0x02, 0x03, 0x14, 0x02, 0x07,
		0x6c, 0x34, 0x05, 0x37, 0x30, 0x30, 0x30, 0x50, 0x08, 0x18, 0x01, 0x50, 0x02, 0x00, 0x00, 0xff,
		0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
		0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
		0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
		0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xe0,
	};

	// DiB7000P registers
	enum : u16
	{
		DIB7000P_TPS          = 463,
		DIB7000P_SNR_NOISE    = 479,
		DIB7000P_SNR_SIGNAL   = 480,
		DIB7000P_BER_MSB      = 500,
		DIB7000P_BER_LSB      = 501,
		DIB7000P_UNC          = 506,
		DIB7000P_LOCK         = 509,
		DIB7000P_AGC          = 394,
		DIB7000P_VENDOR_ID    = 768,
		DIB7000P_DEVICE_ID    = 769,
		DIB7000P_I2C_GATE     = 1025,
		DIB7000P_PID_CTRL     = 235,
		DIB7000P_PID_FILTER   = 241, // 32 entries: 0x2000 | pid when enabled
		DIB7000P_IRQ          = 1284,
		DIB7000P_I2C_ADDRESS  = 1285,
	};

	// Values read from a real demodulator before anything was written to them
	u16 demod_default(u16 reg)
	{
		switch (reg)
		{
		case DIB7000P_VENDOR_ID: return 0x01b3; // DiBcom
		case DIB7000P_DEVICE_ID: return 0x4000; // DiB7000P
		case 908: return 0x3000;
		case 909: return 0x007a;
		case 1029: return 0x03ff;
		case 1285: return 0x0200;
		default: return 0;
		}
	}

	// Values read from a real tuner
	u16 tuner_default(u8 reg)
	{
		switch (reg)
		{
		case 0x19: return 0x00c6;
		case 0x1f: return 0x03e0;
		case 0x22: return 0xffa9;
		default: return 0;
		}
	}

	constexpr u64 LOCK_TIME_US = 300'000;
}

u16 usb_device_playtv::tuner::read(u8 reg) const
{
	const auto found = regs.find(reg);
	return found != regs.end() ? found->second : tuner_default(reg);
}

void usb_device_playtv::tuner::write(u8 reg, u16 value)
{
	regs[reg] = value;

	if (reg < 0x11 || reg > 0x13)
	{
		return;
	}

	// DiB0070 P1F/P1G: 2 * frequency = FBDiv * FREF + Rest, Rest scaled to 6528 / (FREF / 10)
	const u32 fbdiv = read(0x11);
	const u32 refdiv = read(0x12) & 0xff;
	const u32 rest = read(0x13);

	if (!refdiv || !fbdiv)
	{
		frequency_khz = 0;
		return;
	}

	const u32 fref = 12000 / refdiv;
	frequency_khz = static_cast<u32>((fbdiv * fref + static_cast<u64>(rest) * (fref / 10) / 6528) / 2);
}

bool usb_device_playtv::demod::locked() const
{
	return mux && usb_device::get_timestamp() - tuned_time >= LOCK_TIME_US;
}

u16 usb_device_playtv::demod::read(u16 reg) const
{
	switch (reg)
	{
	case DIB7000P_LOCK:
		// Signal, carrier, Viterbi, sync, lock and MPEG lock (vegas-rec needs bit 6 to accept the stream)
		return locked() ? 0xf178 : 0x4000;
	case DIB7000P_AGC:
		return locked() ? 0x3000 : 0xffff;
	case DIB7000P_TPS:
		// 64-QAM, 8K, code rate 2/3, guard interval 1/32
		return locked() ? 0x8140 : 0;
	case DIB7000P_SNR_NOISE:
		return locked() ? 0x0100 : 0;
	case DIB7000P_SNR_SIGNAL:
		return locked() ? 0x4000 : 0;
	case DIB7000P_BER_MSB:
	case DIB7000P_BER_LSB:
	case DIB7000P_UNC:
		return 0;
	case DIB7000P_IRQ:
		// Autosearch: done (2) or failed (1)
		return mux ? 0x0002 : 0x0001;
	default:
		break;
	}

	const auto found = regs.find(reg);
	return found != regs.end() ? found->second : demod_default(reg);
}

void usb_device_playtv::demod::write(u16 reg, u16 value)
{
	regs[reg] = value;
}

bool usb_device_playtv::demod::pid_wanted(u16 pid) const
{
	if (!(read(DIB7000P_PID_CTRL) & 0x10))
	{
		return true;
	}

	for (u16 i = 0; i < 32; i++)
	{
		const u16 entry = read(DIB7000P_PID_FILTER + i);

		if ((entry & 0x2000) && (entry & 0x1fff) == pid)
		{
			return true;
		}
	}

	return false;
}

void usb_device_playtv::demod::filter(const std::vector<u8>& packets)
{
	// The demodulator's hardware PID filter: only the PIDs PlayTV asked for reach the host
	for (usz i = 0; i + 188 <= packets.size(); i += 188)
	{
		const u16 pid = static_cast<u16>((packets[i + 1] & 0x1f) << 8 | packets[i + 2]);

		if (pid_wanted(pid))
		{
			pending.insert(pending.end(), packets.begin() + i, packets.begin() + i + 188);
		}
	}
}

void usb_device_playtv::demod::retune()
{
	const playtv::mux_info* new_mux = tun.frequency_khz ? playtv::find_mux(tun.frequency_khz) : nullptr;

	playtv_log.notice("Demod 0x%02x tuned to %u kHz: %s", i2c_addr, tun.frequency_khz, new_mux ? fmt::format("multiplex 0x%04x", new_mux->transport_stream_id) : std::string("no signal"));

	mux = new_mux;
	tuned_khz = tun.frequency_khz;
	tuned_time = usb_device::get_timestamp();
	generator.reset();
	pending.clear();
	stream_start = tuned_time;
}

usb_device_playtv::usb_device_playtv(const std::array<u8, 7>& location)
	: usb_device_emulated(location)
{
	device = UsbDescriptorNode(USB_DESCRIPTOR_DEVICE,
		UsbDeviceDescriptor {
			.bcdUSB             = 0x0200,
			.bDeviceClass       = 0x00,
			.bDeviceSubClass    = 0x00,
			.bDeviceProtocol    = 0x00,
			.bMaxPacketSize0    = 0x40,
			.idVendor           = 0x1415,
			.idProduct          = 0x0003,
			.bcdDevice          = 0x0100,
			.iManufacturer      = 0x01,
			.iProduct           = 0x02,
			.iSerialNumber      = 0x03,
			.bNumConfigurations = 0x01});
	auto& config0 = device.add_node(UsbDescriptorNode(USB_DESCRIPTOR_CONFIG,
		UsbDeviceConfiguration {
			.wTotalLength        = 0x002e,
			.bNumInterfaces      = 0x01,
			.bConfigurationValue = 0x01,
			.iConfiguration      = 0x00,
			.bmAttributes        = 0xa0,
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

	for (const u8 ep : { 0x01, 0x81, 0x82, 0x83 })
	{
		config0.add_node(UsbDescriptorNode(USB_DESCRIPTOR_ENDPOINT,
			UsbDeviceEndpoint {
				.bEndpointAddress = ep,
				.bmAttributes     = 0x02,
				.wMaxPacketSize   = 0x0200,
				.bInterval        = 0x01}));
	}

	add_string("SONY");
	add_string("SCEH-0036");
	add_string("XYZ000ABCD");
}

usb_device_playtv::~usb_device_playtv()
{
}

std::shared_ptr<usb_device> usb_device_playtv::make_instance(u32, const std::array<u8, 7>& location)
{
	return std::make_shared<usb_device_playtv>(location);
}

u16 usb_device_playtv::get_num_emu_devices()
{
	return 1;
}

usb_device_playtv::demod* usb_device_playtv::find_demod(u8 addr)
{
	for (demod& d : m_demods)
	{
		if (d.i2c_addr == addr)
		{
			return &d;
		}
	}

	return nullptr;
}

usb_device_playtv::demod* usb_device_playtv::gated_demod()
{
	for (demod& d : m_demods)
	{
		if ((d.read(DIB7000P_I2C_GATE) >> 8) == TUNER_I2C_ADDR)
		{
			return &d;
		}
	}

	return nullptr;
}

void usb_device_playtv::i2c_read(u8 addr, u8 reg_bytes, u16 reg, u8* buf, u32 size)
{
	std::memset(buf, 0xff, size);

	if (addr == EEPROM_I2C_ADDR)
	{
		const u32 offset = reg >> 8;

		for (u32 i = 0; i < size && offset + i < sizeof(eeprom_data); i++)
		{
			buf[i] = eeprom_data[offset + i];
		}

		return;
	}

	if (addr == (EEPROM_I2C_ADDR | 1))
	{
		if (size) buf[0] = 0xd0;
		return;
	}

	u16 value = 0xffff;

	if (addr == TUNER_I2C_ADDR)
	{
		if (demod* d = gated_demod())
		{
			value = d->tun.read(static_cast<u8>(reg_bytes == 1 ? reg >> 8 : reg));
		}
	}
	else if (demod* d = find_demod(addr))
	{
		value = d->read(reg);
	}
	else
	{
		playtv_log.trace("I2C read from unknown device 0x%02x (reg=0x%x)", addr, reg);
	}

	if (size >= 2)
	{
		buf[0] = static_cast<u8>(value >> 8);
		buf[1] = static_cast<u8>(value);
	}

	playtv_log.trace("I2C read 0x%02x reg=%d -> 0x%04x", addr, reg, value);
}

void usb_device_playtv::i2c_write(const u8* data, u32 size)
{
	if (size < 2)
	{
		return;
	}

	const u8 addr = data[1];

	if (addr == TUNER_I2C_ADDR)
	{
		if (size < 5)
		{
			return;
		}

		demod* d = gated_demod();

		if (!d)
		{
			playtv_log.warning("Tuner write with no I2C gate open");
			return;
		}

		const u8 reg = data[2];
		const u16 value = static_cast<u16>(data[3] << 8 | data[4]);
		d->tun.write(reg, value);

		// The PLL is programmed register by register (0x11 to 0x13), retune once the last one is written
		if (reg == 0x13 && d->tun.frequency_khz != d->tuned_khz)
		{
			d->retune();
		}

		return;
	}

	if (size < 6)
	{
		return;
	}

	const u16 reg = static_cast<u16>(data[2] << 8 | data[3]);
	const u16 value = static_cast<u16>(data[4] << 8 | data[5]);

	if (reg == DIB7000P_I2C_ADDRESS && (value & 2))
	{
		// I2C enumeration: the demodulator that answers at the default address takes the new one
		const u8 new_addr = static_cast<u8>((value >> 2) & 0xfe);
		demod* target = nullptr;

		if (addr == m_demods[0].i2c_addr && addr == m_demods[1].i2c_addr)
		{
			target = &m_demods[new_addr == 0x80 ? 0 : 1];
		}
		else
		{
			target = find_demod(addr);
		}

		if (target)
		{
			playtv_log.notice("Demod at 0x%02x moved to 0x%02x", target->i2c_addr, new_addr);
			target->i2c_addr = new_addr;
			target->write(reg, value);
		}

		return;
	}

	bool found = false;

	for (demod& d : m_demods)
	{
		if (d.i2c_addr == addr)
		{
			d.write(reg, value);
			found = true;
		}
	}

	if (!found)
	{
		playtv_log.warning("I2C write to unknown device 0x%02x (reg=%d, value=0x%04x)", addr, reg, value);
	}
}

void usb_device_playtv::control_transfer(u8 bmRequestType, u8 bRequest, u16 wValue, u16 wIndex, u16 wLength, u32 buf_size, u8* buf, UsbTransfer* transfer)
{
	if ((bmRequestType & LIBUSB_REQUEST_TYPE_VENDOR) != LIBUSB_REQUEST_TYPE_VENDOR)
	{
		usb_device_emulated::control_transfer(bmRequestType, bRequest, wValue, wIndex, wLength, buf_size, buf, transfer);
		return;
	}

	transfer->fake = true;
	transfer->expected_count = buf_size;
	transfer->expected_result = HC_CC_NOERR;
	transfer->expected_time = get_timestamp() + 1000;

	std::lock_guard lock(m_mutex);

	switch (bRequest)
	{
	case REQUEST_I2C_READ:
		i2c_read(static_cast<u8>(wValue), static_cast<u8>(wValue >> 8), wIndex, buf, buf_size);
		break;
	case REQUEST_I2C_WRITE:
		i2c_write(buf, buf_size);
		break;
	case REQUEST_ENABLE_VIDEO:
	{
		if (buf_size < 3)
		{
			break;
		}

		m_channel_state = buf[2] & 3;
		const bool on = (buf[1] >> 4) & 1;

		for (u32 i = 0; i < 2; i++)
		{
			demod& d = m_demods[i];
			const bool streaming = on && (m_channel_state & (1 << i));

			if (streaming && !d.streaming)
			{
				d.stream_start = get_timestamp();
				d.generator.reset();
				d.pending.clear();
			}

			d.streaming = streaming;
		}

		playtv_log.notice("Streaming: %s (channels=0x%x)", on ? "on" : "off", m_channel_state);
		break;
	}
	case REQUEST_GET_VERSION:
		std::memcpy(buf, firmware_version, std::min<u32>(buf_size, sizeof(firmware_version)));
		break;
	case REQUEST_SET_USB_XFER_LEN:
	case REQUEST_SET_CLOCK:
	case REQUEST_SET_GPIO:
	case REQUEST_SET_I2C_PARAM:
		break;
	default:
		playtv_log.warning("Unhandled vendor request 0x%02x (type=0x%02x, value=0x%04x, index=0x%04x, size=%d)", bRequest, bmRequestType, wValue, wIndex, buf_size);
		break;
	}
}

void usb_device_playtv::interrupt_transfer(u32 buf_size, u8* buf, u32 endpoint, UsbTransfer* transfer)
{
	transfer->fake = true;
	transfer->expected_result = HC_CC_NOERR;
	transfer->expected_count = 0;

	const u64 now = get_timestamp();

	if (endpoint != 0x82 && endpoint != 0x83)
	{
		// Remote control and command endpoints: nothing to report
		transfer->expected_time = now + 100'000;
		return;
	}

	std::lock_guard lock(m_mutex);

	demod& d = m_demods[endpoint - 0x82];

	if (!d.streaming || !d.locked())
	{
		transfer->expected_time = now + 10'000;
		return;
	}

	if (!d.generator)
	{
		d.generator = std::make_unique<playtv::stream_generator>(*d.mux);
		d.stream_start = now;
	}

	// Send the stream as it is due, a little ahead
	std::vector<u8> generated;
	d.generator->generate_until(now - d.stream_start + 20'000, generated);
	d.filter(generated);

	// Don't let it grow when nobody reads
	constexpr usz max_pending = 4 * 1024 * 1024;

	if (d.pending.size() > max_pending)
	{
		d.pending.erase(d.pending.begin(), d.pending.end() - max_pending);
	}

	const u32 count = static_cast<u32>(std::min<usz>(buf_size, d.pending.size()));
	std::memcpy(buf, d.pending.data(), count);
	d.pending.erase(d.pending.begin(), d.pending.begin() + count);

	transfer->expected_count = count;
	transfer->expected_time = now + (count ? 1'000 : 5'000);
}
