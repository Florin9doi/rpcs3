#pragma once

#include "Emu/Io/usb_device.h"
#include "Emu/Io/playtv_broadcast.h"

#include <map>
#include <memory>
#include <mutex>
#include <vector>

// PlayTV tuner (SCEH-0036): a DiBcom STK7070PD design, a DiB0700 USB bridge with two DiB7000P DVB-T
// demodulators, each with a DiB0070 tuner behind its I2C gate. Receives a synthetic broadcast (playtv_broadcast.h).
class usb_device_playtv : public usb_device_emulated
{
public:
	usb_device_playtv(const std::array<u8, 7>& location);
	~usb_device_playtv();

	static std::shared_ptr<usb_device> make_instance(u32 controller_index, const std::array<u8, 7>& location);
	static u16 get_num_emu_devices();

	void control_transfer(u8 bmRequestType, u8 bRequest, u16 wValue, u16 wIndex, u16 wLength, u32 buf_size, u8* buf, UsbTransfer* transfer) override;
	void interrupt_transfer(u32 buf_size, u8* buf, u32 endpoint, UsbTransfer* transfer) override;

private:
	struct tuner
	{
		std::map<u8, u16> regs;
		u32 frequency_khz = 0;

		u16 read(u8 reg) const;
		void write(u8 reg, u16 value);
	};

	struct demod
	{
		u8 i2c_addr = 0x12;
		std::map<u16, u16> regs;
		tuner tun;

		// Reception
		const playtv::mux_info* mux = nullptr;
		u32 tuned_khz = 0;
		u64 tuned_time = 0;
		bool streaming = false;
		u64 stream_start = 0;
		std::unique_ptr<playtv::stream_generator> generator;
		std::vector<u8> pending;

		bool locked() const;
		bool pid_wanted(u16 pid) const;
		void filter(const std::vector<u8>& packets);
		u16 read(u16 reg) const;
		void write(u16 reg, u16 value);
		void retune();
	};

	demod* find_demod(u8 addr);
	demod* gated_demod();
	void i2c_read(u8 addr, u8 reg_bytes, u16 reg, u8* buf, u32 size);
	void i2c_write(const u8* data, u32 size);

	std::mutex m_mutex;
	demod m_demods[2];
	u8 m_channel_state = 0;
};
