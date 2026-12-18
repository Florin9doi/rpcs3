#pragma once

#include "Emu/Io/usb_device.h"
#include "Emu/Io/torne_broadcast.h"

#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <array>
#include <vector>

// torne tuner (CECH-ZD1): a Fujitsu MB86H47 (USB bridge and AV processor, which also reads the B-CAS card) with a DiBcom
// DiB8000 ISDB-T demodulator and a DiB0090 tuner behind the demodulator's I2C master. Receives a synthetic broadcast
// (torne_broadcast.h).
class usb_device_torne : public usb_device_emulated
{
public:
	usb_device_torne(const std::array<u8, 7>& location);
	~usb_device_torne();

	static std::shared_ptr<usb_device> make_instance(u32 controller_index, const std::array<u8, 7>& location);
	static u16 get_num_emu_devices();

	void control_transfer(u8 bmRequestType, u8 bRequest, u16 wValue, u16 wIndex, u16 wLength, u32 buf_size, u8* buf, UsbTransfer* transfer) override;
	void interrupt_transfer(u32 buf_size, u8* buf, u32 endpoint, UsbTransfer* transfer) override;

private:
	// A change of the MB86H47's state the host is told about with an interrupt
	struct event
	{
		u64 time;
		u16 irq;
		std::function<void()> action;
	};

	// A message on the interrupt endpoint
	struct message
	{
		u64 time;
		std::vector<u8> data;
	};

	void update(u64 now);
	void schedule(u64 time, u16 irq, std::function<void()> action);
	void send_message(u64 time, std::vector<u8> data);
	void deliver_messages(u64 now);

	u16 read16(u32 addr) const;
	void write16(u32 addr, u16 value);
	void set_state(u16 state);
	void set_card_status(u16 status);
	void mem_write(u32 addr, const u8* data, u32 size, u64 now);

	void api_command(const u8* data, u64 now);
	void seqcom(u64 now);
	bool derive_session_key(const u8* host_hash);
	void card_command(u16 size, u64 now);
	std::vector<u8> card_answer(const std::vector<u8>& apdu);

	u16 demod_read(u16 reg, u64 now) const;
	void demod_write(u16 reg, u16 value, u64 now);
	void bridge_command(u16 cmd);
	u16 tuner_read(u8 reg) const;
	void tuner_write(u8 reg, u16 value);
	void retune();
	bool locked(u64 now) const;

	void stream(u32 buf_size, u8* buf, UsbTransfer* transfer, u64 now);

	std::mutex m_mutex;

	// MB86H47
	std::map<u32, u8> m_memory;
	u16 m_irq_pending = 0;
	std::vector<event> m_events;
	std::deque<message> m_messages;
	UsbTransfer* m_intr_transfer = nullptr;
	u8* m_intr_buf = nullptr;
	u32 m_intr_size = 0;
	std::optional<message> m_intr_held; // The message the interrupt transfer completes with, not delivered yet

	// Authentication: the challenge sent to the host, and the session key the card's traffic is encrypted with
	std::array<u8, 32> m_challenge{};
	std::array<u8, 16> m_session_key{};
	bool m_session_key_valid = false;

	// DiB8000 and DiB0090
	std::map<u16, u16> m_demod_regs;
	u16 m_demod_pointer = 0;
	std::vector<u16> m_bridge_fifo;
	u16 m_bridge_data = 0;
	std::map<u8, u16> m_tuner_regs;
	u8 m_tuner_pointer = 0;
	u64 m_search_time = 0;

	// Reception
	const torne::channel_info* m_channel = nullptr;
	u32 m_frequency_khz = 0;
	bool m_streaming = false;
	u64 m_stream_start = 0;
	u64 m_generated_us = 0;
	std::unique_ptr<torne::stream_generator> m_generator;
	std::vector<u8> m_pending;
};
