#pragma once

#include "Emu/Io/usb_device.h"

// USB dongle of EA SPORTS Active 2, which receives the data of the left arm (with the heart rate monitor), right arm and right leg sensors
class usb_device_easportsactive : public usb_device_emulated
{
public:
	usb_device_easportsactive(u32 controller_index, const std::array<u8, 7>& location);
	~usb_device_easportsactive();

	static std::shared_ptr<usb_device> make_instance(u32 controller_index, const std::array<u8, 7>& location);
	static u16 get_num_emu_devices();

	void control_transfer(u8 bmRequestType, u8 bRequest, u16 wValue, u16 wIndex, u16 wLength, u32 buf_size, u8* buf, UsbTransfer* transfer) override;
	void interrupt_transfer(u32 buf_size, u8* buf, u32 endpoint, UsbTransfer* transfer) override;

private:
	// Angle of a limb in radians, which follows its target like a damped spring
	struct joint
	{
		f32 angle = 0.0f;
		f32 velocity = 0.0f;
		f32 acceleration = 0.0f;

		void update(f32 target, f32 dt);
	};

	struct limb
	{
		joint raise; // 0: hanging down, pi/2: horizontal to the front, pi: straight up
		joint side;  // 0: hanging down, pi/2: horizontal to the outside
	};

	struct input_state
	{
		f32 left_arm_x = 0.0f; // -1: left, 1: right
		f32 left_arm_y = 0.0f; // -1: up, 1: down
		f32 right_arm_x = 0.0f;
		f32 right_arm_y = 0.0f;
		f32 right_leg = 0.0f; // 0: down, 1: raised
		bool run = false;
		bool jump = false;
	};

	input_state read_input() const;
	void update_motion(const input_state& input, f32 dt);
	void write_sample(u8* dst, const limb& src, f32 length, f32 outside);

	u32 m_controller_index;
	limb m_left_arm{};
	limb m_right_arm{};
	limb m_right_leg{};
	u64 m_last_time = 0;
	f32 m_run_phase = 0.0f;
	f32 m_jump_time = -1.0f; // Seconds since the start of the jump, negative if there is none
	f32 m_body_load = 1.0f;  // Vertical load of the whole body in g
	f32 m_effort = 0.0f;     // Smoothed, 0 to 1
	bool m_jump_pressed = false;
};
