#include "stdafx.h"
#include "EASportsActive.h"
#include "Emu/Io/easportsactive_config.h"
#include "Emu/Cell/lv2/sys_usbd.h"
#include "Input/pad_thread.h"

#include <cmath>
#include <numbers>

LOG_CHANNEL(easportsactive_log, "EASportsActive");

template <>
void fmt_class_string<easportsactive_btn>::format(std::string& out, u64 arg)
{
	format_enum(out, arg, [](easportsactive_btn value)
	{
		switch (value)
		{
		case easportsactive_btn::left_arm_x: return "Left Arm X-Axis";
		case easportsactive_btn::left_arm_y: return "Left Arm Y-Axis";
		case easportsactive_btn::right_arm_x: return "Right Arm X-Axis";
		case easportsactive_btn::right_arm_y: return "Right Arm Y-Axis";
		case easportsactive_btn::right_leg: return "Raise Right Leg";
		case easportsactive_btn::run: return "Run";
		case easportsactive_btn::jump: return "Jump";
		case easportsactive_btn::count: return "Count";
		}

		return unknown;
	});
}

// Each sensor has three samples per report, oldest first. A sample has the bytes y, x, z with 64 units per g.
// x and z are inverted, 0x80 is 0 g.
constexpr u32 samples_per_report = 3;

struct EASportsActive_data
{
	u8 left_arm[samples_per_report][3];
	u8 right_leg[samples_per_report][3];
	u8 right_arm[samples_per_report][3];
	u8 heart_rate; // Beats per minute
	u8 heart_rate_status;
	u8 arm_status;
	u8 leg_status;
};

static_assert(sizeof(EASportsActive_data) == 31);

enum : u8
{
	// heart_rate_status
	HEART_RATE_VALID     = 0x04,
	HEART_RATE_NO_SIGNAL = 0x08,

	// arm_status
	RIGHT_ARM_LOW_BATTERY = 0x02,
	RIGHT_ARM_CONNECTED   = 0x04,
	LEFT_ARM_LOW_BATTERY  = 0x10,
	LEFT_ARM_CONNECTED    = 0x20, // Also for the heart rate monitor

	// leg_status
	RIGHT_LEG_LOW_BATTERY = 0x10,
	RIGHT_LEG_CONNECTED   = 0x20,
};

constexpr u64 report_interval_us = 16'000; // bInterval
constexpr f32 pi = std::numbers::pi_v<f32>;
constexpr f32 gravity = 9.81f;   // m/s^2
constexpr f32 arm_length = 0.5f; // Distance of the sensor to the joint in m
constexpr f32 leg_length = 0.35f;

usb_device_easportsactive::usb_device_easportsactive(u32 controller_index, const std::array<u8, 7>& location)
	: usb_device_emulated(location)
	, m_controller_index(controller_index)
{
	// Taken from the Wii version, apart from the product ID
	device = UsbDescriptorNode(USB_DESCRIPTOR_DEVICE,
		UsbDeviceDescriptor {
			.bcdUSB             = 0x0110,
			.bDeviceClass       = 0x00,
			.bDeviceSubClass    = 0x00,
			.bDeviceProtocol    = 0x00,
			.bMaxPacketSize0    = 0x08,
			.idVendor           = 0x21a4,
			.idProduct          = 0xac27,
			.bcdDevice          = 0x0300,
			.iManufacturer      = 0x01,
			.iProduct           = 0x02,
			.iSerialNumber      = 0x03,
			.bNumConfigurations = 0x01});
	auto& config0 = device.add_node(UsbDescriptorNode(USB_DESCRIPTOR_CONFIG,
		UsbDeviceConfiguration {
			.wTotalLength        = 0x0022,
			.bNumInterfaces      = 0x01,
			.bConfigurationValue = 0x01,
			.iConfiguration      = 0x00,
			.bmAttributes        = 0x80,
			.bMaxPower           = 0x32}));
	config0.add_node(UsbDescriptorNode(USB_DESCRIPTOR_INTERFACE,
		UsbDeviceInterface {
			.bInterfaceNumber   = 0x00,
			.bAlternateSetting  = 0x00,
			.bNumEndpoints      = 0x01,
			.bInterfaceClass    = 0x03,
			.bInterfaceSubClass = 0x00,
			.bInterfaceProtocol = 0x00,
			.iInterface         = 0x00}));
	config0.add_node(UsbDescriptorNode(USB_DESCRIPTOR_HID,
		UsbDeviceHID {
			.bcdHID            = 0x0111,
			.bCountryCode      = 0x00,
			.bNumDescriptors   = 0x01,
			.bDescriptorType   = 0x22,
			.wDescriptorLength = 0x0064}));
	config0.add_node(UsbDescriptorNode(USB_DESCRIPTOR_ENDPOINT,
		UsbDeviceEndpoint {
			.bEndpointAddress = 0x81,
			.bmAttributes     = 0x03,
			.wMaxPacketSize   = 0x0010,
			.bInterval        = 0x10}));

	add_string("Electronic Arts Inc.");
	add_string("EA SPORTS Active(tm) (c) 2010 Electronic Arts Inc.");
	add_string("00000001");
}

usb_device_easportsactive::~usb_device_easportsactive()
{
}

std::shared_ptr<usb_device> usb_device_easportsactive::make_instance(u32 controller_index, const std::array<u8, 7>& location)
{
	return std::make_shared<usb_device_easportsactive>(controller_index, location);
}

u16 usb_device_easportsactive::get_num_emu_devices()
{
	return 1;
}

void usb_device_easportsactive::control_transfer(u8 bmRequestType, u8 bRequest, u16 wValue, u16 wIndex, u16 wLength, u32 buf_size, u8* buf, UsbTransfer* transfer)
{
	transfer->fake            = true;
	transfer->expected_count  = buf_size;
	transfer->expected_result = HC_CC_NOERR;
	transfer->expected_time   = get_timestamp() + 100;

	switch (bmRequestType)
	{
	case 0U /*silences warning*/ | LIBUSB_ENDPOINT_OUT | LIBUSB_REQUEST_TYPE_CLASS | LIBUSB_RECIPIENT_INTERFACE: // 0x21
		switch (bRequest)
		{
		case 0x09: // SET_REPORT
			// Sent once and after each change of the second byte. First byte: 0x7c for player 1, 0x14 for player 2.
			// Second byte: filter mode of the heart rate monitor, bit 7 is set while the game waits for new sensors.
			// The emulated sensors are always connected.
			if (buf_size >= 2)
			{
				easportsactive_log.trace("Player: 0x%02x, heart rate filter: %d, binding: %d", buf[0], buf[1] & 0x7f, buf[1] >> 7);
			}
			break;
		default:
			easportsactive_log.error("Unhandled Request: 0x%02X/0x%02X", bmRequestType, bRequest);
			break;
		}
		break;
	default:
		usb_device_emulated::control_transfer(bmRequestType, bRequest, wValue, wIndex, wLength, buf_size, buf, transfer);
		break;
	}
}

extern bool is_input_allowed();

usb_device_easportsactive::input_state usb_device_easportsactive::read_input() const
{
	input_state input{};

	if (!is_input_allowed())
	{
		return input;
	}

	if (m_controller_index >= g_cfg_easportsactive.players.size())
	{
		easportsactive_log.warning("EA SPORTS Active 2 dongles are only supported for Player1 to Player%d", g_cfg_easportsactive.players.size());
		return input;
	}

	std::lock_guard lock(pad::g_pad_mutex);
	const auto gamepad_handler = pad::get_pad_thread();
	const auto& pads = gamepad_handler->GetPads();
	const auto& pad = ::at32(pads, m_controller_index);

	if (!pad->is_connected() || pad->is_copilot())
	{
		return input;
	}

	const auto& cfg = ::at32(g_cfg_easportsactive.players, m_controller_index);
	cfg->handle_input(pad, true, [&input](const auto& in, bool& /*abort*/)
	{
		const f32 value = in.to_8bit() / 255.0f;
		const f32 axis = std::clamp((in.to_8bit() - 128) / 127.0f, -1.0f, 1.0f);

		switch (in.btn)
		{
		case easportsactive_btn::left_arm_x: input.left_arm_x = axis; break;
		case easportsactive_btn::left_arm_y: input.left_arm_y = axis; break;
		case easportsactive_btn::right_arm_x: input.right_arm_x = axis; break;
		case easportsactive_btn::right_arm_y: input.right_arm_y = axis; break;
		case easportsactive_btn::right_leg: input.right_leg = value; break;
		case easportsactive_btn::run: input.run = in.pressed; break;
		case easportsactive_btn::jump: input.jump = in.pressed; break;
		case easportsactive_btn::count: break;
		}
	});

	return input;
}

void usb_device_easportsactive::joint::update(f32 target, f32 dt)
{
	constexpr f32 stiffness = 12.0f; // rad/s

	// Critically damped, the implicit step is stable for any dt
	const f32 old_velocity = velocity;
	const f32 k = stiffness * dt;
	velocity = (velocity + stiffness * k * (target - angle)) / ((1.0f + k) * (1.0f + k));
	angle += velocity * dt;
	acceleration = (velocity - old_velocity) / dt;
}

void usb_device_easportsactive::update_motion(const input_state& input, f32 dt)
{
	// Up raises the limb to the front and further above the head, down moves it slightly to the back
	const auto raise_target = [](f32 y) { return y < 0.0f ? -y * pi : -y * pi / 4; };

	f32 left_arm = raise_target(input.left_arm_y);
	f32 right_arm = raise_target(input.right_arm_y);
	f32 right_leg = input.right_leg * pi / 2;

	m_body_load = 1.0f;

	if (input.run)
	{
		constexpr f32 strides_per_second = 1.4f;
		m_run_phase = std::fmod(m_run_phase + strides_per_second * 2 * pi * dt, 2 * pi);

		const f32 swing = std::sin(m_run_phase);
		left_arm += 0.6f + 0.6f * swing;
		right_arm += 0.6f - 0.6f * swing;
		right_leg += 0.4f + 0.5f * swing;

		// Two steps per stride
		m_body_load += 0.6f * std::sin(2 * m_run_phase);
	}
	else
	{
		m_run_phase = 0.0f;
	}

	if (input.jump && !m_jump_pressed && m_jump_time < 0.0f)
	{
		m_jump_time = 0.0f;
	}

	m_jump_pressed = input.jump;

	if (m_jump_time >= 0.0f)
	{
		// Push off, free fall, landing
		if (m_jump_time < 0.15f)
			m_body_load = 1.9f;
		else if (m_jump_time < 0.45f)
			m_body_load = 0.0f;
		else if (m_jump_time < 0.6f)
			m_body_load = 1.9f;

		m_jump_time += dt;

		if (m_jump_time >= 0.6f)
			m_jump_time = -1.0f;
	}

	m_left_arm.raise.update(left_arm, dt);
	m_left_arm.side.update(-input.left_arm_x * pi / 2, dt);
	m_right_arm.raise.update(right_arm, dt);
	m_right_arm.side.update(input.right_arm_x * pi / 2, dt);
	m_right_leg.raise.update(right_leg, dt);

	// The heart rate follows the movement within about 15 seconds
	const f32 movement = std::abs(m_left_arm.raise.velocity) + std::abs(m_left_arm.side.velocity) + std::abs(m_right_arm.raise.velocity) +
		std::abs(m_right_arm.side.velocity) + std::abs(m_right_leg.raise.velocity) + 5.0f * std::abs(m_body_load - 1.0f);
	m_effort += (std::min(movement / 10.0f, 1.0f) - m_effort) * std::min(dt / 15.0f, 1.0f);
}

void usb_device_easportsactive::write_sample(u8* dst, const limb& src, f32 length, f32 outside)
{
	// z points from the joint along the limb: (0, 0, -1) while it hangs down, (0, 1, 0) if it is horizontal to the front.
	// x is mirrored between the arms: raising an arm to the outside gives positive values on the left and negative ones on the right.
	const f32 raise = src.raise.angle;
	const f32 side = src.side.angle;
	const f32 centripetal = src.raise.velocity * src.raise.velocity + src.side.velocity * src.side.velocity;

	const f32 x = outside * (std::sin(side) * std::cos(raise) * m_body_load + src.side.acceleration * length / gravity);
	const f32 y = std::sin(raise) * m_body_load + src.raise.acceleration * length / gravity;
	const f32 z = -std::cos(side) * std::cos(raise) * m_body_load - centripetal * length / gravity;

	const auto to_raw = [](f32 g) { return static_cast<u8>(std::clamp(std::round(128.0f + g * 64.0f), 0.0f, 255.0f)); };

	dst[0] = to_raw(y);
	dst[1] = to_raw(-x);
	dst[2] = to_raw(-z);
}

void usb_device_easportsactive::interrupt_transfer(u32 buf_size, u8* buf, u32 /*endpoint*/, UsbTransfer* transfer)
{
	const u64 now = get_timestamp();

	transfer->fake            = true;
	transfer->expected_count  = std::min<u32>(buf_size, sizeof(EASportsActive_data));
	transfer->expected_result = HC_CC_NOERR;
	transfer->expected_time   = now + report_interval_us;

	// Do not catch up after a pause
	const u64 elapsed = m_last_time ? std::clamp<u64>(now - m_last_time, 1'000, 100'000) : report_interval_us;
	const f32 dt = elapsed / 1'000'000.0f / samples_per_report;
	m_last_time = now;

	const input_state input = read_input();
	EASportsActive_data data{};

	for (u32 i = 0; i < samples_per_report; i++)
	{
		update_motion(input, dt);
		write_sample(data.left_arm[i], m_left_arm, arm_length, 1.0f);
		write_sample(data.right_arm[i], m_right_arm, arm_length, -1.0f);
		write_sample(data.right_leg[i], m_right_leg, leg_length, -1.0f);
	}

	data.heart_rate = static_cast<u8>(75.0f + 95.0f * m_effort);
	data.heart_rate_status = HEART_RATE_VALID;
	data.arm_status = LEFT_ARM_CONNECTED | RIGHT_ARM_CONNECTED;
	data.leg_status = RIGHT_LEG_CONNECTED;

	std::memcpy(buf, &data, transfer->expected_count);
}
