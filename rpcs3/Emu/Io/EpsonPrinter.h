#pragma once

#include "Emu/Io/usb_device.h"
#include "Emu/Io/escpr_renderer.h"

#include <deque>
#include <mutex>
#include <string_view>
#include <vector>

// Epson photo printers with ESC/P-R, the language the printer driver of the PS3 needs:
// - PictureMate 2005, 4x6" only. The first PictureMate (2004) looks the same on the bus but only understands ESC/P2.
// - Stylus Photo RX580, up to A4 and with more kinds of paper. Only the printer of this multifunction device is emulated.
//
// The host talks IEEE 1284.4 ("D4") packets over two bulk endpoints, with a channel for the print data and one for commands.
// The printed pages are saved as pictures.
class usb_device_epson_printer : public usb_device_emulated
{
public:
	struct model;

	usb_device_epson_printer(const model& model, const std::array<u8, 7>& location);
	~usb_device_epson_printer();

	static std::shared_ptr<usb_device> make_picturemate(u32 controller_index, const std::array<u8, 7>& location);
	static std::shared_ptr<usb_device> make_rx580(u32 controller_index, const std::array<u8, 7>& location);
	static u16 get_num_emu_devices();

	bool open_device() override;
	void control_transfer(u8 bmRequestType, u8 bRequest, u16 wValue, u16 wIndex, u16 wLength, u32 buf_size, u8* buf, UsbTransfer* transfer) override;
	void interrupt_transfer(u32 buf_size, u8* buf, u32 endpoint, UsbTransfer* transfer) override;

private:
	void reset();
	void receive(const u8* data, usz size);
	usz parse_plain();
	usz parse_packet();

	void send_packet(u8 socket, u8 credit, const std::vector<u8>& payload);
	void transaction(const u8* data, usz size);
	void control_command(const u8* data, usz size);
	void send_control_replies();
	std::string get_status() const;

	const model& m_model;
	std::mutex m_mutex;
	escpr_renderer m_renderer;

	bool m_packet_mode = false;
	std::vector<u8> m_received;
	std::deque<std::vector<u8>> m_to_host;       // One entry per bulk transfer
	std::deque<std::string> m_control_replies;   // Waiting for credit
	u32 m_control_credit = 0;                    // Packets the host is ready to receive on the control channel
};
