#pragma once

#include "Emu/Io/usb_device.h"
#include "Emu/Io/bjl_renderer.h"

#include <mutex>
#include <string>
#include <string_view>

// Canon inkjet printers with BJ raster, the language the printer driver of the PS3 uses over USB:
// - PIXMA MP610, up to A4. Only the printer of this multifunction device is emulated.
//
// The print data is sent as it is over a bulk endpoint, the status can be read from another one at any time.
// The printed pages are saved as pictures.
class usb_device_canon_printer : public usb_device_emulated
{
public:
	struct model;

	usb_device_canon_printer(const model& model, const std::array<u8, 7>& location);
	~usb_device_canon_printer();

	static std::shared_ptr<usb_device> make_mp610(u32 controller_index, const std::array<u8, 7>& location);
	static u16 get_num_emu_devices();

	bool open_device() override;
	void control_transfer(u8 bmRequestType, u8 bRequest, u16 wValue, u16 wIndex, u16 wLength, u32 buf_size, u8* buf, UsbTransfer* transfer) override;
	void interrupt_transfer(u32 buf_size, u8* buf, u32 endpoint, UsbTransfer* transfer) override;

private:
	std::string get_status() const;

	const model& m_model;
	std::mutex m_mutex;
	bjl_renderer m_renderer;
};
