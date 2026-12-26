#pragma once

#include "emulated_pad_config.h"

enum class easportsactive_btn
{
	left_arm_x,
	left_arm_y,
	right_arm_x,
	right_arm_y,
	right_leg,
	run,
	jump,

	count
};

struct cfg_easa final : public emulated_pad_config<easportsactive_btn>
{
	cfg_easa(node* owner, const std::string& name) : emulated_pad_config(owner, name) {}

	cfg_pad_btn<easportsactive_btn> left_arm_x{this, "Left Arm X-Axis", easportsactive_btn::left_arm_x, pad_button::ls_x};
	cfg_pad_btn<easportsactive_btn> left_arm_y{this, "Left Arm Y-Axis", easportsactive_btn::left_arm_y, pad_button::ls_y};
	cfg_pad_btn<easportsactive_btn> right_arm_x{this, "Right Arm X-Axis", easportsactive_btn::right_arm_x, pad_button::rs_x};
	cfg_pad_btn<easportsactive_btn> right_arm_y{this, "Right Arm Y-Axis", easportsactive_btn::right_arm_y, pad_button::rs_y};
	cfg_pad_btn<easportsactive_btn> right_leg{this, "Raise Right Leg", easportsactive_btn::right_leg, pad_button::L2};
	cfg_pad_btn<easportsactive_btn> run{this, "Run", easportsactive_btn::run, pad_button::R2};
	cfg_pad_btn<easportsactive_btn> jump{this, "Jump", easportsactive_btn::jump, pad_button::R1};
};

struct cfg_easportsactive final : public emulated_pads_config<cfg_easa, 4>
{
	cfg_easportsactive() : emulated_pads_config<cfg_easa, 4>("easportsactive") {};
};

extern cfg_easportsactive g_cfg_easportsactive;
