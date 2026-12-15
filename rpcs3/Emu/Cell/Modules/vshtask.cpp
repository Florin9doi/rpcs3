#include "stdafx.h"
#include "Emu/Cell/PPUModule.h"
#include "Emu/Cell/lv2/sys_prx.h"
#include "Emu/Memory/vm_var.h"
#include "Emu/System.h"
#include "Emu/VFS.h"

LOG_CHANNEL(vshtask);

// vshtask is a VSH library, used by modules that the VSH loads into its own process.
// Since RPCS3 doesn't run the VSH alongside games, some of these modules are hosted in the game process instead.

error_code vshtask_A02D46E7(vm::cptr<char> arg1, vm::cptr<char> message)
{
	vshtask.todo("vshtask_A02D46E7(arg1=%s, message=%s)", arg1, message);
	return CELL_OK;
}

error_code vshtask_668E3C94(u32 arg1, vm::cptr<char> message)
{
	vshtask.todo("vshtask_668E3C94(arg1=0x%x, message=%s)", arg1, message);
	return CELL_OK;
}

namespace
{
	struct vsh_background_module_t
	{
		std::string_view title_id;
		std::string_view usrdir_path;
	};

	// Background modules that the VSH loads for specific titles (see game_ext_plugin.sprx)
	constexpr vsh_background_module_t s_vsh_background_modules[] =
	{
		// PlayTV: background recording service, owns the tuner and the IPC queue 0x8006050000000001
		{ "BCES00096", "vegas-rec.sprx" },
		{ "BCES00274", "vegas-rec.sprx" },
		{ "BCES00275", "vegas-rec.sprx" },
		{ "BCED00245", "vegas-rec.sprx" },
		{ "BCET00001", "vegas-rec.sprx" },
	};

	struct vsh_background_module_state
	{
		atomic_t<bool> started = false;
	};
}

// Load and start the VSH background module of the running title (if any), on the calling thread
void vsh_start_background_module(ppu_thread& ppu)
{
	const std::string title_id = Emu.GetTitleID();

	const auto found = std::find_if(std::begin(s_vsh_background_modules), std::end(s_vsh_background_modules), [&](const vsh_background_module_t& mod)
	{
		return mod.title_id == title_id;
	});

	if (found == std::end(s_vsh_background_modules))
	{
		return;
	}

	if (g_fxo->get<vsh_background_module_state>().started.exchange(true))
	{
		return;
	}

	const std::string path = fmt::format("/dev_hdd0/game/%s/USRDIR/%s", title_id, found->usrdir_path);

	if (!fs::is_file(vfs::get(path)))
	{
		vshtask.error("VSH background module not found: %s", path);
		return;
	}

	vshtask.notice("Loading VSH background module: %s", path);

	error_code id{};
	{
		const vm::var<char[]> _path = vm::make_str(path);
		id = _sys_prx_load_module(ppu, _path, 0, vm::null);
	}

	if (static_cast<s32>(id) < 0)
	{
		vshtask.error("Failed to load VSH background module %s: %s", path, id);
		return;
	}

	// Module arguments: title id, followed by fields filled by the module for the VSH
	const u32 argp = vm::alloc(0x100, vm::main);
	ensure(argp);
	std::memset(vm::base(argp), 0, 0x100);
	std::memcpy(vm::base(argp), title_id.data(), std::min<usz>(title_id.size(), 15));

	// Emulate the start sequence of liblv2.sprx (sys_prx_start_module)
	const vm::var<sys_prx_start_stop_module_option_t> opt;
	opt->size = sizeof(sys_prx_start_stop_module_option_t);
	opt->cmd = 1;

	if (error_code res = _sys_prx_start_module(ppu, id, 0, opt))
	{
		vshtask.error("Failed to start VSH background module %s: %s", path, res);
		return;
	}

	s32 result = 0;

	if (const u64 entry = opt->entry.addr(); entry != umax)
	{
		ppu.check_state();

		// Preserve the register context of the caller (this may be called from a syscall)
		const auto saved_gpr = std::to_array(ppu.gpr);
		const auto saved_fpr = std::to_array(ppu.fpr);
		const auto saved_vr = std::to_array(ppu.vr);
		const auto saved_cr = ppu.cr;
		const auto saved_ctr = ppu.ctr;
		const auto saved_xer = ppu.xer;

		result = vm::ptr<s32(u32, vm::ptr<void>)>(vm::cast(entry))(ppu, 0x28, vm::cast(argp));

		std::copy(saved_gpr.begin(), saved_gpr.end(), ppu.gpr);
		std::copy(saved_fpr.begin(), saved_fpr.end(), ppu.fpr);
		std::copy(saved_vr.begin(), saved_vr.end(), ppu.vr);
		ppu.cr = saved_cr;
		ppu.ctr = saved_ctr;
		ppu.xer = saved_xer;
	}

	opt->cmd = 2;
	opt->res = static_cast<u32>(result);

	if (error_code res = _sys_prx_start_module(ppu, id, 0, opt))
	{
		vshtask.error("VSH background module %s did not stay resident: %s", path, res);
		return;
	}

	vshtask.success("Started VSH background module: %s (id=0x%x)", path, static_cast<s32>(id));
}

DECLARE(ppu_module_manager::vshtask)("vshtask", []()
{
	REG_FNID(vshtask, 0xA02D46E7, vshtask_A02D46E7);
	REG_FNID(vshtask, 0x668E3C94, vshtask_668E3C94);
});
