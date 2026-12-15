#include "stdafx.h"
#include "Emu/Cell/PPUModule.h"
#include "Emu/Cell/lv2/sys_prx.h"
#include "Emu/IdManager.h"
#include "Emu/Memory/vm_var.h"
#include "Emu/System.h"
#include "Emu/VFS.h"

LOG_CHANNEL(vshtask);

// vshtask is a VSH library, used by modules that the VSH loads into its own process.
// Since RPCS3 doesn't run the VSH alongside games, some of these modules are hosted in the game process instead.

error_code vshtask_A02D46E7(vm::cptr<char> title_id, u32 arg2)
{
	vshtask.todo("vshtask_A02D46E7(title_id=%s, arg2=0x%x)", title_id, arg2);
	return CELL_OK;
}

error_code vshtask_668E3C94(vm::cptr<char> title_id, u32 arg2)
{
	vshtask.todo("vshtask_668E3C94(title_id=%s, arg2=0x%x)", title_id, arg2);
	return CELL_OK;
}

error_code vshtask_166551C5(vm::cptr<char> title_id)
{
	vshtask.todo("vshtask_166551C5(title_id=%s)", title_id);
	return CELL_OK;
}

error_code vshtask_8D03E0FD(vm::cptr<char> title_id)
{
	vshtask.todo("vshtask_8D03E0FD(title_id=%s)", title_id);
	return CELL_OK;
}

namespace
{
	enum class vsh_background_trigger
	{
		usbd_shared_memory, // The game allocated USB shared memory (sys_usbd_allocate_shared_memory)
		ipc_connect,        // The game tried to connect to the IPC event queue owned by the module
	};

	struct vsh_background_module_t
	{
		std::string_view title_id;
		std::string_view paths[2]; // Relative to USRDIR, by order of preference
		vsh_background_trigger trigger;
		u64 ipc_key; // IPC event queue created by the module
	};

	// Background modules that the VSH loads for specific titles (see game_ext_plugin.sprx)
	constexpr vsh_background_module_t s_vsh_background_modules[] =
	{
		// PlayTV: background recording service (vegas-rec.sprx), maps the game's USB shared memory
		{ "BCES00096", { "vegas-rec.sprx" }, vsh_background_trigger::usbd_shared_memory, 0x8006050000000001 },
		{ "BCES00274", { "vegas-rec.sprx" }, vsh_background_trigger::usbd_shared_memory, 0x8006050000000001 },
		{ "BCES00275", { "vegas-rec.sprx" }, vsh_background_trigger::usbd_shared_memory, 0x8006050000000001 },
		{ "BCED00245", { "vegas-rec.sprx" }, vsh_background_trigger::usbd_shared_memory, 0x8006050000000001 },
		{ "BCET00001", { "vegas-rec.sprx" }, vsh_background_trigger::usbd_shared_memory, 0x8006050000000001 },

		// torne: recording server (PvrRecSvr.sprx, "rec_module"), the game ships it in v320/ and may copy it to USRDIR
		{ "BCJB95006", { "PvrRecSvr.sprx", "v320/PvrRecSvr.sprx" }, vsh_background_trigger::ipc_connect, 0x11110005 },
	};

	struct vsh_background_module_state
	{
		atomic_t<bool> started = false;
		atomic_t<u64> code_range = 0; // Address (high) and size (low) of the code segment of the started module
	};

	const vsh_background_module_t* find_background_module(const std::string& title_id)
	{
		for (const auto& mod : s_vsh_background_modules)
		{
			if (mod.title_id == title_id)
			{
				return &mod;
			}
		}

		return nullptr;
	}

	// Load and start a VSH background module on the calling thread
	bool start_background_module(ppu_thread& ppu, const vsh_background_module_t& mod, const std::string& title_id)
	{
		if (g_fxo->get<vsh_background_module_state>().started.exchange(true))
		{
			return false;
		}

		std::string path;

		for (std::string_view rel : mod.paths)
		{
			if (rel.empty())
			{
				continue;
			}

			const std::string candidate = fmt::format("/dev_hdd0/game/%s/USRDIR/%s", title_id, rel);

			if (fs::is_file(vfs::get(candidate)))
			{
				path = candidate;
				break;
			}
		}

		if (path.empty())
		{
			vshtask.error("VSH background module of %s not found (%s)", title_id, mod.paths[0]);
			return false;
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
			return false;
		}

		if (const auto prx = idm::get_unlocked<lv2_obj, lv2_prx>(static_cast<s32>(id)); prx && !prx->segs.empty())
		{
			g_fxo->get<vsh_background_module_state>().code_range = u64{prx->segs[0].addr} << 32 | prx->segs[0].size;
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
			return false;
		}

		s32 result = 0;

		if (const u64 entry = opt->entry.addr(); entry != umax)
		{
			ppu.check_state();

			// Preserve the register context of the caller (this is called from syscalls)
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
			return false;
		}

		vshtask.success("Started VSH background module: %s (id=0x%x)", path, static_cast<s32>(id));
		return true;
	}
}

// Returns true if the current syscall was issued by the code of a hosted VSH background module
bool vsh_is_background_module_caller(ppu_thread& ppu)
{
	const u64 range = g_fxo->get<vsh_background_module_state>().code_range;

	if (!range)
	{
		return false;
	}

	const u32 addr = static_cast<u32>(range >> 32);
	const u32 size = static_cast<u32>(range);
	return ppu.cia >= addr && ppu.cia - addr < size;
}

// Called when the game allocates USB shared memory
void vsh_start_background_module(ppu_thread& ppu)
{
	const std::string title_id = Emu.GetTitleID();

	if (const auto mod = find_background_module(title_id); mod && mod->trigger == vsh_background_trigger::usbd_shared_memory)
	{
		start_background_module(ppu, *mod, title_id);
	}
}

// Called when the game fails to connect to an IPC event queue, returns true if a module providing it was started
bool vsh_start_background_module_for_ipc(ppu_thread& ppu, u64 ipc_key)
{
	const std::string title_id = Emu.GetTitleID();

	if (const auto mod = find_background_module(title_id); mod && mod->trigger == vsh_background_trigger::ipc_connect && mod->ipc_key == ipc_key)
	{
		return start_background_module(ppu, *mod, title_id);
	}

	return false;
}

DECLARE(ppu_module_manager::vshtask)("vshtask", []()
{
	REG_FNID(vshtask, 0xA02D46E7, vshtask_A02D46E7);
	REG_FNID(vshtask, 0x668E3C94, vshtask_668E3C94);
	REG_FNID(vshtask, 0x166551C5, vshtask_166551C5);
	REG_FNID(vshtask, 0x8D03E0FD, vshtask_8D03E0FD);
});
