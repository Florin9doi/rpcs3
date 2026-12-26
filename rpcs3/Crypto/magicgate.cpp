#include "stdafx.h"
#include "magicgate.h"

#include "Utilities/StrUtil.h"

#include <algorithm>
#include <charconv>
#include <map>
#include <span>

// wolfssl uses old-style casts which break clang builds
#ifdef __clang__
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wold-style-cast"
#pragma clang diagnostic ignored "-Wextern-c-compat"
#pragma clang diagnostic ignored "-Wunknown-warning-option"
#pragma clang diagnostic ignored "-Wunsafe-buffer-usage"
#endif

#include <wolfssl/wolfcrypt/des3.h>

#ifdef __clang__
#pragma clang diagnostic pop
#endif

namespace magicgate
{
	static bool des3_cbc(block& out, const block& in, const key& k, const block& iv, bool encrypt)
	{
		// Two-key 3DES: K1, K2, K1
		std::array<u8, 24> k3;
		std::copy_n(k.begin(), 16, k3.begin());
		std::copy_n(k.begin(), 8, k3.begin() + 16);

		Des3 des{};

		if (wc_Des3Init(&des, nullptr, INVALID_DEVID) != 0)
		{
			return false;
		}

		bool ok = wc_Des3_SetKey(&des, k3.data(), iv.data(), encrypt ? DES_ENCRYPTION : DES_DECRYPTION) == 0;

		if (ok)
		{
			ok = (encrypt ? wc_Des3_CbcEncrypt(&des, out.data(), in.data(), 8) : wc_Des3_CbcDecrypt(&des, out.data(), in.data(), 8)) == 0;
		}

		wc_Des3Free(&des);
		return ok;
	}

	std::string card_keys::parse(const std::string& ini)
	{
		std::map<std::string, std::map<std::string, std::string>> sections;
		std::string section;

		for (const std::string& raw_line : fmt::split(ini, {"\n"}))
		{
			const std::string line = fmt::trim(raw_line, " \t\r");

			if (line.empty() || line[0] == '#' || line[0] == ';')
			{
				continue;
			}

			if (line.front() == '[' && line.back() == ']')
			{
				section = line.substr(1, line.size() - 2);
				continue;
			}

			if (const usz pos = line.find('='); pos != umax)
			{
				sections[section][fmt::trim(line.substr(0, pos))] = fmt::trim(line.substr(pos + 1));
			}
		}

		const std::string selected = sections["ps3mca"]["mgkey"];

		if (!selected.empty() && !sections.contains(selected))
		{
			return fmt::format("section [%s] not found", selected);
		}

		const auto read = [&](std::span<u8> out, const std::string& name, const std::string& alt_name) -> std::string
		{
			for (const auto& [section_name, values] : sections)
			{
				if (!selected.empty() && section_name != selected)
				{
					continue;
				}

				auto found = values.find(name);

				if (found == values.end())
				{
					found = values.find(alt_name);
				}

				if (found == values.end())
				{
					continue;
				}

				// Never print the value
				const std::string& hex = found->second;

				if (hex.size() != out.size() * 2)
				{
					return fmt::format("%s must have %d hex digits", found->first, out.size() * 2);
				}

				for (usz i = 0; i < out.size(); i++)
				{
					const char* first = hex.data() + i * 2;

					if (const auto [ptr, err] = std::from_chars(first, first + 2, out[i], 16); err != std::errc{} || ptr != first + 2)
					{
						return fmt::format("%s is not a hex string", found->first);
					}
				}

				return {};
			}

			return fmt::format("%s (or %s) is missing", name, alt_name);
		};

		// Names used by ps3mca-tool and by kelftool
		std::string error = read(card_iv_1, "MC_CARDKEY_MATERIAL_1", "MG_CARDIV_0");
		if (error.empty()) error = read(card_key_1, "MC_CARDKEY_HASHKEY_1", "MG_CARDKEY_0");
		if (error.empty()) error = read(card_iv_2, "MC_CARDKEY_MATERIAL_2", "MG_CARDIV2_0");
		if (error.empty()) error = read(card_key_2, "MC_CARDKEY_HASHKEY_2", "MG_CARDKEY2_0");
		if (error.empty()) error = read(challenge_iv, "MC_CHALLENGE_MATERIAL", "MG_CHALLENGE_IV");
		return error;
	}

	bool card_auth::generate_challenges(const card_keys& keys, const block& card_iv, const block& card_material, const block& card_nonce, const block& host_nonce, std::array<block, 3>& challenges)
	{
		m_started = false;

		block seed;
		for (usz i = 0; i < seed.size(); i++)
		{
			seed[i] = card_iv[i] ^ card_material[i];
		}

		// Key of this card
		block half_1, half_2;
		if (!des3_cbc(half_1, seed, keys.card_key_1, keys.card_iv_1, true) || !des3_cbc(half_2, seed, keys.card_key_2, keys.card_iv_2, true))
		{
			return false;
		}

		std::copy(half_1.begin(), half_1.end(), m_unique_key.begin());
		std::copy(half_2.begin(), half_2.end(), m_unique_key.begin() + 8);

		if (!des3_cbc(challenges[0], host_nonce, m_unique_key, keys.challenge_iv, true) ||
			!des3_cbc(challenges[1], card_nonce, m_unique_key, challenges[0], true) ||
			!des3_cbc(challenges[2], card_iv, m_unique_key, challenges[1], true))
		{
			return false;
		}

		m_card_nonce = card_nonce;
		m_host_nonce = host_nonce;
		m_challenge_iv = keys.challenge_iv;
		m_started = true;
		return true;
	}

	bool card_auth::verify_responses(const std::array<block, 3>& responses)
	{
		if (!std::exchange(m_started, false))
		{
			return false;
		}

		// The third response has the session key, which is only needed for encrypted content
		block card_nonce, host_nonce;
		return des3_cbc(card_nonce, responses[0], m_unique_key, m_challenge_iv, false) && card_nonce == m_card_nonce &&
			des3_cbc(host_nonce, responses[1], m_unique_key, responses[0], false) && host_nonce == m_host_nonce;
	}
}
