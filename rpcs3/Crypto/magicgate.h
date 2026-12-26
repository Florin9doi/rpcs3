#pragma once

#include "util/types.hpp"

#include <array>
#include <string>

// Host side of the PS2 memory card authentication (MagicGate).
// The keys are not part of RPCS3, they are read from a file provided by the user.
namespace magicgate
{
	using block = std::array<u8, 8>;
	using key = std::array<u8, 16>; // K1, K2 (two-key 3DES)

	struct card_keys
	{
		block card_iv_1{};
		key card_key_1{};
		block card_iv_2{};
		key card_key_2{};
		block challenge_iv{};

		// Parse the INI used by ps3mca-tool. If [ps3mca] has a "mgkey", only the section it names is used.
		// Returns an empty string on success, or a description of the problem.
		std::string parse(const std::string& ini);
	};

	class card_auth
	{
		key m_unique_key{};
		block m_card_nonce{};
		block m_host_nonce{};
		block m_challenge_iv{};
		bool m_started = false;

	public:
		// Create the 3 challenges from the values sent by the card
		bool generate_challenges(const card_keys& keys, const block& card_iv, const block& card_material, const block& card_nonce, const block& host_nonce, std::array<block, 3>& challenges);

		// Check the 3 responses of the card to the last challenges, which can only be used once
		bool verify_responses(const std::array<block, 3>& responses);
	};
}
