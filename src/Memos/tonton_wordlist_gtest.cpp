#include "tonton_armaturememo.h"
#include "../../include/tonton_skinnedmesh.h"
#include "../../include/tonton_wordlist.h"
#include <gtest/gtest.h>
#include <glm/mat4x4.hpp>
#include <string>
#include <vector>

namespace
{
using TonTon::SemanticFlags;

bool Has(SemanticFlags flags, SemanticFlags bit)
{
	return (uint64_t(flags) & uint64_t(bit)) == uint64_t(bit);
}

//	Own semantic flags of a small chain named the way the bearette's rig names its bones:
//	ArmatureMemo::GetSemanticFlags is the real path (word list plus the hip rule).
std::vector<SemanticFlags> OwnFlags(std::vector<std::string> const& names, std::vector<int> const& parents)
{
	std::vector<glm::mat4> const ibm(names.size(), glm::mat4(1.f));
	auto const armature = TonTon::Armature::Factory(
		immutable_array<std::string>::FromArray(names.data(), names.size()),
		immutable_array<int>::FromArray(parents.data(), parents.size()), ibm);
	auto const flags = armature->memo()->GetSemanticFlags();
	return std::vector<SemanticFlags>(flags.begin(), flags.end());
}

}

TEST(TonTonWordList, PluralHipsIsThePelvis)
{
	auto const f = OwnFlags({"Hips", "Hip.L"}, {-1, 0});
	EXPECT_TRUE(Has(f[0], SemanticFlags::ABDOMEN));
	EXPECT_FALSE(Has(f[0], SemanticFlags::LIMB));
	//	A sided hip is a limb, not the pelvis: the rule "hips" now shares with "hip".
	EXPECT_TRUE(Has(f[1], SemanticFlags::LIMB));
	EXPECT_FALSE(Has(f[1], SemanticFlags::ABDOMEN));
}

TEST(TonTonWordList, PawTakesItsSideFromFrontOrRear)
{
	auto const f = OwnFlags({"Front Paw.L", "Rear Paw1.R", "Paw"}, {-1, -1, -1});
	EXPECT_TRUE(Has(f[0], SemanticFlags::ANTERIOR));
	EXPECT_FALSE(Has(f[0], SemanticFlags::POSTERIOR));
	EXPECT_TRUE(Has(f[0], SemanticFlags::TERMINAL));
	EXPECT_TRUE(Has(f[0], SemanticFlags::LIMB));

	EXPECT_TRUE(Has(f[1], SemanticFlags::POSTERIOR));
	EXPECT_FALSE(Has(f[1], SemanticFlags::ANTERIOR));

	//	An unqualified paw names a limb end and no limb pair.
	EXPECT_TRUE(Has(f[2], SemanticFlags::LIMB));
	EXPECT_FALSE(Has(f[2], SemanticFlags::ANTERIOR));
	EXPECT_FALSE(Has(f[2], SemanticFlags::POSTERIOR));
}

TEST(TonTonWordList, FootStaysAHindlimb)
{
	auto const f = OwnFlags({"Foot.L"}, {-1});
	EXPECT_TRUE(Has(f[0], SemanticFlags::POSTERIOR));
	EXPECT_TRUE(Has(f[0], SemanticFlags::TERMINAL));
}
