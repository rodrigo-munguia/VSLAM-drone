#include "vmt_version.hpp"

#include <cstring>
#include <gtest/gtest.h>

TEST(VmtSmoke, PackageIdentity)
{
  EXPECT_STREQ(vmt::kPackageName, "vmt");
  EXPECT_STREQ(vmt::kCoreLibraryName, "vmt_core");
  EXPECT_STREQ(vmt::kDesignDocumentId, "VMT-DESIGN-001");
  ASSERT_NE(vmt::core_version_string(), nullptr);
  EXPECT_GT(std::strlen(vmt::core_version_string()), 0u);
}
