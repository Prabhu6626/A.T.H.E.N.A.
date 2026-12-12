#include <filesystem>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <gz/common/Mesh.hh>
#include <gz/common/MeshManager.hh>
#include <gz/common/SubMesh.hh>
#include <gtest/gtest.h>

TEST(GazeboMeshes, ImportsInstalledRobotVisuals)
{
  const std::filesystem::path share =
      ament_index_cpp::get_package_share_directory("athena_description");
  unsigned int files = 0;
  for (const auto &entry : std::filesystem::directory_iterator(share / "meshes")) {
    if (entry.path().extension() != ".dae") {
      continue;
    }
    ++files;
    SCOPED_TRACE(entry.path().string());
    const auto *mesh = gz::common::MeshManager::Instance()->Load(entry.path().string());
    ASSERT_NE(mesh, nullptr);
    ASSERT_GT(mesh->SubMeshCount(), 0u);
    EXPECT_GT(mesh->MaterialCount(), 0u);
    for (unsigned int i = 0; i < mesh->SubMeshCount(); ++i) {
      SCOPED_TRACE(i);
      const auto part = mesh->SubMeshByIndex(i).lock();
      ASSERT_TRUE(part);
      ASSERT_GE(part->IndexCount(), 3u);
      EXPECT_EQ(part->IndexCount() % 3, 0u);
      EXPECT_LT(part->MaxIndex(), part->VertexCount());
      EXPECT_EQ(part->NormalCount(), part->VertexCount());
    }
  }
  EXPECT_GT(files, 0u);
}
