/*
 * SPDX-License-Identifier: BSD-3-Clause
 *
 *  Point Cloud Library (PCL) - www.pointclouds.org
 *  Copyright (c) 2014-, Open Perception Inc.
 *
 *  All rights reserved
 */

#include <pcl/test/gtest.h>
#include <pcl/point_types.h>
#include <pcl/recognition/hv/hv_go.h>
#include <pcl/recognition/hv/occlusion_reasoning.h>

#include <vector>

using Cloud = pcl::PointCloud<pcl::PointXYZ>;

TEST (GlobalHypothesesVerification, KeepsModelWithFiniteNormals)
{
  auto scene = pcl::make_shared<Cloud> ();
  auto displaced = pcl::make_shared<Cloud> ();
  for (int x = 0; x < 20; ++x)
    for (int y = 0; y < 20; ++y)
    {
      scene->emplace_back (x * 0.01f, y * 0.01f, 1.0f);
      displaced->emplace_back (x * 0.01f + 0.4f, y * 0.01f, 1.0f);
    }

  // Isolate model normal filtering from occlusion and clutter reasoning.
  std::vector<Cloud::ConstPtr> models {displaced, scene};
  pcl::GlobalHypothesesVerification<pcl::PointXYZ, pcl::PointXYZ> verifier;
  verifier.setRadiusNormals (0.04f);
  verifier.setInlierThreshold (0.01f);
  verifier.setDetectClutter (false);
  verifier.setSceneCloud (scene);
  verifier.setOcclusionCloud (scene);
  verifier.addModels (models, false);
  verifier.addCompleteModels (models);
  verifier.verify ();

  std::vector<bool> mask;
  verifier.getMask (mask);
  ASSERT_EQ (mask.size (), 2u);
  EXPECT_FALSE (mask[0]);
  EXPECT_TRUE (mask[1]);
}

TEST (ZBuffering, FiltersAtLastPixel)
{
  // With focal length 1 and principal point (2, 2), (2, 2, 1) projects
  // to the last pixel (4, 4), well beyond the first quarter of the buffer.
  auto scene = pcl::make_shared<Cloud> ();
  scene->emplace_back (2.0f, 2.0f, 1.0f);
  Cloud::ConstPtr input = scene;
  pcl::occlusion_reasoning::ZBuffering<pcl::PointXYZ, pcl::PointXYZ> buffer (5, 5, 1.0f);
  buffer.computeDepthMap (input);

  auto model = pcl::make_shared<Cloud> ();
  model->emplace_back (2.0f, 2.0f, 1.0f); // visible
  model->emplace_back (4.0f, 4.0f, 2.0f); // behind the same pixel
  model->emplace_back (1.0f, 2.0f, 1.0f); // unobserved pixel
  Cloud::ConstPtr candidate = model;
  pcl::Indices visible;
  buffer.filter (candidate, visible);
  ASSERT_EQ (visible.size (), 1u);
  EXPECT_EQ (visible.front (), 0);
}

int
main (int argc, char** argv)
{
  testing::InitGoogleTest (&argc, argv);
  return RUN_ALL_TESTS ();
}
