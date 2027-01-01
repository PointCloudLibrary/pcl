/**
 *  Software License Agreement (BSD License)
 *
 *  Point Cloud Library (PCL) - www.pointclouds.org
 *  Copyright (c) 2020-, Open Perception, Inc.
 *
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of Willow Garage, Inc. nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 */

#include <pcl/2d/keypoint.h> // for pcl::Keypoint

#include <pcl/point_types.h> // for pcl::PointXYZ, pcl::PointXYZI, pcl::PointXYZINormal
#include <pcl/test/gtest.h>  // for SUCCEED

#include <cmath> // for std::isfinite

namespace {

/** 20x20 image with a bright square (rows/cols 5..15) on a black background. */
pcl::PointCloud<pcl::PointXYZI>
makeSquareImage()
{
  pcl::PointCloud<pcl::PointXYZI> input;
  input.width = 20;
  input.height = 20;
  input.resize(20 * 20);
  for (auto& point : input)
    point.intensity = 0.0f;
  for (int r = 5; r <= 15; ++r)
    for (int c = 5; c <= 15; ++c)
      input(c, r).intensity = 255.0f;
  return input;
}

int
countNonZero(const pcl::PointCloud<pcl::PointXYZI>& image)
{
  int count = 0;
  for (const auto& point : image)
    if (point.intensity != 0.0f)
      ++count;
  return count;
}

bool
allFinite(const pcl::PointCloud<pcl::PointXYZI>& image)
{
  for (const auto& point : image)
    if (!std::isfinite(point.intensity))
      return false;
  return true;
}

} // namespace

/** This isn't useful except for testing the instantiation of this class. See #3898 */
TEST (Keypoint, instantiatesWithAndWithoutPrecompiledHeaders)
{
  pcl::Keypoint<pcl::PointXYZ> keypoint = pcl::Keypoint<pcl::PointXYZ>();
  SUCCEED();
}

/** Harris corner detection runs on a pcl::PointCloud image and responds at
 * the corners of the bright square. See #6395: Keypoint used to assume a
 * std::vector<std::vector<T>> image and called Convolution/Edge methods that
 * do not exist, so no call to harrisCorner could ever compile. */
TEST (Keypoint, harrisCornerDetectsSquareCorners)
{
  const pcl::PointCloud<pcl::PointXYZI> input = makeSquareImage();
  pcl::Keypoint<pcl::PointXYZI> keypoint;

  pcl::PointCloud<pcl::PointXYZI> output;
  keypoint.harrisCorner(output, input, 1.0f, 2.0f, 0.04f, 1e-5f);

  EXPECT_EQ(output.width, 20);
  EXPECT_EQ(output.height, 20);
  EXPECT_TRUE(allFinite(output));
  EXPECT_GT(countNonZero(output), 0);
  // After the two Gaussian smoothings the response peaks one pixel inside
  // each true corner: (6, 6), (14, 6), (6, 14), (14, 14).
  bool corner_found = false;
  for (int dr = -1; dr <= 1 && !corner_found; ++dr) {
    for (int dc = -1; dc <= 1 && !corner_found; ++dc) {
      corner_found = output(6 + dc, 6 + dr).intensity != 0.0f ||
                     output(14 + dc, 6 + dr).intensity != 0.0f ||
                     output(6 + dc, 14 + dr).intensity != 0.0f ||
                     output(14 + dc, 14 + dr).intensity != 0.0f;
    }
  }
  EXPECT_TRUE(corner_found);
}

/** Hessian blob detection runs at a single scale and over multiple scales. */
TEST (Keypoint, hessianBlobRuns)
{
  const pcl::PointCloud<pcl::PointXYZI> input = makeSquareImage();
  pcl::Keypoint<pcl::PointXYZI> keypoint;

  pcl::PointCloud<pcl::PointXYZI> output;
  keypoint.hessianBlob(output, input, 1.0f, false);
  EXPECT_EQ(output.width, 20);
  EXPECT_EQ(output.height, 20);
  EXPECT_TRUE(allFinite(output));
  EXPECT_GT(countNonZero(output), 0);

  pcl::PointCloud<pcl::PointXYZI> multi_scale;
  keypoint.hessianBlob(multi_scale, input, 1.0f, 2.0f, 3);
  EXPECT_EQ(multi_scale.width, 20);
  EXPECT_EQ(multi_scale.height, 20);
  EXPECT_TRUE(allFinite(multi_scale));
}

/** Element-wise multiplication squares the intensity channel. */
TEST (Keypoint, imageElementMultiplySquaresIntensity)
{
  const pcl::PointCloud<pcl::PointXYZI> input = makeSquareImage();
  pcl::Keypoint<pcl::PointXYZI> keypoint;

  pcl::PointCloud<pcl::PointXYZI> output;
  keypoint.imageElementMultiply(output, input, input);
  EXPECT_EQ(output.width, 20);
  EXPECT_EQ(output.height, 20);
  EXPECT_FLOAT_EQ(output(10, 10).intensity, 255.0f * 255.0f);
  EXPECT_FLOAT_EQ(output(0, 0).intensity, 0.0f);
}

/** Keypoint and Edge also instantiate for intensity-bearing point types
 * other than PointXYZI, and a negative threshold does not turn suppressed
 * pixels into corners. */
TEST (Keypoint, otherIntensityPointTypesAndNegativeThreshold)
{
  pcl::PointCloud<pcl::PointXYZINormal> input;
  input.width = 20;
  input.height = 20;
  input.resize(20 * 20);
  for (auto& point : input)
    point.intensity = 0.0f;

  pcl::Keypoint<pcl::PointXYZINormal> keypoint;
  pcl::PointCloud<pcl::PointXYZINormal> output;
  keypoint.harrisCorner(output, input, 1.0f, 2.0f, 0.04f, -1.0f);
  EXPECT_EQ(output.width, 20);
  EXPECT_EQ(output.height, 20);
  for (const auto& point : output)
    EXPECT_FLOAT_EQ(point.intensity, 0.0f);

  pcl::Edge<pcl::PointXYZI, pcl::PointXYZINormal> edge;
  edge.setInputCloud(makeSquareImage().makeShared());
  pcl::PointCloud<pcl::PointXYZINormal> derivative;
  edge.computeDerivativeXCentral(derivative);
  EXPECT_EQ(derivative.width, 20);
  EXPECT_EQ(derivative.height, 20);
}

/** --[ */
int
main (int argc, char** argv)
{
  testing::InitGoogleTest (&argc, argv);
  return (RUN_ALL_TESTS ());
}
/* ]-- */
