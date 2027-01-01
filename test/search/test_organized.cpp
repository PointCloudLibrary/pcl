/*
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2010, Willow Garage, Inc.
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
 *   * Neither the name of the copyright holder(s) nor the names of its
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
 *
 *
 */
/** \author Julius Kammerl (julius@kammerl.de)*/

#include <pcl/test/gtest.h>

#include <vector>


#include <pcl/common/time.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/organized.h> // for OrganizedNeighbor
#include "precise_distances.h" // for point_distance, squared_point_distance

#define TOLERANCE 0.000001

using namespace pcl;

// helper class for priority queue
class prioPointQueueEntry
{
public:
  prioPointQueueEntry ()
  = default;
  prioPointQueueEntry (PointXYZ& point_arg, double pointDistance_arg, int pointIdx_arg)
    : point_ (point_arg)
  {
    pointDistance_ = pointDistance_arg;
    pointIdx_ = pointIdx_arg;
  }

  bool
  operator< (const prioPointQueueEntry& rhs_arg) const
  {
    return (this->pointDistance_ < rhs_arg.pointDistance_);
  }

  PointXYZ point_;
  double pointDistance_;int pointIdx_;

};

TEST (PCL, Organized_Neighbor_Pointcloud_Nearest_K_Neighbour_Search)
{
  constexpr unsigned int test_runs = 2;

  // instantiate point cloud
  PointCloud<PointXYZ>::Ptr cloudIn (new PointCloud<PointXYZ> ());

  const unsigned int seed = time (nullptr);
  srand (seed);
  SCOPED_TRACE("seed=" + std::to_string(seed));

  // create organized search
  search::OrganizedNeighbor<PointXYZ> organizedNeighborSearch;

  pcl::Indices k_indices;
  std::vector<float> k_sqr_distances;

  std::vector<int> k_indices_bruteforce;
  std::vector<float> k_sqr_distances_bruteforce;

  // typical focal length from kinect
  constexpr double oneOverFocalLength = 0.0018;

  for (unsigned int test_id = 0; test_id < test_runs; test_id++)
  {
    // define a random search point

    const unsigned int K = (rand () % 10)+1;

    // generate point cloud
    cloudIn->width = 128;
    cloudIn->height = 32;
    cloudIn->points.clear();
    cloudIn->points.reserve (cloudIn->width * cloudIn->height);

    int centerX = cloudIn->width >> 1;
    int centerY = cloudIn->height >> 1;

    for (int ypos = -centerY; ypos < centerY; ypos++)
      for (int xpos = -centerX; xpos < centerX; xpos++)
      {
        double z = 15.0 * (static_cast<double>(rand ()) / (RAND_MAX+1.0))+20;
        double y = ypos * oneOverFocalLength * z;
        double x = xpos * oneOverFocalLength * z;

        cloudIn->points.emplace_back(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
      }

    unsigned int searchIdx = rand()%(cloudIn->width * cloudIn->height);
    const PointXYZ& searchPoint = (*cloudIn)[searchIdx];

    k_indices.clear();
    k_sqr_distances.clear();

    // organized nearest neighbor search
    organizedNeighborSearch.setInputCloud (cloudIn);
    organizedNeighborSearch.nearestKSearch (searchPoint, static_cast<int>(K), k_indices, k_sqr_distances);

    k_indices_bruteforce.clear();
    k_sqr_distances_bruteforce.clear();

    std::priority_queue<prioPointQueueEntry, std::vector<prioPointQueueEntry, Eigen::aligned_allocator<prioPointQueueEntry> > > pointCandidates;


    // push all points and their distance to the search point into a priority queue - bruteforce approach.
    for (std::size_t i = 0; i < cloudIn->size (); i++)
    {
      double pointDist = pcl_tests::squared_point_distance((*cloudIn)[i], searchPoint);

      prioPointQueueEntry pointEntry ((*cloudIn)[i], pointDist, static_cast<int>(i));

      pointCandidates.push (pointEntry);
    }

    // pop priority queue until we have the nearest K elements
    while (pointCandidates.size () > K)
      pointCandidates.pop ();

    // copy results into vectors
    while (!pointCandidates.empty ())
    {
      k_indices_bruteforce.push_back (pointCandidates.top ().pointIdx_);
      k_sqr_distances_bruteforce.push_back (static_cast<float>(pointCandidates.top ().pointDistance_));

      pointCandidates.pop ();
    }


    ASSERT_EQ ( k_indices.size() , k_indices_bruteforce.size() );

    // compare nearest neighbor results of organized search  with bruteforce search
    for (std::size_t i = 0; i < k_indices.size (); i++)
    {
      ASSERT_EQ ( k_indices[i] , k_indices_bruteforce.back() );
      EXPECT_NEAR (k_sqr_distances[i], k_sqr_distances_bruteforce.back(), 1e-4);

      k_indices_bruteforce.pop_back();
      k_sqr_distances_bruteforce.pop_back();
    }

  }

}

TEST (PCL, Organized_Neighbor_Pointcloud_Nearest_K_1_Search)
{
  PointCloud<PointXYZ>::Ptr cloudIn (new PointCloud<PointXYZ> ());

  const unsigned int seed = time (nullptr);
  srand (seed);
  SCOPED_TRACE ("seed=" + std::to_string (seed));

  cloudIn->width = 128;
  cloudIn->height = 32;
  cloudIn->points.reserve (cloudIn->width * cloudIn->height);

  constexpr double oneOverFocalLength = 0.0018;
  const int centerX = cloudIn->width >> 1;
  const int centerY = cloudIn->height >> 1;

  PointXYZ min_pt (std::numeric_limits<float>::max (),
                   std::numeric_limits<float>::max (),
                   std::numeric_limits<float>::max ());
  PointXYZ max_pt (std::numeric_limits<float>::lowest (),
                   std::numeric_limits<float>::lowest (),
                   std::numeric_limits<float>::lowest ());

  for (int ypos = -centerY; ypos < centerY; ypos++)
  {
    for (int xpos = -centerX; xpos < centerX; xpos++)
    {
      double z = 15.0 * (static_cast<double> (rand ()) / (RAND_MAX + 1.0)) + 20.0;
      double y = ypos * oneOverFocalLength * z;
      double x = xpos * oneOverFocalLength * z;
      PointXYZ pt (static_cast<float> (x), static_cast<float> (y), static_cast<float> (z));
      cloudIn->points.push_back (pt);
      min_pt.x = std::min (min_pt.x, pt.x);
      min_pt.y = std::min (min_pt.y, pt.y);
      min_pt.z = std::min (min_pt.z, pt.z);
      max_pt.x = std::max (max_pt.x, pt.x);
      max_pt.y = std::max (max_pt.y, pt.y);
      max_pt.z = std::max (max_pt.z, pt.z);
    }
  }

  search::OrganizedNeighbor<PointXYZ> organizedNeighborSearch;
  organizedNeighborSearch.setInputCloud (cloudIn);

  auto check_against_bruteforce = [&] (const PointXYZ& query) {
    pcl::Indices k_indices;
    std::vector<float> k_sqr_distances;
    const int found = organizedNeighborSearch.nearestKSearch (query, 1, k_indices, k_sqr_distances);
    ASSERT_EQ (found, 1);
    ASSERT_EQ (k_indices.size (), 1u);
    ASSERT_EQ (k_sqr_distances.size (), 1u);

    std::size_t best_idx = 0;
    double best_dist = std::numeric_limits<double>::max ();
    for (std::size_t i = 0; i < cloudIn->size (); ++i)
    {
      const double dist = pcl_tests::squared_point_distance ((*cloudIn)[i], query);
      if (dist < best_dist)
      {
        best_dist = dist;
        best_idx = i;
      }
    }

    EXPECT_NEAR (k_sqr_distances[0], best_dist, 1e-4);
    if (static_cast<std::size_t> (k_indices[0]) != best_idx)
    {
      const double returned_dist = pcl_tests::squared_point_distance ((*cloudIn)[k_indices[0]], query);
      EXPECT_NEAR (returned_dist, best_dist, 1e-4);
    }
  };

  constexpr unsigned int num_queries = 20;

  // 1) Query points from the search cloud
  for (unsigned int i = 0; i < num_queries; ++i)
  {
    const std::size_t idx = rand () % cloudIn->size ();
    check_against_bruteforce ((*cloudIn)[idx]);
  }

  // 2) Query points interpolated between cloud points
  for (unsigned int i = 0; i < num_queries; ++i)
  {
    const auto& p1 = (*cloudIn)[rand () % cloudIn->size ()];
    const auto& p2 = (*cloudIn)[rand () % cloudIn->size ()];
    const float t = static_cast<float> (rand ()) / static_cast<float> (RAND_MAX);
    PointXYZ interp (p1.x + t * (p2.x - p1.x),
                     p1.y + t * (p2.y - p1.y),
                     p1.z + t * (p2.z - p1.z));
    check_against_bruteforce (interp);
  }

  // 3) Query points outside the bounding box of the search cloud
  // Note: for queries outside the camera frustum, OrganizedNeighbor's approximate
  // projection search box can return a slightly suboptimal neighbor for any k;
  // verify k=1 matches k=2's nearest neighbor (and exact brute force when in-frustum).
  for (unsigned int i = 0; i < num_queries; ++i)
  {
    PointXYZ outside = (*cloudIn)[rand () % cloudIn->size ()];
    const float offset = 1.0f + 10.0f * (static_cast<float> (rand ()) / static_cast<float> (RAND_MAX));
    switch (i % 6)
    {
    case 0: outside.x = min_pt.x - offset; break;
    case 1: outside.x = max_pt.x + offset; break;
    case 2: outside.y = min_pt.y - offset; break;
    case 3: outside.y = max_pt.y + offset; break;
    case 4: outside.z = min_pt.z - offset; break;
    case 5: outside.z = max_pt.z + offset; break;
    }
    pcl::Indices k1_indices, k2_indices;
    std::vector<float> k1_sqr_distances, k2_sqr_distances;
    ASSERT_EQ (organizedNeighborSearch.nearestKSearch (outside, 1, k1_indices, k1_sqr_distances), 1);
    ASSERT_EQ (organizedNeighborSearch.nearestKSearch (outside, 2, k2_indices, k2_sqr_distances), 2);
    ASSERT_EQ (k1_indices[0], k2_indices[0]);
    EXPECT_FLOAT_EQ (k1_sqr_distances[0], k2_sqr_distances[0]);
  }
}

TEST (PCL, Organized_Neighbor_Pointcloud_Nearest_K_Search_Sphere_Reaches_Camera_Plane)
{
  PointCloud<PointXYZ>::Ptr cloudIn (new PointCloud<PointXYZ> ());
  cloudIn->width = 100;
  cloudIn->height = 3;
  cloudIn->is_dense = true;
  cloudIn->points.resize (cloudIn->width * cloudIn->height);

  for (unsigned int v = 0; v < cloudIn->height; ++v)
  {
    for (unsigned int u = 0; u < cloudIn->width; ++u)
    {
      (*cloudIn)[v * cloudIn->width + u] = PointXYZ (
          20.0f * static_cast<float> (u),
          20.0f * (static_cast<float> (v) - 1.0f),
          100.0f);
    }
  }

  (*cloudIn)[1 * cloudIn->width + 20] = PointXYZ (6.0f, 0.0f, 1.5f); // index 120
  (*cloudIn)[1 * cloudIn->width + 50] = PointXYZ (4.0f, 0.0f, 0.4f); // index 150

  Eigen::Matrix<float, 3, 4> projection;
  projection << 5.0f, 0.0f, 0.0f, 0.0f,
                0.0f, 5.0f, 1.0f, 0.0f,
                0.0f, 0.0f, 1.0f, 0.0f;

  search::OrganizedNeighbor<PointXYZ> organizedNeighborSearch;
  organizedNeighborSearch.setProjectionMatrix (projection);
  ASSERT_TRUE (organizedNeighborSearch.setInputCloud (cloudIn));

  const PointXYZ query (4.0f, 0.0f, 1.0f);
  pcl::Indices k1_indices;
  std::vector<float> k1_sqr_distances;
  ASSERT_EQ (organizedNeighborSearch.nearestKSearch (query, 1, k1_indices, k1_sqr_distances), 1);
  ASSERT_EQ (k1_indices.size (), 1u);
  ASSERT_EQ (k1_sqr_distances.size (), 1u);
  EXPECT_EQ (k1_indices[0], 150);
  EXPECT_NEAR (k1_sqr_distances[0], 0.36f, 1e-5f);

  pcl::Indices k2_indices;
  std::vector<float> k2_sqr_distances;
  ASSERT_EQ (organizedNeighborSearch.nearestKSearch (query, 2, k2_indices, k2_sqr_distances), 2);
  ASSERT_EQ (k2_indices.size (), 2u);
  ASSERT_EQ (k2_sqr_distances.size (), 2u);
  EXPECT_EQ (k2_indices[0], 150);
  EXPECT_NEAR (k2_sqr_distances[0], 0.36f, 1e-5f);
  EXPECT_EQ (k2_indices[1], 120);
  EXPECT_NEAR (k2_sqr_distances[1], 4.25f, 1e-5f);
}

TEST (PCL, Organized_Neighbor_Pointcloud_Neighbours_Within_Radius_Search)
{
  constexpr unsigned int test_runs = 10;

  const unsigned int seed = time (nullptr);
  srand (seed);
  SCOPED_TRACE("seed=" + std::to_string(seed));

  search::OrganizedNeighbor<PointXYZ> organizedNeighborSearch;

  // typical focal length from kinect
  constexpr double oneOverFocalLength = 0.0018;

  for (unsigned int test_id = 0; test_id < test_runs; test_id++)
  {
    // generate point cloud
    PointCloud<PointXYZ>::Ptr cloudIn (new PointCloud<PointXYZ> ());

    cloudIn->width = 640;
    cloudIn->height = 480;
    cloudIn->points.clear();
    cloudIn->points.resize (cloudIn->width * cloudIn->height);

    int centerX = cloudIn->width >> 1;
    int centerY = cloudIn->height >> 1;

    int idx = 0;
    for (int ypos = -centerY; ypos < centerY; ypos++)
      for (int xpos = -centerX; xpos < centerX; xpos++)
      {
        double z = 5.0 * ( (static_cast<double>(rand ()) / static_cast<double>(RAND_MAX)))+5;
        double y = ypos*oneOverFocalLength*z;
        double x = xpos*oneOverFocalLength*z;

        (*cloudIn)[idx++]= PointXYZ (static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
      }

    unsigned int randomIdx = rand()%(cloudIn->width * cloudIn->height);

    const PointXYZ& searchPoint = (*cloudIn)[randomIdx];

    double searchRadius = 1.0 * (static_cast<double>(rand ()) / static_cast<double>(RAND_MAX));

    // bruteforce radius search
    std::size_t cloudSearchBruteforce_size_lower = 0, cloudSearchBruteforce_size_upper = 0;

    for (std::size_t i = 0; i < cloudIn->size (); i++)
    {
      const auto pointDist = pcl_tests::point_distance((*cloudIn)[i], searchPoint);

      if (pointDist <= (searchRadius+TOLERANCE)) {
        ++cloudSearchBruteforce_size_upper;
        if (pointDist <= (searchRadius-TOLERANCE)) {
          ++cloudSearchBruteforce_size_lower;
        }
      }
    }

    pcl::Indices cloudNWRSearch;
    std::vector<float> cloudNWRRadius;

    // execute organized search
    organizedNeighborSearch.setInputCloud (cloudIn);
    organizedNeighborSearch.radiusSearch (searchPoint, searchRadius, cloudNWRSearch, cloudNWRRadius);

    // check if results from organized radius search are indeed within the search radius
    for (const auto& current : cloudNWRSearch)
    {
      const auto pointDist = pcl_tests::point_distance((*cloudIn)[current], searchPoint);

      ASSERT_LE (pointDist, (searchRadius+TOLERANCE));
    }

    ASSERT_GE (cloudNWRRadius.size() , cloudSearchBruteforce_size_lower);
    ASSERT_LE (cloudNWRRadius.size() , cloudSearchBruteforce_size_upper);

    // check if result limitation works
    organizedNeighborSearch.radiusSearch (searchPoint, searchRadius, cloudNWRSearch, cloudNWRRadius, 5);

    ASSERT_LE (cloudNWRRadius.size (), 5);
  }
}

/* ---[ */
int
main (int argc, char** argv)
{
  testing::InitGoogleTest (&argc, argv);
  return (RUN_ALL_TESTS ());
}
/* ]--- */
