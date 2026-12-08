/*
 * Software License Agreement (BSD License)
 *
 *  Point Cloud Library (PCL) - www.pointclouds.org
 *  Copyright (c) 2010-2012, Willow Garage, Inc.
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
 *
 *  keypoint.h
 *
 *  Created on: May 28, 2012
 *      Author: somani
 */

#pragma once

#include <pcl/2d/edge.h>
#include <pcl/2d/kernel.h>
#include <pcl/point_cloud.h>

namespace pcl {

/** \brief Harris corner and Hessian blob detection on 2D images.
 *
 * An image is a `pcl::PointCloud<PointT>` organized as a 2D grid
 * (`width` x `height`), holding the pixel values in the `intensity`
 * channel -- the same representation `pcl::Convolution`, `pcl::Edge`
 * and `pcl::kernel` operate on. `PointT` must therefore expose an
 * `intensity` field (e.g. `pcl::PointXYZI`).
 */
template <typename PointT>
class Keypoint {
private:
  Edge<PointT, PointT> edge_detection;
  Convolution<PointT> conv_2d;
  kernel<PointT> kernel_;

  /** \brief Smooth `input` with a normalized Gaussian kernel and store the
   * result in `output`.
   */
  void
  gaussianSmooth(pcl::PointCloud<PointT>& output,
                 const pcl::PointCloud<PointT>& input,
                 int kernel_size,
                 float sigma);

public:
  Keypoint() = default;

  /** \brief Harris corner detection.
   * \param[out] output corner response image; pixels below `thresh` are set
   * to 0, the remaining local maxima to 255. Pass `thresh == 0` to keep the
   * raw (unthresholded) response.
   * \param[in] input input image
   * \param[in] sigma_d differentiation (smoothing) scale
   * \param[in] sigma_i integration scale
   * \param[in] alpha Harris sensitivity factor, typically 0.04 - 0.06
   * \param[in] thresh response threshold
   */
  void
  harrisCorner(pcl::PointCloud<PointT>& output,
               const pcl::PointCloud<PointT>& input,
               float sigma_d,
               float sigma_i,
               float alpha,
               float thresh);

  /** \brief Hessian blob detection at a single scale.
   * \param[out] output blob response image
   * \param[in] input input image
   * \param[in] sigma scale of the detector
   * \param[in] scaled if true, scale the response to [0, 1]
   */
  void
  hessianBlob(pcl::PointCloud<PointT>& output,
              const pcl::PointCloud<PointT>& input,
              float sigma,
              bool scaled);

  /** \brief Hessian blob detection over multiple scales.
   * \param[out] output scale image: each pixel holds the scale at which a
   * blob was found at that location, or 0 if none was found
   * \param[in] input input image
   * \param[in] start_scale first scale to evaluate
   * \param[in] scaling_factor factor between consecutive scales
   * \param[in] num_scales number of scales to evaluate
   */
  void
  hessianBlob(pcl::PointCloud<PointT>& output,
              const pcl::PointCloud<PointT>& input,
              float start_scale,
              float scaling_factor,
              int num_scales);

  /** \brief Element-wise multiplication of two images.
   * \param[out] output `input1 * input2`, pixel by pixel
   */
  void
  imageElementMultiply(pcl::PointCloud<PointT>& output,
                       const pcl::PointCloud<PointT>& input1,
                       const pcl::PointCloud<PointT>& input2);
};

} // namespace pcl

#include <pcl/2d/impl/keypoint.hpp>
