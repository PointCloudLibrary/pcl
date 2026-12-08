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
 *  keypoint.hpp
 *
 *  Created on: May 28, 2012
 *      Author: somani
 */

#pragma once

#include <pcl/2d/convolution.h>
#include <pcl/2d/edge.h>
#include <pcl/2d/keypoint.h> // for pcl::Keypoint

#include <cmath>
#include <limits>
#include <vector>

namespace pcl {

template <typename PointT>
void
Keypoint<PointT>::gaussianSmooth(pcl::PointCloud<PointT>& output,
                                 const pcl::PointCloud<PointT>& input,
                                 const int kernel_size,
                                 const float sigma)
{
  pcl::PointCloud<PointT> kernel_cloud;
  kernel_.setKernelSize(kernel_size);
  kernel_.setKernelSigma(sigma);
  kernel_.setKernelType(kernel<PointT>::GAUSSIAN);
  kernel_.fetchKernel(kernel_cloud);

  conv_2d.setKernel(kernel_cloud);
  conv_2d.setInputCloud(input.makeShared());
  conv_2d.filter(output);
}

template <typename PointT>
void
Keypoint<PointT>::harrisCorner(pcl::PointCloud<PointT>& output,
                               const pcl::PointCloud<PointT>& input,
                               const float sigma_d,
                               const float sigma_i,
                               const float alpha,
                               const float thresh)
{
  /*scaling the image with differentiation scale*/
  pcl::PointCloud<PointT> smoothed_image;
  gaussianSmooth(smoothed_image, input, 5, sigma_d);

  /*image derivatives*/
  pcl::PointCloud<PointT> I_x, I_y;
  edge_detection.setInputCloud(smoothed_image.makeShared());
  edge_detection.computeDerivativeXCentral(I_x);
  edge_detection.computeDerivativeYCentral(I_y);

  /*second moment matrix*/
  pcl::PointCloud<PointT> I_x2, I_y2, I_xI_y;
  imageElementMultiply(I_x2, I_x, I_x);
  imageElementMultiply(I_y2, I_y, I_y);
  imageElementMultiply(I_xI_y, I_x, I_y);

  /*scaling second moment matrix with integration scale*/
  pcl::PointCloud<PointT> M00, M10, M11;
  gaussianSmooth(M00, I_x2, 5, sigma_i);
  gaussianSmooth(M10, I_xI_y, 5, sigma_i);
  gaussianSmooth(M11, I_y2, 5, sigma_i);

  /*harris function*/
  const int height = static_cast<int>(input.height);
  const int width = static_cast<int>(input.width);
  output.resize(static_cast<pcl::uindex_t>(width), static_cast<pcl::uindex_t>(height));
  for (int i = 0; i < height; i++) {
    for (int j = 0; j < width; j++) {
      const float m00 = M00(j, i).intensity;
      const float m10 = M10(j, i).intensity;
      const float m11 = M11(j, i).intensity;
      output(j, i).intensity =
          m00 * m11 - m10 * m10 - alpha * (m00 + m11) * (m00 + m11);
    }
  }

  /*local maxima: suppress every pixel that is not strictly greater than all
   * of its 8 neighbours. This must run on the raw response: thresholding
   * first would flatten every above-threshold pixel to 255 and no pixel
   * could ever be strictly greater than its neighbours. Neighbours are read
   * from an unchanged copy, so a pixel cleared earlier in the scan cannot
   * make a later, smaller pixel look like a maximum. */
  const pcl::PointCloud<PointT> response = output;
  std::vector<char> is_maximum(output.size(), 0);
  for (int i = 1; i < height - 1; i++) {
    for (int j = 1; j < width - 1; j++) {
      if (response(j, i).intensity > response(j - 1, i - 1).intensity &&
          response(j, i).intensity > response(j, i - 1).intensity &&
          response(j, i).intensity > response(j + 1, i - 1).intensity &&
          response(j, i).intensity > response(j - 1, i).intensity &&
          response(j, i).intensity > response(j + 1, i).intensity &&
          response(j, i).intensity > response(j - 1, i + 1).intensity &&
          response(j, i).intensity > response(j, i + 1).intensity &&
          response(j, i).intensity > response(j + 1, i + 1).intensity)
        is_maximum[static_cast<std::size_t>(i * width + j)] = 1;
      else
        output(j, i).intensity = 0;
    }
  }

  /*threshold the surviving maxima; suppressed pixels stay 0 even for a
   * negative threshold*/
  if (thresh != 0) {
    for (std::size_t i = 0; i < output.size(); ++i) {
      if (!is_maximum[i] || output[i].intensity < thresh)
        output[i].intensity = 0;
      else
        output[i].intensity = 255;
    }
  }
}

template <typename PointT>
void
Keypoint<PointT>::hessianBlob(pcl::PointCloud<PointT>& output,
                              const pcl::PointCloud<PointT>& input,
                              const float sigma,
                              bool scaled)
{
  /*scaling the image with differentiation scale*/
  pcl::PointCloud<PointT> smoothed_image;
  gaussianSmooth(smoothed_image, input, 5, sigma);

  /*image derivatives*/
  pcl::PointCloud<PointT> I_x, I_y;
  edge_detection.setInputCloud(smoothed_image.makeShared());
  edge_detection.computeDerivativeXCentral(I_x);
  edge_detection.computeDerivativeYCentral(I_y);

  /*second order derivatives*/
  pcl::PointCloud<PointT> I_xx, I_yy, I_xy;
  edge_detection.setInputCloud(I_x.makeShared());
  edge_detection.computeDerivativeXCentral(I_xx);
  edge_detection.computeDerivativeYCentral(I_xy);
  edge_detection.setInputCloud(I_y.makeShared());
  edge_detection.computeDerivativeYCentral(I_yy);

  /*Determinant of Hessian*/
  const int height = static_cast<int>(input.height);
  const int width = static_cast<int>(input.width);
  pcl::PointCloud<PointT> cornerness;
  cornerness.resize(static_cast<pcl::uindex_t>(width),
                    static_cast<pcl::uindex_t>(height));
  float min = std::numeric_limits<float>::max();
  float max = std::numeric_limits<float>::lowest();
  for (int i = 0; i < height; i++) {
    for (int j = 0; j < width; j++) {
      float& value = cornerness(j, i).intensity;
      value = sigma * sigma *
              (I_xx(j, i).intensity + I_yy(j, i).intensity -
               I_xy(j, i).intensity * I_xy(j, i).intensity);
      if (scaled) {
        if (value < min)
          min = value;
        if (value > max)
          max = value;
      }
    }
  }

  output.resize(static_cast<pcl::uindex_t>(width), static_cast<pcl::uindex_t>(height));
  for (auto& point : output)
    point.intensity = 0.0f;
  for (int i = 1; i < height - 1; i++) {
    for (int j = 1; j < width - 1; j++) {
      if (scaled)
        output(j, i).intensity =
            (max > min) ? ((cornerness(j, i).intensity - min) / (max - min)) : 0.0f;
      else
        output(j, i).intensity = cornerness(j, i).intensity;
    }
  }
}

template <typename PointT>
void
Keypoint<PointT>::hessianBlob(pcl::PointCloud<PointT>& output,
                              const pcl::PointCloud<PointT>& input,
                              const float start_scale,
                              const float scaling_factor,
                              const int num_scales)
{
  const int height = static_cast<int>(input.height);
  const int width = static_cast<int>(input.width);
  const int local_search_radius = 1;
  float scale = start_scale;
  std::vector<pcl::PointCloud<PointT>> cornerness(num_scales);
  for (int i = 0; i < num_scales; i++) {
    hessianBlob(cornerness[i], input, scale, false);
    scale *= scaling_factor;
  }
  output.resize(static_cast<pcl::uindex_t>(width), static_cast<pcl::uindex_t>(height));
  for (auto& point : output)
    point.intensity = 0.0f;
  for (int i = 0; i < height; i++) {
    for (int j = 0; j < width; j++) {
      float scale_max = std::numeric_limits<float>::min();
      /*default output in case of no blob at the current point is 0*/
      for (int k = 0; k < num_scales; k++) {
        /*check if the current point (k,i,j) is a maximum in the defined search radius*/
        bool non_max_flag = false;
        const float local_max = cornerness[k](j, i).intensity;
        for (int n = -local_search_radius; n <= local_search_radius; n++) {
          if (n + k < 0 || n + k >= num_scales)
            continue;
          for (int l = -local_search_radius; l <= local_search_radius; l++) {
            if (l + i < 0 || l + i >= height)
              continue;
            for (int m = -local_search_radius; m <= local_search_radius; m++) {
              if (m + j < 0 || m + j >= width)
                continue;
              if (cornerness[n + k](m + j, l + i).intensity > local_max) {
                non_max_flag = true;
                break;
              }
            }
            if (non_max_flag)
              break;
          }
          if (non_max_flag)
            break;
        }
        /*if the current point is a point of local maximum, check if it is a maximum
         * point across scales*/
        if (!non_max_flag) {
          if (cornerness[k](j, i).intensity > scale_max) {
            scale_max = cornerness[k](j, i).intensity;
            /*output indicates the scale at which the blob is found at the current
             * location in the image*/
            output(j, i).intensity = start_scale * std::pow(scaling_factor, k);
          }
        }
      }
    }
  }
}

template <typename PointT>
void
Keypoint<PointT>::imageElementMultiply(pcl::PointCloud<PointT>& output,
                                       const pcl::PointCloud<PointT>& input1,
                                       const pcl::PointCloud<PointT>& input2)
{
  const int height = static_cast<int>(input1.height);
  const int width = static_cast<int>(input1.width);
  output.resize(static_cast<pcl::uindex_t>(width), static_cast<pcl::uindex_t>(height));
  for (int i = 0; i < height; i++) {
    for (int j = 0; j < width; j++) {
      output(j, i).intensity = input1(j, i).intensity * input2(j, i).intensity;
    }
  }
}
} // namespace pcl
