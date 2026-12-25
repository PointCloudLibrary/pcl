/*
 * SPDX-License-Identifier: BSD-3-Clause
 *
 *  Point Cloud Library (PCL) - www.pointclouds.org
 *  Copyright (c) 2026-, Open Perception
 *
 *  All rights reserved
 */

#include <pcl/test/gtest.h>
#include <pcl/ml/svm.h>

#include <cstdio>
#include <fstream>
#include <string>

namespace
{
  const char* model_file_name = "test_svm_scaling.model";

  // Writes a model in the layout svm_save_model produces, with the caller supplying the
  // scaling line, which is the line under test. probA and probB are included so the
  // rejected loads also have those arrays allocated.
  void
  writeModel (const std::string& scaling_line)
  {
    std::ofstream fs (model_file_name);
    fs << "svm_type c_svc\n"
          "kernel_type linear\n"
          "nr_class 2\n"
          "total_sv 1\n"
          "rho 0\n"
          "probA 0\n"
          "probB 0\n"
          "label 0 1\n"
          "nr_sv 1 0\n"
       << scaling_line << "\n"
          "SV\n"
          "1 1:1 \n";
  }
}

// The scaling index both sizes the table and picks the slot written into it, so an index
// that does not fit has to end the load before anything is written.
TEST (PCL, SVMLoadModelRejectsInvalidScalingIndex)
{
  for (const char* scaling_line : {"scaling -1:2",         // before the start of the table
                                   "scaling 1:2 -3:4",     // after a valid factor
                                   "scaling 2147483647:2", // overflows the element count
                                   "scaling 4294967296:2", // wraps back into range in atoi
                                   "scaling x:2"})         // not a number at all
  {
    SCOPED_TRACE (scaling_line);
    writeModel (scaling_line);
    EXPECT_EQ (svm_load_model (model_file_name), nullptr);
  }

  remove (model_file_name);
}

/* ---[ */
int
main (int argc, char** argv)
{
  testing::InitGoogleTest (&argc, argv);
  return (RUN_ALL_TESTS ());
}
/* ]--- */
