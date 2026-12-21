/*********************************************************************************
 *  OKVIS - Open Keyframe-based Visual-Inertial SLAM
 *  Copyright (c) 2015, Autonomous Systems Lab / ETH Zurich
 *  Copyright (c) 2020, Smart Robotics Lab / Imperial College London
 *  Copyright (c) 2024, Smart Robotics Lab / Technical University of Munich
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions are met:
 *
 *   * Redistributions of source code must retain the above copyright notice,
 *     this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above copyright notice,
 *     this list of conditions and the following disclaimer in the documentation
 *     and/or other materials provided with the distribution.
 *   * Neither the name of Autonomous Systems Lab, ETH Zurich, Smart Robotics Lab,
 *     Imperial College London, Technical University of Munich, nor the names of
 *     its contributors may be used to endorse or promote products derived from
 *     this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 *  AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 *  IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 *  ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 *  LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 *  CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 *  SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 *  INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 *  CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 *  ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *********************************************************************************/

/**
 * @file Resources.cpp
 * @brief Lookup of installed OKVIS resources (e.g. the DBoW2 vocabulary).
 * @author Stefan Leutenegger
 */

#include <fstream>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <boost/filesystem.hpp>
#include <glog/logging.h>

#include <okvis/ros2/Resources.hpp>

namespace okvis {

bool findDBowVocabularyDirectory(const std::string & argv0, std::string & dBowVocDir) {
  std::string candidates[2];
  try {
    candidates[0] = ament_index_cpp::get_package_share_directory("okvis") + "/resources/";
  } catch (const std::exception & e) {
    LOG(WARNING) << "okvis package share directory not found: " << e.what();
  }
  boost::filesystem::path executable(argv0);
  candidates[1] = executable.remove_filename().string() + "/../../share/okvis/resources/";
  for (const auto & candidate : candidates) {
    if (candidate.empty()) {
      continue;
    }
    std::ifstream infile(candidate + "small_voc.yml.gz");
    if (infile.good()) {
      dBowVocDir = candidate;
      return true;
    }
  }
  LOG(ERROR) << "DBoW2 vocabulary small_voc.yml.gz not found in " << candidates[0]
             << " or " << candidates[1];
  return false;
}

}  // namespace okvis
