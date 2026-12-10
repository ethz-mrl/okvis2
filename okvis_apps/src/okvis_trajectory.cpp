/**
 * @file okvis_trajectory.cpp
 * @brief Headless OKVIS2 dataset runner: estimate a trajectory and write it to CSV.
 *
 * This replaces okvis_app_synchronous for batch processing. The upstream app
 * renders a top-view map and calls cv::imshow/cv::waitKey on every published
 * state, which needs an X server (xvfb) and costs more than the estimator
 * itself on long sequences. Nothing here opens a window or draws an image.
 */

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <glog/logging.h>

#include <okvis/DatasetReader.hpp>
#include <okvis/RpgDatasetReader.hpp>
#include <okvis/ThreadedSlam.hpp>
#include <okvis/TrajectoryOutput.hpp>
#include <okvis/ViParametersReader.hpp>
#include <okvis/timing/Timer.hpp>

namespace {

constexpr char kDBowVocabularyName[] = "small_voc.yml.gz";

struct Options {
  std::string configuration;
  std::string dataset;
  std::string trajectoryCsv;
  std::string finalTrajectoryCsv;
  std::string mapCsv;
  std::string vocabularyDirectory;
  bool rpg = false;
  int progressPercent = 10;
  bool timing = false;
};

void printUsage(const std::string& executable) {
  std::cerr
      << "Usage: " << executable << " --config <yaml> --dataset <dir> [options]\n"
      << "\n"
      << "Required:\n"
      << "  --config <yaml>             OKVIS2 configuration file.\n"
      << "  --dataset <dir>             Dataset directory (EuRoC mav0 layout by default).\n"
      << "\n"
      << "Output (defaults match okvis_app_synchronous, written into <dataset>):\n"
      << "  --trajectory <csv>          Streaming trajectory, written as states are published.\n"
      << "  --final-trajectory <csv>    Trajectory after the final bundle adjustment.\n"
      << "  --map <csv>                 Landmark map. Not written unless requested.\n"
      << "\n"
      << "Other:\n"
      << "  --vocabulary-dir <dir>      Directory holding " << kDBowVocabularyName
      << ". Defaults to the directory of this executable.\n"
      << "  --rpg                       Read an RPG dataset and write RPG-format trajectories.\n"
      << "  --progress-percent <n>      Report progress every n percent. 0 disables. Default 10.\n"
      << "  --timing                    Print the OKVIS timing table when finished.\n";
}

/// \brief Read the value following a flag, or report the missing argument.
bool takeValue(int argc, char** argv, int& index, const std::string& flag, std::string& value) {
  if (index + 1 >= argc) {
    std::cerr << "Missing value for " << flag << "\n";
    return false;
  }
  value = argv[++index];
  return true;
}

bool parseOptions(int argc, char** argv, Options& options) {
  for (int i = 1; i < argc; ++i) {
    const std::string flag(argv[i]);
    std::string value;
    if (flag == "--config") {
      if (!takeValue(argc, argv, i, flag, options.configuration)) return false;
    } else if (flag == "--dataset") {
      if (!takeValue(argc, argv, i, flag, options.dataset)) return false;
    } else if (flag == "--trajectory") {
      if (!takeValue(argc, argv, i, flag, options.trajectoryCsv)) return false;
    } else if (flag == "--final-trajectory") {
      if (!takeValue(argc, argv, i, flag, options.finalTrajectoryCsv)) return false;
    } else if (flag == "--map") {
      if (!takeValue(argc, argv, i, flag, options.mapCsv)) return false;
    } else if (flag == "--vocabulary-dir") {
      if (!takeValue(argc, argv, i, flag, options.vocabularyDirectory)) return false;
    } else if (flag == "--rpg") {
      options.rpg = true;
    } else if (flag == "--timing") {
      options.timing = true;
    } else if (flag == "--progress-percent") {
      if (!takeValue(argc, argv, i, flag, value)) return false;
      try {
        options.progressPercent = std::stoi(value);
      } catch (const std::exception&) {
        std::cerr << "--progress-percent expects an integer, got " << value << "\n";
        return false;
      }
      if (options.progressPercent < 0 || options.progressPercent > 100) {
        std::cerr << "--progress-percent must be between 0 and 100\n";
        return false;
      }
    } else if (flag == "--help" || flag == "-h") {
      return false;
    } else {
      std::cerr << "Unknown argument: " << flag << "\n";
      return false;
    }
  }
  if (options.configuration.empty() || options.dataset.empty()) {
    std::cerr << "--config and --dataset are required\n";
    return false;
  }
  return true;
}

/// \brief The filename stem okvis_app_synchronous uses, kept so existing
/// consumers that rely on the default output paths keep working.
std::string trajectoryMode(const okvis::ViParameters& parameters) {
  std::string mode = parameters.estimator.do_loop_closures ? "slam" : "vio";
  if (parameters.camera.online_calibration.do_extrinsics) {
    mode += "-calib";
  }
  return mode;
}

/// \brief Every camera's EuRoC mask directory (mask<N>/data beside cam<N>) that is missing or holds no PNG.
std::vector<std::string> unusableEgoMaskDirectories(const std::filesystem::path& dataset, int numCameras) {
  std::vector<std::string> unusable;
  for (int camera = 0; camera < numCameras; ++camera) {
    const std::filesystem::path directory = dataset / ("mask" + std::to_string(camera)) / "data";
    bool hasPng = false;
    if (std::filesystem::is_directory(directory)) {
      for (const auto& entry : std::filesystem::directory_iterator(directory)) {
        if (entry.is_regular_file() && entry.path().extension() == ".png") {
          hasPng = true;
          break;
        }
      }
    }
    if (!hasPng) {
      unusable.push_back(directory.string());
    }
  }
  return unusable;
}

}  // namespace

int main(int argc, char** argv) {
  Options options;
  if (!parseOptions(argc, argv, options)) {
    printUsage(argv[0]);
    return EXIT_FAILURE;
  }

  google::InitGoogleLogging(argv[0]);
  FLAGS_logtostderr = true;
  FLAGS_colorlogtostderr = false;
  // Warnings and above only. GLOG_minloglevel still wins if the caller set it.
  if (std::getenv("GLOG_minloglevel") == nullptr) {
    FLAGS_minloglevel = google::GLOG_WARNING;
  }

  const std::filesystem::path datasetPath(options.dataset);
  if (!std::filesystem::is_directory(datasetPath)) {
    LOG(ERROR) << "Dataset directory not found: " << datasetPath;
    return EXIT_FAILURE;
  }
  if (!std::filesystem::is_regular_file(options.configuration)) {
    LOG(ERROR) << "Configuration file not found: " << options.configuration;
    return EXIT_FAILURE;
  }

  if (options.vocabularyDirectory.empty()) {
    options.vocabularyDirectory =
        std::filesystem::weakly_canonical(std::filesystem::path(argv[0])).parent_path().string();
  }
  const std::filesystem::path vocabularyPath =
      std::filesystem::path(options.vocabularyDirectory) / kDBowVocabularyName;
  if (!std::filesystem::is_regular_file(vocabularyPath)) {
    LOG(ERROR) << "DBoW2 vocabulary not found: " << vocabularyPath
               << ". Pass --vocabulary-dir or place " << kDBowVocabularyName
               << " next to this executable.";
    return EXIT_FAILURE;
  }

  okvis::ViParametersReader parametersReader(options.configuration);
  okvis::ViParameters parameters;
  parametersReader.getParameters(parameters);

  const std::string mode = trajectoryMode(parameters);
  if (options.trajectoryCsv.empty()) {
    options.trajectoryCsv = (datasetPath / ("okvis2-" + mode + "_trajectory.csv")).string();
  }
  if (options.finalTrajectoryCsv.empty()) {
    options.finalTrajectoryCsv =
        (datasetPath / ("okvis2-" + mode + "-final_trajectory.csv")).string();
  }

  const int numCameras = int(parameters.nCameraSystem.numCameras());
  // Fail before streaming rather than estimate a camera unmasked; a frame whose own PNG is missing, unreadable or
  // the wrong size stops the reader mid-run (egoMaskFailed, checked after streaming).
  if (parameters.frontend.use_ego_masks) {
    if (options.rpg) {
      LOG(ERROR) << "use_ego_masks is set but the RPG reader never delivers masks.";
      return EXIT_FAILURE;
    }
    const std::vector<std::string> unusable = unusableEgoMaskDirectories(datasetPath, numCameras);
    if (!unusable.empty()) {
      for (const std::string& directory : unusable) {
        LOG(ERROR) << "use_ego_masks is set but " << directory << " is missing or has no PNG.";
      }
      return EXIT_FAILURE;
    }
    std::cout << "Ego masks: on for " << numCameras << " cameras" << std::endl;
  }

  const okvis::Duration deltaT(0.0);
  std::shared_ptr<okvis::DatasetReaderBase> datasetReader;
  std::shared_ptr<okvis::DatasetReader> eurocReader;
  if (options.rpg) {
    datasetReader.reset(new okvis::RpgDatasetReader(options.dataset, deltaT, numCameras));
  } else {
    eurocReader = std::make_shared<okvis::DatasetReader>(
        options.dataset, numCameras, parameters.camera.sync_cameras, deltaT);
    eurocReader->setLoadEgoMasks(parameters.frontend.use_ego_masks);
    datasetReader = eurocReader;
  }

  okvis::ThreadedSlam estimator(parameters, options.vocabularyDirectory);
  estimator.setBlocking(true);

  // draw=false: the top view redraws every landmark and every state in the
  // trajectory each time a state is published, which is quadratic in sequence
  // length and produces an image nothing consumes here.
  okvis::TrajectoryOutput writer(options.trajectoryCsv, options.rpg, /*draw=*/false);
  estimator.setOptimisedGraphCallback(
      std::bind(&okvis::TrajectoryOutput::processState, &writer, std::placeholders::_1,
                std::placeholders::_2, std::placeholders::_3, std::placeholders::_4));
  estimator.setFinalTrajectoryCsvFile(options.finalTrajectoryCsv, options.rpg);
  if (!options.mapCsv.empty()) {
    estimator.setMapCsvFile(options.mapCsv);
  }

  datasetReader->setImuCallback(
      std::bind(&okvis::ThreadedSlam::addImuMeasurement, &estimator, std::placeholders::_1,
                std::placeholders::_2, std::placeholders::_3));
  datasetReader->setImagesCallback(
      std::bind(&okvis::ThreadedSlam::addImages, &estimator, std::placeholders::_1,
                std::placeholders::_2, std::placeholders::_3, std::placeholders::_4));

  const okvis::Time startTime = okvis::Time::now();
  datasetReader->startStreaming();

  int reportedProgress = 0;
  while (datasetReader->isStreaming()) {
    // processFrame() returns false without blocking while it waits for camera
    // or IMU data. The upstream app's cv::waitKey() incidentally throttled this
    // loop; yield explicitly instead of spinning on a core.
    if (!estimator.processFrame()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    if (options.progressPercent > 0) {
      const int progress = int(datasetReader->completion() * 100.0);
      if (progress >= reportedProgress + options.progressPercent) {
        reportedProgress = progress - (progress % options.progressPercent);
        std::cout << "Progress: " << reportedProgress << "%" << std::endl;
      }
    }
  }

  estimator.stopThreading();
  if (eurocReader && eurocReader->egoMaskFailed()) {
    LOG(ERROR) << "Stopped on a bad ego-body mask; no final trajectory written.";
    return EXIT_FAILURE;
  }
  if (parameters.estimator.do_final_ba) {
    std::cout << "Final full BA..." << std::endl;
    // Refined extrinsics are printed to stdout from within the backend.
    estimator.doFinalBa();
  }
  estimator.writeFinalTrajectoryCsv();
  if (!options.mapCsv.empty() && parameters.estimator.do_final_ba) {
    estimator.saveMap();
  }

  if (options.timing) {
    std::cout << okvis::timing::Timing::print() << std::endl;
  }
  std::cout << "Wrote " << options.finalTrajectoryCsv << " in "
            << (okvis::Time::now() - startTime) << " s" << std::endl;
  return EXIT_SUCCESS;
}
