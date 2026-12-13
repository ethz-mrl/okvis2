/**
 * @file DBoWFilter.hpp
 * @brief Non-maximum suppression of DBoW query results for place recognition.
 */

#ifndef INCLUDE_OKVIS_DBOWFILTER_HPP_
#define INCLUDE_OKVIS_DBOWFILTER_HPP_

#include <algorithm>
#include <utility>
#include <vector>

#include <DBoW2/QueryResults.h>

namespace okvis {

/**
 * @brief Select DBoW results that are local score maxima among nearby database entries.
 *
 * Results are visited best score first. An entry is selected if no result whose entry id lies
 * within nonmaxRadius of its id has a higher score; it then suppresses the entries in that id
 * range. Entries below minScore are not considered.
 *
 * @param[in] resultsByScore Output of TemplatedDatabase::query(), best score first.
 * @param[out] selected Selected entry ids in ascending order, each with its own score.
 */
inline void filterDBoWResults(const DBoW2::QueryResults &resultsByScore,
                              std::vector<std::pair<DBoW2::EntryId, double>> &selected) {
  constexpr DBoW2::EntryId nonmaxRadius = 5;
  constexpr double minScore = 0.4;

  selected.clear();
  if (resultsByScore.empty()) {
    return;
  }

  // Entry ids are keyframe indices, so dense per-id arrays are small.
  DBoW2::EntryId maxId = 0;
  for (const DBoW2::Result &result : resultsByScore) {
    maxId = std::max(maxId, result.Id);
  }
  std::vector<char> hasId(size_t(maxId) + 1, 0);
  std::vector<double> scoreOfId(size_t(maxId) + 1, 0.0);
  for (const DBoW2::Result &result : resultsByScore) {
    hasId[result.Id] = 1;
    scoreOfId[result.Id] = result.Score;
  }

  std::vector<char> suppressed(size_t(maxId) + 1, 0);
  for (const DBoW2::Result &result : resultsByScore) {
    if (result.Score < minScore) {
      break;
    }
    const DBoW2::EntryId id = result.Id;
    if (suppressed[id]) {
      continue;
    }
    const DBoW2::EntryId begin = id > nonmaxRadius ? id - nonmaxRadius : 0;
    const DBoW2::EntryId end = std::min(maxId, id + nonmaxRadius);
    bool isMax = true;
    for (DBoW2::EntryId a = begin; a <= end; ++a) {
      if (hasId[a] && scoreOfId[a] > result.Score) {
        isMax = false;
        break;
      }
    }
    if (!isMax) {
      continue;
    }
    for (DBoW2::EntryId a = begin; a <= end; ++a) {
      suppressed[a] = 1;
    }
    selected.emplace_back(id, result.Score);
  }

  std::sort(selected.begin(), selected.end());
}

}  // namespace okvis

#endif  // INCLUDE_OKVIS_DBOWFILTER_HPP_
