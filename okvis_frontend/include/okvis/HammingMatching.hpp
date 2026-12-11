/**
 * @file HammingMatching.hpp
 * @brief Hamming distances between 48-byte BRISK descriptors.
 */

#ifndef INCLUDE_OKVIS_HAMMINGMATCHING_HPP_
#define INCLUDE_OKVIS_HAMMINGMATCHING_HPP_

#include <cstddef>
#include <cstdint>

#if defined(__aarch64__) && defined(__ARM_NEON)
#include <arm_neon.h>
#else
#include <brisk/internal/hamming.h>
#endif

namespace okvis {

/// \brief Hamming distance of two 48-byte descriptors; equals
///        brisk::Hamming::PopcntofXORed(a, b, 3).
inline uint32_t hammingDistance48(const unsigned char *a, const unsigned char *b) {
#if defined(__aarch64__) && defined(__ARM_NEON)
  // Per-lane counts are at most 24, so the byte sum cannot overflow.
  const uint8x16_t counts = vaddq_u8(vaddq_u8(vcntq_u8(veorq_u8(vld1q_u8(a), vld1q_u8(b))),
                                              vcntq_u8(veorq_u8(vld1q_u8(a + 16), vld1q_u8(b + 16)))),
                                     vcntq_u8(veorq_u8(vld1q_u8(a + 32), vld1q_u8(b + 32))));
  return vaddlvq_u8(counts);
#else
  return brisk::Hamming::PopcntofXORed(a, b, 3);
#endif
}

/**
 * @brief Scan K contiguous 48-byte descriptors in order and keep the first one with the
 *        smallest Hamming distance to the query that is strictly below distMin.
 *
 * Same distances and the same tie-breaking as calling brisk::Hamming::PopcntofXORed(.., 3) in a
 * loop with `if (dist < distMin)`.
 *
 * @param[in] query Query descriptor (48 bytes).
 * @param[in] descriptors K descriptors, 48 bytes each, back to back.
 * @param[in] K Number of descriptors.
 * @param[in,out] distMin Best distance so far; only improved upon.
 * @param[in,out] kMin Index of the best descriptor; unchanged if nothing beats distMin.
 */
inline void findClosestDescriptor48(const unsigned char *query, const unsigned char *descriptors,
                                    size_t K, uint32_t &distMin, size_t &kMin) {
  for (size_t k = 0; k < K; ++k) {
    const uint32_t dist = hammingDistance48(descriptors + 48 * k, query);
    if (dist < distMin) {
      distMin = dist;
      kMin = k;
    }
  }
}

}  // namespace okvis

#endif  // INCLUDE_OKVIS_HAMMINGMATCHING_HPP_
