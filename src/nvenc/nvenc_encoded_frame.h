/**
 * @file src/nvenc/nvenc_encoded_frame.h
 * @brief Declarations for NVENC encoded frame.
 */
#pragma once

#include <cstdint>
#include <vector>

namespace nvenc {

  /**
   * @brief Encoded frame.
   */
  struct nvenc_encoded_frame {
    std::vector<uint8_t> data;
    uint64_t frame_index = 0;
    bool idr = false;
    bool after_ref_frame_invalidation = false;
    /// True when nvEncEncodePicture accepted this submission. Empty data with
    /// this flag means NEED_MORE_INPUT and the output is still pending.
    bool submitted = false;
    /// True when the caller held the frame before the encoder (for example the
    /// HDR startup gate) without submitting it.  Distinguishes that intentional
    /// hold from an empty failure result, which has both flags false.
    bool held = false;
  };

}  // namespace nvenc
