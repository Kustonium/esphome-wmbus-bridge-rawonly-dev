// SPDX-License-Identifier: GPL-3.0-or-later
#include "decode3of6.h"

#include <algorithm>

#include "esphome/core/helpers.h"
// ESPHome 2026.11 moved str_sprintf()/format_hex() to alloc_helpers.h, which
// helpers.h no longer pulls in. Older releases have no such header.
#if __has_include("esphome/core/alloc_helpers.h")
#include "esphome/core/alloc_helpers.h"
#endif
#include "esphome/core/log.h"

namespace esphome {
namespace wmbus_radio {
static const char *TAG = "3of6";

// Flat 6-bit -> nibble lookup. `code` is always masked to 0..63 below, so a
// 64-entry array is a direct index (O(1), cache-friendly) instead of an
// std::map tree walk per symbol. INVALID marks the 48 codes that are not part
// of the 16-symbol 3-of-6 alphabet (EN 13757-4); seeing one means a bit error
// or collision, exactly like a failed map lookup did before.
static constexpr uint8_t INVALID = 0xFF;
static const uint8_t LOOKUP_3OF6[64] = {
    // 0x00-0x07
    INVALID, INVALID, INVALID, INVALID, INVALID, INVALID, INVALID, INVALID,
    // 0x08-0x0F
    INVALID, INVALID, INVALID, 0x3,     INVALID, 0x1,     0x2,     INVALID,
    // 0x10-0x17
    INVALID, INVALID, INVALID, 0x7,     INVALID, INVALID, 0x0,     INVALID,
    // 0x18-0x1F
    INVALID, 0x5,     0x6,     INVALID, 0x4,     INVALID, INVALID, INVALID,
    // 0x20-0x27
    INVALID, INVALID, INVALID, 0xB,     INVALID, 0x9,     0xA,     INVALID,
    // 0x28-0x2F
    INVALID, 0xF,     INVALID, INVALID, 0x8,     INVALID, INVALID, INVALID,
    // 0x30-0x37
    INVALID, 0xD,     0xE,     INVALID, 0xC,     INVALID, INVALID, INVALID,
    // 0x38-0x3F
    INVALID, INVALID, INVALID, INVALID, INVALID, INVALID, INVALID, INVALID,
};

std::optional<std::vector<uint8_t>>
decode3of6(const std::vector<uint8_t> &coded_data, Decode3of6Stats *stats) {

  // ESP_LOGD(TAG, "Decoding 3of6 data: %s", format_hex(coded_data).c_str());

  std::vector<uint8_t> decodedBytes;
  // Number of 6-bit symbols that can be extracted from the coded buffer.
  // NOTE: decoding a symbol can span across byte boundary, so we must guard
  // against reading past the end of the buffer.
  auto segments = coded_data.size() * 8 / 6;
  auto data = coded_data.data();

  uint16_t invalid = 0;
  if (stats != nullptr) {
    stats->symbols_total = (uint16_t) segments;
    stats->symbols_invalid = 0;
  }

  for (size_t i = 0; i < segments; i++) {
    auto bit_idx = i * 6;
    auto byte_idx = bit_idx / 8;
    auto bit_offset = bit_idx % 8;

    uint8_t code = (data[byte_idx] << bit_offset);
    if (bit_offset > 0) {
      // Guard against out-of-bounds for the last symbol.
      uint8_t next = 0;
      if ((byte_idx + 1) < coded_data.size())
        next = data[byte_idx + 1];
      code |= (next >> (8 - bit_offset));
    }
    code >>= 2;

    // `code` holds the 6-bit symbol in bits 5..0 (top two bits already shifted
    // out above), so it is guaranteed to be 0..63 — a safe direct LUT index.
    const uint8_t nibble = LOOKUP_3OF6[code];
    if (nibble == INVALID) {
      // Invalid 6-bit symbol.
      invalid++;
      // Keep alignment so we can continue counting and preserve nibble pairing.
      // We still return nullopt at the end if any invalid symbols were seen.
      if (i % 2 == 0)
        decodedBytes.push_back(0x00);
      continue;
    }

    if (i % 2 == 0)
      decodedBytes.push_back(nibble << 4);
    else
      decodedBytes.back() |= nibble;
  }

  if (stats != nullptr) {
    stats->symbols_invalid = invalid;
  }

  if (invalid > 0) {
    return {};
  }

  // ESP_LOGV(TAG, "Successfully decoded %zu bytes", decodedBytes.size());
  return decodedBytes;
}

// ---------------------------------------------------------------------------
// repair3of6_format_a() - see decode3of6.h for the contract.
// ---------------------------------------------------------------------------
namespace {

static inline uint8_t symbol_at(const std::vector<uint8_t> &coded, size_t i) {
  const size_t bit_idx = i * 6;
  const size_t byte_idx = bit_idx / 8;
  const size_t bit_offset = bit_idx % 8;
  uint8_t code = (uint8_t) (coded[byte_idx] << bit_offset);
  if (bit_offset > 0) {
    const uint8_t next = (byte_idx + 1) < coded.size() ? coded[byte_idx + 1] : 0;
    code |= (uint8_t) (next >> (8 - bit_offset));
  }
  return (uint8_t) (code >> 2);
}

// EN 13757 CRC-16 (same polynomial and final inversion as dll_crc.h; kept
// local so this file stays free of the DLL helpers).
static uint16_t crc16_en13757_local(const uint8_t *data, size_t len) {
  uint16_t crc = 0;
  for (size_t i = 0; i < len; i++) {
    uint8_t b = data[i];
    for (int k = 0; k < 8; k++) {
      if ((((crc & 0x8000) >> 8) ^ (b & 0x80)) != 0)
        crc = (uint16_t) ((crc << 1) ^ 0x3D65);
      else
        crc = (uint16_t) (crc << 1);
      b <<= 1;
    }
  }
  return (uint16_t) ~crc;
}

static bool block_crc_ok(const std::vector<uint8_t> &frame, size_t start, size_t end) {
  // [start, end) holds data followed by its two CRC bytes.
  const size_t data_len = end - start - 2;
  const uint16_t want = (uint16_t) (frame[end - 2] << 8 | frame[end - 1]);
  return crc16_en13757_local(frame.data() + start, data_len) == want;
}

static inline void set_nibble(std::vector<uint8_t> &frame, size_t sym, uint8_t nibble) {
  uint8_t &b = frame[sym / 2];
  b = (sym % 2 == 0) ? (uint8_t) ((b & 0x0F) | (nibble << 4)) : (uint8_t) ((b & 0xF0) | nibble);
}

}  // namespace

std::optional<std::vector<uint8_t>>
repair3of6_format_a(const std::vector<uint8_t> &coded_data, size_t frame_len,
                    const Repair3of6Options &opts, Repair3of6Stats *stats) {
  Repair3of6Stats local;
  Repair3of6Stats &st = stats != nullptr ? *stats : local;
  st = {};

  const size_t symbols = frame_len * 2;
  if (frame_len < 12 || coded_data.size() * 8 < symbols * 6) {
    st.outcome = Repair3of6Outcome::TOO_SHORT;
    return {};
  }

  // Decode what is valid; remember where the invalid symbols are.
  std::vector<uint8_t> frame(frame_len, 0);
  std::vector<uint16_t> bad;
  for (size_t i = 0; i < symbols; i++) {
    const uint8_t code = symbol_at(coded_data, i);
    const uint8_t nibble = LOOKUP_3OF6[code];
    if (nibble == INVALID) {
      if (bad.size() >= 255) break;
      bad.push_back((uint16_t) i);
      continue;
    }
    set_nibble(frame, i, nibble);
  }
  st.bad_symbols = (uint8_t) std::min<size_t>(bad.size(), 255);

  if (bad.empty()) {
    // Nothing to repair, but still only hand back a frame whose CRCs hold.
    st.outcome = Repair3of6Outcome::NOT_NEEDED;
  } else if (bad.front() < 2) {
    st.outcome = Repair3of6Outcome::L_FIELD_INVALID;
    return {};
  } else if (bad.size() > opts.max_bad_symbols) {
    st.outcome = Repair3of6Outcome::TOO_MANY_BAD;
    return {};
  }

  // Candidates per invalid symbol: valid code words one chip away.
  std::vector<std::vector<uint8_t>> cands(bad.size());
  for (size_t k = 0; k < bad.size(); k++) {
    const uint8_t code = symbol_at(coded_data, bad[k]);
    for (uint8_t bit = 0; bit < 6; bit++) {
      const uint8_t n = LOOKUP_3OF6[(uint8_t) (code ^ (1u << bit))];
      if (n != INVALID) cands[k].push_back(n);
    }
    if (cands[k].empty()) {
      st.outcome = Repair3of6Outcome::NO_CANDIDATE;
      return {};
    }
  }

  // Format A blocks over the decoded frame (CRC bytes included):
  // [0,12), then 18-byte blocks, then the remainder.
  size_t bad_idx = 0;
  size_t start = 0;
  while (start < frame_len) {
    size_t end = (start == 0) ? 12 : std::min(start + 18, frame_len);
    if (end > frame_len) end = frame_len;
    if (end - start < 3) {  // malformed tail: cannot hold data + CRC
      st.outcome = Repair3of6Outcome::CRC_NO_MATCH;
      return {};
    }

    // Invalid symbols falling into this block (symbol i -> byte i/2).
    size_t first = bad_idx;
    while (bad_idx < bad.size() && bad[bad_idx] / 2 < end) bad_idx++;
    const size_t nb = bad_idx - first;

    if (nb == 0) {
      if (!block_crc_ok(frame, start, end)) {
        st.outcome = Repair3of6Outcome::CRC_NO_MATCH;
        return {};
      }
    } else {
      if (nb > opts.max_bad_per_block) {
        st.outcome = Repair3of6Outcome::BLOCK_TOO_MANY_BAD;
        return {};
      }
      uint32_t combos = 1;
      for (size_t k = first; k < bad_idx; k++) combos *= (uint32_t) cands[k].size();
      if ((uint32_t) st.tries + combos > opts.max_tries) {
        st.outcome = Repair3of6Outcome::TRIES_EXCEEDED;
        return {};
      }
      // Walk every combination; keep the block only if exactly one matches.
      uint8_t idx[8] = {0};  // nb <= max_bad_per_block <= 8 in practice
      if (nb > sizeof(idx)) {
        st.outcome = Repair3of6Outcome::BLOCK_TOO_MANY_BAD;
        return {};
      }
      int matches = 0;
      uint8_t chosen[8] = {0};
      for (uint32_t c = 0; c < combos; c++) {
        for (size_t k = 0; k < nb; k++)
          set_nibble(frame, bad[first + k], cands[first + k][idx[k]]);
        st.tries++;
        if (block_crc_ok(frame, start, end)) {
          if (++matches > 1) break;
          for (size_t k = 0; k < nb; k++) chosen[k] = idx[k];
        }
        for (size_t k = 0; k < nb; k++) {  // next combination (odometer)
          if (++idx[k] < cands[first + k].size()) break;
          idx[k] = 0;
        }
      }
      if (matches != 1) {
        st.outcome = matches == 0 ? Repair3of6Outcome::CRC_NO_MATCH : Repair3of6Outcome::CRC_AMBIGUOUS;
        return {};
      }
      for (size_t k = 0; k < nb; k++)
        set_nibble(frame, bad[first + k], cands[first + k][chosen[k]]);
    }
    start = end;
  }

  if (!bad.empty()) st.outcome = Repair3of6Outcome::REPAIRED;
  return frame;
}

size_t encoded_size(size_t decoded_size) {
  // Every 2 bytes (4 nibbles by 6 bits = 24b) of decoded data is encoded into 3
  // bytes of coded data +1 for rounding up
  return (3 * decoded_size + 1) / 2;
}
} // namespace wmbus_radio
} // namespace esphome