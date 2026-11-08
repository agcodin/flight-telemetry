#pragma once
#include <cstdint>
#include <span>
#include <vector>

#include "ft/packet.hpp"

namespace ft {

enum class SeqVerdict { Accept, Duplicate, Stale };

// Tracks the u16 sequence number with wrap-aware arithmetic and a 64-entry
// window of recently seen numbers. A jump of more than kRestartGap in either
// direction is treated as a sender restart rather than loss or reordering.
class SeqTracker {
 public:
  static constexpr int kRestartGap = 1000;
  SeqVerdict observe(std::uint16_t seq);
  std::uint64_t missing() const { return missing_; }
  std::uint64_t restarts() const { return restarts_; }

 private:
  bool have_ = false;
  std::uint16_t high_ = 0;
  std::uint64_t seen_ = 0;  // bit k set => seq (high_ - k) was seen
  std::uint64_t missing_ = 0;
  std::uint64_t restarts_ = 0;
};

struct ParserStats {
  std::uint64_t bytes_in = 0;
  std::uint64_t frame_bytes = 0;      // bytes belonging to CRC-valid frames
  std::uint64_t skipped_bytes = 0;    // bytes discarded while resynchronising
  std::uint64_t packets_ok = 0;       // delivered to the caller
  std::uint64_t crc_errors = 0;
  std::uint64_t bad_headers = 0;      // unknown type or wrong length field
  std::uint64_t duplicates = 0;
  std::uint64_t stale = 0;            // older than the newest packet, dropped
  std::uint64_t seq_missing = 0;      // gaps still unfilled
  std::uint64_t seq_restarts = 0;
};

// Streaming parser. Feed arbitrary byte chunks; complete, CRC-valid, in-order,
// non-duplicate packets come back. Never throws, never reads out of bounds,
// and buffers fewer than kMaxFrame bytes between calls.
class Parser {
 public:
  std::vector<Packet> feed(std::span<const std::uint8_t> bytes);
  ParserStats stats() const;
  std::size_t pending_bytes() const { return buf_.size(); }

 private:
  std::vector<std::uint8_t> buf_;
  SeqTracker seq_;
  ParserStats stats_;
};

}  // namespace ft
