#include "ft/parser.hpp"

namespace ft {

SeqVerdict SeqTracker::observe(std::uint16_t seq) {
  if (!have_) {
    have_ = true;
    high_ = seq;
    seen_ = 1;
    return SeqVerdict::Accept;
  }
  const int d = static_cast<std::int16_t>(static_cast<std::uint16_t>(seq - high_));
  if (d > kRestartGap || d < -kRestartGap) {
    ++restarts_;
    high_ = seq;
    seen_ = 1;
    return SeqVerdict::Accept;
  }
  if (d > 0) {
    seen_ = (d >= 64) ? 1u : ((seen_ << d) | 1u);
    missing_ += static_cast<std::uint64_t>(d - 1);
    high_ = seq;
    return SeqVerdict::Accept;
  }
  if (d == 0) return SeqVerdict::Duplicate;
  const int age = -d;
  if (age < 64) {
    const std::uint64_t bit = 1ull << age;
    if (seen_ & bit) return SeqVerdict::Duplicate;
    seen_ |= bit;
    if (missing_ > 0) --missing_;  // it was late, not lost
  }
  return SeqVerdict::Stale;
}

std::vector<Packet> Parser::feed(std::span<const std::uint8_t> bytes) {
  stats_.bytes_in += bytes.size();
  buf_.insert(buf_.end(), bytes.begin(), bytes.end());

  std::vector<Packet> out;
  std::size_t pos = 0;
  for (;;) {
    const std::size_t avail = buf_.size() - pos;
    if (avail == 0) break;
    if (buf_[pos] != kSync0) { ++pos; ++stats_.skipped_bytes; continue; }
    if (avail < 2) break;  // could be the start of a sync pair
    if (buf_[pos + 1] != kSync1) { ++pos; ++stats_.skipped_bytes; continue; }
    if (avail < kHeaderSize) break;

    const auto type = packet_type_from_byte(buf_[pos + 2]);
    if (!type || buf_[pos + 3] != payload_size(*type)) {
      ++stats_.bad_headers;
      ++pos;
      ++stats_.skipped_bytes;
      continue;
    }
    const std::size_t total = kHeaderSize + payload_size(*type) + kCrcSize;
    if (avail < total) break;  // truncated so far, wait for more bytes

    auto pkt = decode_frame(std::span<const std::uint8_t>(buf_.data() + pos, total));
    if (!pkt) {
      // Do not trust the length field of a frame that failed CRC. Slide one
      // byte so a valid frame hiding inside the damaged span is still found.
      ++stats_.crc_errors;
      ++pos;
      ++stats_.skipped_bytes;
      continue;
    }
    pos += total;
    stats_.frame_bytes += total;
    switch (seq_.observe(pkt->seq)) {
      case SeqVerdict::Accept:
        ++stats_.packets_ok;
        out.push_back(*pkt);
        break;
      case SeqVerdict::Duplicate: ++stats_.duplicates; break;
      case SeqVerdict::Stale: ++stats_.stale; break;
    }
  }
  buf_.erase(buf_.begin(), buf_.begin() + static_cast<std::ptrdiff_t>(pos));
  return out;
}

ParserStats Parser::stats() const {
  ParserStats s = stats_;
  s.seq_missing = seq_.missing();
  s.seq_restarts = seq_.restarts();
  return s;
}

}  // namespace ft
