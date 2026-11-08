#include <algorithm>
#include <bit>

#include "ft/packet.hpp"
#include "ft/parser.hpp"
#include "test.hpp"

using namespace ft;
using Bytes = std::vector<std::uint8_t>;

namespace {

Packet imu(std::uint16_t seq) {
  return {seq, static_cast<std::uint32_t>(seq) * 10000u,
          ImuData{0, 0, 9.8f + static_cast<float>(seq) * 0.001f, 0, 0, 0}};
}
Packet baro(std::uint16_t seq) {
  return {seq, static_cast<std::uint32_t>(seq) * 10000u, BaroData{100000.0f - static_cast<float>(seq), 20.0f}};
}
void append(Bytes& dst, const Bytes& src) { dst.insert(dst.end(), src.begin(), src.end()); }
std::vector<std::uint16_t> seqs(const std::vector<Packet>& v) {
  std::vector<std::uint16_t> s;
  for (auto& p : v) s.push_back(p.seq);
  return s;
}
using Seqs = std::vector<std::uint16_t>;

}  // namespace

TEST(parser_clean_stream) {
  Parser ps;
  Bytes stream;
  for (std::uint16_t i = 0; i < 20; ++i) append(stream, encode(i % 4 == 3 ? baro(i) : imu(i)));
  const auto out = ps.feed(stream);
  CHECK(out.size() == 20);
  const auto st = ps.stats();
  CHECK(st.packets_ok == 20 && st.skipped_bytes == 0 && st.crc_errors == 0);
  CHECK(st.frame_bytes == stream.size());
  CHECK(ps.pending_bytes() == 0);
}

TEST(parser_byte_at_a_time_matches_one_shot) {
  Bytes stream;
  for (std::uint16_t i = 0; i < 30; ++i) append(stream, encode(imu(i)));
  Parser a, b;
  const auto whole = a.feed(stream);
  std::vector<Packet> pieces;
  for (auto byte : stream) {
    auto got = b.feed(std::span<const std::uint8_t>(&byte, 1));
    pieces.insert(pieces.end(), got.begin(), got.end());
  }
  CHECK(whole == pieces);
}

TEST(parser_truncated_packet_then_valid_packets_recover) {
  Bytes stream;
  append(stream, encode(imu(0)));
  Bytes cut = encode(imu(1));
  cut.resize(cut.size() - 9);  // tail lost in transit
  append(stream, cut);
  append(stream, encode(imu(2)));
  append(stream, encode(imu(3)));
  Parser ps;
  const auto out = ps.feed(stream);
  CHECK(seqs(out) == (Seqs{0, 2, 3}));
  CHECK(ps.stats().crc_errors >= 1);
  CHECK(ps.stats().seq_missing == 1);
}

TEST(parser_truncated_at_end_waits_then_completes) {
  const Bytes full = encode(imu(5));
  Parser ps;
  auto first = ps.feed(std::span(full).first(full.size() - 3));
  CHECK(first.empty());
  CHECK(ps.pending_bytes() == full.size() - 3);
  auto second = ps.feed(std::span(full).last(3));
  CHECK(seqs(second) == Seqs{5});
}

TEST(parser_corrupted_crc_dropped_and_counted) {
  Bytes stream;
  append(stream, encode(imu(0)));
  Bytes bad = encode(imu(1));
  bad[15] ^= 0x40;
  append(stream, bad);
  append(stream, encode(imu(2)));
  Parser ps;
  const auto out = ps.feed(stream);
  CHECK(seqs(out) == (Seqs{0, 2}));
  CHECK(ps.stats().crc_errors >= 1);
  CHECK(ps.stats().seq_missing == 1);
}

TEST(parser_corrupted_length_field) {
  Bytes bad = encode(imu(1));
  bad[3] = 200;
  Bytes stream = bad;
  append(stream, encode(imu(2)));
  Parser ps;
  CHECK(seqs(ps.feed(stream)) == Seqs{2});
  CHECK(ps.stats().bad_headers >= 1);
}

TEST(parser_duplicates_dropped) {
  Bytes stream;
  append(stream, encode(imu(0)));
  append(stream, encode(imu(1)));
  append(stream, encode(imu(1)));  // immediate duplicate
  append(stream, encode(imu(2)));
  append(stream, encode(imu(1)));  // late duplicate
  Parser ps;
  CHECK(seqs(ps.feed(stream)) == (Seqs{0, 1, 2}));
  CHECK(ps.stats().duplicates == 2);
}

TEST(parser_out_of_order_late_packet_dropped_not_missing) {
  Bytes stream;
  append(stream, encode(imu(0)));
  append(stream, encode(imu(2)));  // 1 arrives late
  append(stream, encode(imu(1)));
  append(stream, encode(imu(3)));
  Parser ps;
  CHECK(seqs(ps.feed(stream)) == (Seqs{0, 2, 3}));
  const auto st = ps.stats();
  CHECK(st.stale == 1);
  CHECK(st.seq_missing == 0);
}

TEST(parser_late_packet_then_its_duplicate) {
  Bytes stream;
  for (int s : {0, 2, 1, 1, 3}) append(stream, encode(imu(static_cast<std::uint16_t>(s))));
  Parser ps;
  CHECK(seqs(ps.feed(stream)) == (Seqs{0, 2, 3}));
  CHECK(ps.stats().stale == 1 && ps.stats().duplicates == 1);
}

TEST(parser_seq_wraparound) {
  Bytes stream;
  for (int s : {65534, 65535, 0, 1}) append(stream, encode(imu(static_cast<std::uint16_t>(s))));
  Parser ps;
  CHECK(seqs(ps.feed(stream)) == (Seqs{65534, 65535, 0, 1}));
  CHECK(ps.stats().seq_missing == 0);
}

TEST(parser_sender_restart_is_accepted) {
  Bytes stream;
  for (int s : {5000, 5001, 0, 1, 2}) append(stream, encode(imu(static_cast<std::uint16_t>(s))));
  Parser ps;
  CHECK(seqs(ps.feed(stream)) == (Seqs{5000, 5001, 0, 1, 2}));
  CHECK(ps.stats().seq_restarts == 1);
}

TEST(parser_garbage_and_false_sync) {
  Bytes stream = {0x00, 0xA5, 0xA5, 0x5A, 0x01, 0x18, 0xFF, 0x13};  // looks like a header
  append(stream, encode(imu(0)));
  stream.push_back(0xA5);  // dangling sync byte
  append(stream, encode(imu(1)));
  Parser ps;
  CHECK(seqs(ps.feed(stream)) == (Seqs{0, 1}));
}

TEST(parser_sync_bytes_inside_payload_do_not_confuse) {
  Packet p{9, 90000, ImuData{}};
  auto& d = std::get<ImuData>(p.data);
  d.ax = std::bit_cast<float>(0x5AA5A55Au);  // contains A5 5A pairs in the payload
  Bytes stream = encode(p);
  append(stream, encode(imu(10)));
  Parser ps;
  CHECK(seqs(ps.feed(stream)) == (Seqs{9, 10}));
  CHECK(ps.stats().skipped_bytes == 0);
}

TEST(parser_byte_accounting_balances) {
  Bytes stream;
  for (std::uint16_t i = 0; i < 40; ++i) {
    Bytes f = encode(i % 3 ? imu(i) : baro(i));
    if (i % 7 == 0) f[12] ^= 0xFF;
    if (i % 11 == 0) f.resize(f.size() / 2);
    append(stream, f);
  }
  Parser ps;
  ps.feed(stream);
  const auto st = ps.stats();
  CHECK(st.bytes_in == st.frame_bytes + st.skipped_bytes + ps.pending_bytes());
}
