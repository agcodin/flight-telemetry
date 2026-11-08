// Parser fuzzing. Two entry points share one checker:
//  * default build: a self-contained random harness (`parser_fuzz [iterations] [seed]`)
//    that mixes pure random bytes, mutated valid streams and random frames with a
//    correct CRC (so the field and sequence logic is reached, not just the CRC reject).
//  * -DFT_LIBFUZZER: LLVMFuzzerTestOneInput for libFuzzer.
// Intended to run under ASan + UBSan (cmake -DFT_SANITIZE=ON).
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "ft/crc.hpp"
#include "ft/packet.hpp"
#include "ft/parser.hpp"
#include "ft/rng.hpp"

using namespace ft;
using Bytes = std::vector<std::uint8_t>;

namespace {

[[noreturn]] void fail(const char* what) {
  std::fprintf(stderr, "INVARIANT VIOLATED: %s\n", what);
  std::abort();
}

ParserStats g_total;  // summed over the one-shot run of every input, to show what the corpus reached

// Feed `data` in chunks of `chunk` bytes and check parser invariants.
std::vector<Packet> run(const Bytes& data, std::size_t chunk) {
  Parser ps;
  std::vector<Packet> all;
  for (std::size_t i = 0; i < data.size(); i += chunk) {
    const std::size_t n = std::min(chunk, data.size() - i);
    for (auto& p : ps.feed(std::span<const std::uint8_t>(data.data() + i, n))) all.push_back(p);
    if (ps.pending_bytes() >= kMaxFrame) fail("pending buffer unbounded");
  }
  const auto st = ps.stats();
  if (st.bytes_in != data.size()) fail("bytes_in mismatch");
  if (st.bytes_in != st.frame_bytes + st.skipped_bytes + ps.pending_bytes()) fail("byte accounting");
  if (st.packets_ok != all.size()) fail("packets_ok mismatch");
  if (chunk >= data.size()) {
    g_total.packets_ok += st.packets_ok; g_total.crc_errors += st.crc_errors;
    g_total.bad_headers += st.bad_headers; g_total.duplicates += st.duplicates;
    g_total.stale += st.stale; g_total.seq_restarts += st.seq_restarts;
  }
  for (const auto& p : all) {
    const auto again = decode_frame(encode(p));  // every delivered packet must be re-encodable
    if (!again) fail("delivered packet fails round trip");
  }
  return all;
}

void check_input(const Bytes& data) {
  const auto whole = run(data, data.empty() ? 1 : data.size());
  const auto bytewise = run(data, 1);
  const auto odd = run(data, 7);
  // Chunking must not change what is delivered, except NaN payloads (NaN != NaN).
  auto same = [](const std::vector<Packet>& a, const std::vector<Packet>& b) {
    if (a.size() != b.size()) return false;
    for (std::size_t i = 0; i < a.size(); ++i)
      if (encode(a[i]) != encode(b[i])) return false;
    return true;
  };
  if (!same(whole, bytewise) || !same(whole, odd)) fail("chunking changed the output");
}

Bytes random_frame(Rng& rng) {
  Bytes f = {kSync0, kSync1, static_cast<std::uint8_t>(rng.below(5)), 0};
  const auto t = packet_type_from_byte(f[2]);
  const std::size_t len = t && rng.chance(0.9) ? payload_size(*t) : rng.below(40);
  f[3] = static_cast<std::uint8_t>(len);
  const std::size_t rest = 6 + len;  // seq, t_us, payload
  for (std::size_t i = 0; i < rest; ++i) f.push_back(static_cast<std::uint8_t>(rng.below(256)));
  const std::uint16_t crc = crc16_ccitt(std::span<const std::uint8_t>(f).subspan(2));
  f.push_back(static_cast<std::uint8_t>(crc));
  f.push_back(static_cast<std::uint8_t>(crc >> 8));
  return f;
}

Bytes make_input(Rng& rng) {
  Bytes out;
  const int mode = static_cast<int>(rng.below(3));
  if (mode == 0) {  // pure noise
    const auto n = rng.below(600);
    for (std::uint32_t i = 0; i < n; ++i) out.push_back(static_cast<std::uint8_t>(rng.below(256)));
  } else if (mode == 1) {  // random frames with valid CRC
    const auto n = 1 + rng.below(30);
    for (std::uint32_t i = 0; i < n; ++i) {
      auto f = random_frame(rng);
      out.insert(out.end(), f.begin(), f.end());
    }
  } else {  // valid stream, then mutated
    std::uint16_t seq = static_cast<std::uint16_t>(rng.below(65536));
    const auto n = 1 + rng.below(30);
    for (std::uint32_t i = 0; i < n; ++i) {
      Packet p{seq++, rng.below(1u << 30), ImuData{}};
      if (rng.chance(0.3)) p.data = BaroData{static_cast<float>(rng.uniform() * 1e5), 20.0f};
      auto f = encode(p);
      out.insert(out.end(), f.begin(), f.end());
    }
    const auto edits = rng.below(12);
    for (std::uint32_t i = 0; i < edits && !out.empty(); ++i) {
      const auto pos = rng.below(static_cast<std::uint32_t>(out.size()));
      switch (rng.below(4)) {
        case 0: out[pos] ^= static_cast<std::uint8_t>(1u << rng.below(8)); break;
        case 1: out.erase(out.begin() + pos, out.begin() + static_cast<std::ptrdiff_t>(std::min<std::size_t>(out.size(), pos + 1 + rng.below(20)))); break;
        case 2: out.insert(out.begin() + pos, static_cast<std::uint8_t>(rng.below(256))); break;
        case 3: {  // duplicate a slice
          const std::size_t len = std::min<std::size_t>(out.size() - pos, 1 + rng.below(40));
          Bytes slice(out.begin() + pos, out.begin() + static_cast<std::ptrdiff_t>(pos + len));
          out.insert(out.begin() + pos, slice.begin(), slice.end());
          break;
        }
      }
    }
  }
  return out;
}

}  // namespace

#ifdef FT_LIBFUZZER
extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data, std::size_t size) {
  check_input(Bytes(data, data + size));
  return 0;
}
#else
int main(int argc, char** argv) {
  const long iters = argc > 1 ? std::atol(argv[1]) : 20000;
  const std::uint64_t seed = argc > 2 ? std::strtoull(argv[2], nullptr, 10) : 1;
  Rng rng(seed);
  std::size_t bytes = 0;
  for (long i = 0; i < iters; ++i) {
    const Bytes in = make_input(rng);
    bytes += in.size();
    check_input(in);
  }
  std::printf("reached: %llu packets delivered, %llu crc errors, %llu bad headers, %llu duplicates, %llu stale, %llu restarts\n",
              (unsigned long long)g_total.packets_ok, (unsigned long long)g_total.crc_errors,
              (unsigned long long)g_total.bad_headers, (unsigned long long)g_total.duplicates,
              (unsigned long long)g_total.stale, (unsigned long long)g_total.seq_restarts);
  std::printf("parser_fuzz: %ld inputs, %zu bytes, seed %llu, no invariant violations\n", iters, bytes,
              static_cast<unsigned long long>(seed));
  return 0;
}
#endif
