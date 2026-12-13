// SPDX-License-Identifier: GPL-3.0-or-later
//
// Software simulator for the T-mode 3-of-6 repair (repair3of6_format_a).
//
// It builds synthetic Format A frames with valid DLL CRCs, 3-of-6 encodes them
// the way they travel over the air, flips chips according to an error model,
// and runs the result through the firmware's own decode3of6() and
// repair3of6_format_a(). It answers, without a radio:
//   - how many frames the repair brings back that plain decoding loses,
//   - how often a repaired frame is WRONG yet passes every CRC (the risk),
//   - how many CRC tries a frame costs (the CPU budget on the ESP).
//
// It cannot tell how errors are distributed in the real ether; that needs a
// histogram from the boards. The frames are synthetic (random addresses and
// payloads), no captured telegram is used.
//
// Build and run:  tests/host/run_sim_t1_repair.sh [--trials N] [--seed S] [--quick]
// --quick runs a short, fixed-seed pass and fails (exit 1) on any wrong frame
// that passed every CRC in the single-error cases; CI uses it.

#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>
#include <vector>

#include "decode3of6.h"
#include "dll_crc.h"

using esphome::wmbus_common::crc16_en13757;
using esphome::wmbus_common::trim_dll_crc_format_a;
using esphome::wmbus_radio::Repair3of6Options;
using esphome::wmbus_radio::Repair3of6Outcome;
using esphome::wmbus_radio::Repair3of6Stats;
using esphome::wmbus_radio::decode3of6;
using esphome::wmbus_radio::repair3of6_format_a;
using esphome::wmbus_radio::repair3of6_format_a_auto;

namespace {

std::mt19937_64 rng;

// Format A frame of L-field `l` with valid block CRCs, random content.
std::vector<uint8_t> make_frame(uint8_t l) {
  std::vector<uint8_t> data(l + 1);
  data[0] = l;
  data[1] = 0x44;  // C-field SND_NR
  for (size_t i = 2; i < data.size(); i++) data[i] = (uint8_t) rng();
  std::vector<uint8_t> out;
  auto put_block = [&](size_t from, size_t n) {
    out.insert(out.end(), data.begin() + from, data.begin() + from + n);
    const uint16_t c = crc16_en13757(data.data() + from, n);
    out.push_back((uint8_t) (c >> 8));
    out.push_back((uint8_t) c);
  };
  put_block(0, 10);
  size_t pos = 10;
  while (pos < data.size()) {
    const size_t n = std::min<size_t>(16, data.size() - pos);
    put_block(pos, n);
    pos += n;
  }
  return out;
}

std::vector<uint8_t> encode3of6(const std::vector<uint8_t> &decoded) {
  static const uint8_t enc[16] = {0x16, 0x0D, 0x0E, 0x0B, 0x1C, 0x19, 0x1A, 0x13,
                                  0x2C, 0x25, 0x26, 0x23, 0x34, 0x31, 0x32, 0x29};
  std::vector<uint8_t> out;
  uint32_t acc = 0;
  int bits = 0;
  auto push6 = [&](uint8_t code) {
    acc = (acc << 6) | code;
    bits += 6;
    while (bits >= 8) {
      out.push_back((uint8_t) (acc >> (bits - 8)));
      bits -= 8;
    }
  };
  for (uint8_t b : decoded) {
    push6(enc[b >> 4]);
    push6(enc[b & 0x0F]);
  }
  if (bits > 0) out.push_back((uint8_t) (acc << (8 - bits)));
  return out;
}

inline void flip_chip(std::vector<uint8_t> &coded, size_t chip) {
  coded[chip / 8] ^= (uint8_t) (0x80 >> (chip % 8));
}

uint8_t random_l() {
  // Typical T1 lengths: short status frames up to long multi-block ones.
  static const uint8_t ls[] = {0x1E, 0x23, 0x2C, 0x2E, 0x31, 0x36, 0x3C, 0x44, 0x4E, 0x5E, 0x6E, 0x80};
  return ls[rng() % (sizeof(ls))];
}

struct Model {
  enum Kind { EXACT, BER, BURST, NOISE } kind;
  double p{0};      // BER, or flip probability inside a burst
  int k{0};         // EXACT: chips to flip; BURST: burst length in chips
  std::string name;
};

struct Tally {
  uint64_t trials{0};
  uint64_t clean_ok{0};      // plain decode + CRC fine, frame correct
  uint64_t clean_wrong{0};   // plain decode + CRC fine, frame WRONG (undetectable by CRC)
  uint64_t repaired_ok{0};
  uint64_t repaired_wrong{0};
  uint64_t lost{0};
  uint64_t outcome[16]{};
  uint64_t tries_sum{0};
  uint32_t tries_max{0};
  uint64_t repair_calls{0};
  uint64_t repaired_l{0};      // repaired frames whose L-field itself was repaired
  uint64_t repaired_blk0{0};   // repaired frames with an invalid symbol in the first block
};

// Packet::l_field() (the length used by the CC1101 and SX1276 receive path)
// decodes the whole first block (symbols 0-23), so an invalid symbol anywhere
// there means "length unknown": CC1101 drops the frame, SX1276 reads on (raw
// drain). The SX1262 and LR1121 streams read only the two L-field symbols.
bool invalid_in_first_block(const std::vector<uint8_t> &coded) {
  static const uint8_t valid[64] = {0,0,0,0,0,0,0,0, 0,0,0,1,0,1,1,0, 0,0,0,1,0,0,1,0, 0,1,1,0,1,0,0,0,
                                    0,0,0,1,0,1,1,0, 0,1,0,0,1,0,0,0, 0,1,1,0,1,0,0,0, 0,0,0,0,0,0,0,0};
  for (size_t i = 0; i < 24; i++) {
    const size_t bit = i * 6, byte = bit / 8, off = bit % 8;
    uint8_t c = (uint8_t) (coded[byte] << off);
    if (off) c |= (uint8_t) (coded[byte + 1] >> (8 - off));
    if (!valid[c >> 2]) return true;
  }
  return false;
}

void apply_errors(std::vector<uint8_t> &coded, size_t chips, const Model &m) {
  switch (m.kind) {
    case Model::EXACT: {
      // k distinct chips
      std::vector<size_t> picked;
      while ((int) picked.size() < m.k) {
        size_t c = rng() % chips;
        bool dup = false;
        for (size_t x : picked) dup |= (x == c);
        if (!dup) picked.push_back(c);
      }
      for (size_t c : picked) flip_chip(coded, c);
      break;
    }
    case Model::BER: {
      std::bernoulli_distribution d(m.p);
      for (size_t c = 0; c < chips; c++)
        if (d(rng)) flip_chip(coded, c);
      break;
    }
    case Model::BURST: {
      const size_t start = rng() % (chips - m.k);
      std::bernoulli_distribution d(m.p);
      for (int i = 0; i < m.k; i++)
        if (d(rng)) flip_chip(coded, start + i);
      break;
    }
    case Model::NOISE:
      for (size_t c = 0; c < chips; c++)
        if (rng() & 1) flip_chip(coded, c);
      break;
  }
}

Tally run(const Model &m, uint64_t trials, const Repair3of6Options &opts) {
  Tally t;
  for (uint64_t n = 0; n < trials; n++) {
    const uint8_t l = random_l();
    const std::vector<uint8_t> frame = make_frame(l);
    std::vector<uint8_t> coded = encode3of6(frame);
    const size_t chips = frame.size() * 2 * 6;
    apply_errors(coded, chips, m);
    t.trials++;

    auto plain = decode3of6(coded, nullptr);
    if (plain) {
      plain->resize(frame.size());  // drop pad nibble, as the parser does by L
      std::vector<uint8_t> tmp = *plain;
      if (trim_dll_crc_format_a(tmp)) {
        (*plain == frame) ? t.clean_ok++ : t.clean_wrong++;
        continue;
      }
      // Decoded but a CRC failed: valid-looking symbols were changed. The
      // repair only fixes invalid symbols, so it cannot help here.
      t.lost++;
      continue;
    }

    // A receiver that cannot trust the length reads on: give the repair the
    // frame plus whatever came after it.
    std::vector<uint8_t> rx = coded;
    for (int i = 0; i < 64; i++) rx.push_back((uint8_t) rng());
    Repair3of6Stats st;
    bool l_fixed = false;
    auto fixed = repair3of6_format_a_auto(rx, opts, &st, &l_fixed);
    if (fixed) fixed->resize(std::min(fixed->size(), frame.size() + 64));
    t.repair_calls++;
    t.outcome[(int) st.outcome]++;
    t.tries_sum += st.tries;
    if (st.tries > t.tries_max) t.tries_max = st.tries;
    if (fixed && st.outcome == Repair3of6Outcome::REPAIRED) {
      if (*fixed == frame) {
        t.repaired_ok++;
        if (l_fixed) t.repaired_l++;
        if (invalid_in_first_block(coded)) t.repaired_blk0++;
      } else {
        t.repaired_wrong++;
        if (std::getenv("SIM_DUMP")) {
          size_t diff = 0;
          while (diff < fixed->size() && diff < frame.size() && (*fixed)[diff] == frame[diff]) diff++;
          std::fprintf(stderr, "WRONG [%s] L=%u got_L=%u len=%zu got_len=%zu l_fixed=%d bad=%u tries=%u first_diff=%zu\n",
                       m.name.c_str(), frame[0], (*fixed)[0], frame.size(), fixed->size(), (int) l_fixed,
                       st.bad_symbols, st.tries, diff);
        }
      }
    } else {
      t.lost++;
    }
  }
  return t;
}

const char *outcome_name(int o) {
  static const char *names[] = {"not_needed", "repaired", "too_short", "l_field", "too_many_bad",
                                "block_too_many", "no_candidate", "tries_exceeded", "crc_no_match",
                                "crc_ambiguous", "bad_clustered"};
  return o < 11 ? names[o] : "?";
}

double pct(uint64_t a, uint64_t b) { return b ? 100.0 * (double) a / (double) b : 0.0; }

void print_row(const Model &m, const Tally &t) {
  const uint64_t base = t.clean_ok;
  const uint64_t with = t.clean_ok + t.repaired_ok;
  const uint64_t gated = with - t.repaired_blk0;
  std::printf("| %-22s | %9" PRIu64 " | %6.2f%% | %6.2f%% | %6.2f%% | %5.2f%% | %7" PRIu64 " | %7" PRIu64 " | %5.1f | %4u |\n",
              m.name.c_str(), t.trials, pct(base, t.trials), pct(with, t.trials), pct(gated, t.trials),
              pct(t.repaired_l, t.trials), t.repaired_wrong, t.clean_wrong,
              t.repair_calls ? (double) t.tries_sum / (double) t.repair_calls : 0.0, t.tries_max);
}

void print_header() {
  std::printf("| %-22s | %9s | %7s | %7s | %7s | %6s | %7s | %7s | %5s | %4s |\n", "error model", "frames",
              "plain", "+repair", "gated", "L-fix", "WRONG", "wrong*", "tries", "max");
  std::printf("|------------------------|-----------|---------|---------|---------|--------|---------|---------|-------|------|\n");
}

void print_outcomes(const Model &m, const Tally &t) {
  std::printf("  %-22s repair outcomes:", m.name.c_str());
  for (int o = 0; o < 10; o++)
    if (t.outcome[o]) std::printf(" %s=%" PRIu64, outcome_name(o), t.outcome[o]);
  std::printf("\n");
}

}  // namespace

int main(int argc, char **argv) {
  uint64_t trials = 200000;
  uint64_t seed = 20261213;
  bool quick = false;
  uint64_t safety = 0;
  for (int i = 1; i < argc; i++) {
    if (!std::strcmp(argv[i], "--trials") && i + 1 < argc) trials = std::strtoull(argv[++i], nullptr, 10);
    else if (!std::strcmp(argv[i], "--seed") && i + 1 < argc) seed = std::strtoull(argv[++i], nullptr, 10);
    else if (!std::strcmp(argv[i], "--quick")) quick = true;
    else if (!std::strcmp(argv[i], "--safety") && i + 1 < argc) safety = std::strtoull(argv[++i], nullptr, 10);
  }
  if (quick) trials = 20000;
  rng.seed(seed);

  int failures = 0;
  const Repair3of6Options def;  // 3 per frame, 2 per block, 256 tries

  std::printf("T1 3-of-6 repair simulator  seed=%" PRIu64 "  trials/model=%" PRIu64
              "  options: max_bad=%u per_block=%u max_tries=%u\n\n",
              seed, trials, def.max_bad_symbols, def.max_bad_per_block, def.max_tries);
  std::printf("plain = frames decoded without repair; +repair = with repair (L-field included);\n"
              "gated = +repair counting only frames whose first block (symbols 0-23) is clean, i.e. what\n"
              "reaches the parser today on CC1101; L-fix = frames saved by repairing L itself;\n"
              "WRONG = repaired frames that passed every CRC but differ from what was sent;\n"
              "wrong* = same without repair (CRC blind spot).\n\n");

  // 1. Exact number of flipped chips anywhere in the frame.
  std::vector<Model> exact;
  for (int k = 1; k <= 6; k++) exact.push_back({Model::EXACT, 0, k, std::to_string(k) + " chip(s) flipped"});
  // 2. Independent chip errors.
  std::vector<Model> ber;
  for (double p : {0.0005, 0.001, 0.002, 0.005, 0.01, 0.02})
    ber.push_back({Model::BER, p, 0, "BER " + std::to_string(p).substr(0, 6)});
  // 3. Bursts (fade or interferer), chips inside flipped with p=0.5.
  std::vector<Model> burst;
  for (int len : {6, 12, 24}) burst.push_back({Model::BURST, 0.5, len, "burst " + std::to_string(len) + " chips"});
  // 4. Pure noise: a false trigger, nothing was sent.
  std::vector<Model> noise = {{Model::NOISE, 0, 0, "noise (false trigger)"}};

  if (safety) {
    // Burst guard: what each option costs in gain and buys in wrong frames.
    const Model models[] = {{Model::BURST, 0.5, 6, "burst 6 chips"},  {Model::BURST, 0.5, 12, "burst 12 chips"},
                            {Model::BURST, 0.5, 24, "burst 24 chips"}, {Model::BER, 0.002, 0, "BER 0.002"},
                            {Model::EXACT, 0, 2, "2 chips flipped"}, {Model::EXACT, 0, 3, "3 chips flipped"}};
    struct Opt { Repair3of6Options o; const char *name; };
    const Opt opts[] = {{{3, 2, 256, 0}, "3/2/256 gap off"}, {{3, 2, 256, 2}, "3/2/256 gap 2"},
                        {{3, 2, 256, 3}, "3/2/256 gap 3"},   {{3, 2, 256, 4}, "3/2/256 gap 4"},
                        {{3, 1, 256, 0}, "3/1/256"}};
    std::printf("Burst guard, %" PRIu64 " frames per cell\n\n", safety);
    std::printf("| %-16s | %-16s | %7s | %7s | %7s |\n", "model", "options", "plain", "+repair", "WRONG");
    std::printf("|------------------|------------------|---------|---------|---------|\n");
    for (const Model &m : models)
      for (const Opt &o : opts) {
        Tally t = run(m, safety, o.o);
        std::printf("| %-16s | %-16s | %6.2f%% | %6.3f%% | %7" PRIu64 " |\n", m.name.c_str(), o.name,
                    pct(t.clean_ok, t.trials), pct(t.clean_ok + t.repaired_ok, t.trials), t.repaired_wrong);
        std::fflush(stdout);
      }
    return 0;
  }

  print_header();
  std::vector<std::pair<Model, Tally>> all;
  for (auto *set : {&exact, &ber, &burst, &noise})
    for (const Model &m : *set) {
      Tally t = run(m, trials, def);
      print_row(m, t);
      all.push_back({m, t});
    }
  std::printf("\n");
  for (auto &mt : all) print_outcomes(mt.first, mt.second);

  // Options sweep on the two cases that decide the defaults.
  std::printf("\nOptions sweep (max_bad / per_block / max_tries):\n\n");
  const Model sweep_models[] = {{Model::BER, 0.005, 0, "BER 0.005"}, {Model::EXACT, 0, 4, "4 chips flipped"}};
  const Repair3of6Options sweep[] = {{1, 1, 4}, {2, 1, 16}, {2, 2, 32}, {3, 2, 256}, {3, 3, 256}, {4, 4, 1024}};
  std::printf("| %-16s | options     | %7s | %7s | %9s | %7s | %5s | %4s |\n", "model", "plain", "+repair",
              "gain", "WRONG", "tries", "max");
  std::printf("|------------------|-------------|---------|---------|-----------|---------|-------|------|\n");
  for (const Model &m : sweep_models)
    for (const auto &o : sweep) {
      Tally t = run(m, trials, o);
      const uint64_t with = t.clean_ok + t.repaired_ok;
      std::printf("| %-16s | %u / %u / %-4u | %6.2f%% | %6.2f%% | %+6.2f pp | %7" PRIu64 " | %5.1f | %4u |\n",
                  m.name.c_str(), o.max_bad_symbols, o.max_bad_per_block, o.max_tries, pct(t.clean_ok, t.trials),
                  pct(with, t.trials), pct(with, t.trials) - pct(t.clean_ok, t.trials), t.repaired_wrong,
                  t.repair_calls ? (double) t.tries_sum / (double) t.repair_calls : 0.0, t.tries_max);
    }

  if (quick) {
    // A single flipped chip always lands in one symbol and leaves the true
    // word among the candidates: it must come back, and never wrong.
    const Tally &one = all[0].second;
    if (one.repaired_wrong != 0) {
      std::fprintf(stderr, "FAIL: wrong frame accepted after one flipped chip\n");
      failures++;
    }
    if (one.clean_ok + one.repaired_ok != one.trials) {
      std::fprintf(stderr, "FAIL: a frame with one flipped chip was not repaired\n");
      failures++;
    }
    const Tally &nz = all.back().second;
    if (nz.repaired_ok + nz.repaired_wrong != 0) {
      std::fprintf(stderr, "FAIL: a pure-noise buffer was accepted\n");
      failures++;
    }
  }
  return failures == 0 ? 0 : 1;
}
