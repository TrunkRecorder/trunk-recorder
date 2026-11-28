// Regression test: a block that drops samples must not hold on to the tags
// it is given.
//
// With the default tag propagation policy, GNU Radio copies each input tag
// to the block's output at the same offset when the block's relative rate is
// 1. A block that drops samples writes fewer items than it reads, so those
// offsets sit ahead of what it has written, and the output buffer keeps each
// tag at least until its readers have read past that offset. A closed valve
// never writes, so it keeps every tag. A gate that writes only during audio
// falls further behind with every silence, so the set it keeps grows with
// uptime.
//
// The analog recorder has two such blocks: the silence gate in front of the
// wav sink (pwr_squelch_ff with gate on) and the TPS decoder's input valve
// (blocks::copy, closed unless TPS decoding is on). The squelches before them
// (the channelizer's power squelch, and the CTCSS squelch when a tone is set)
// tag every open and close, and those tags reach both blocks.
//
// Each check runs silence carrying squelch tags through a block and counts
// the tags left in its output buffer. The control, a closed blocks::copy with
// the default policy, must keep them all: that shows the tags arrive and are
// counted. The recorder's two blocks must keep none.
//
// Build and run: cmake -DBUILD_TESTS=ON .. && make && ctest --output-on-failure

#include "../../trunk-recorder/gr_blocks/decoders/tps_decoder_sink_impl.h"
#include "../../trunk-recorder/recorders/analog_recorder.h"

#include <gnuradio/block_detail.h>
#include <gnuradio/blocks/copy.h>
#include <gnuradio/blocks/null_sink.h>
#if GNURADIO_VERSION < 0x030800
#include <gnuradio/blocks/vector_source_f.h>
#else
#include <gnuradio/blocks/vector_source.h>
#endif
#include <gnuradio/buffer.h>
#include <gnuradio/top_block.h>

#include <iostream>
#include <iterator>
#include <string>
#include <vector>

namespace {

const int silence_items = 20000;
const int squelch_tag_pairs = 500;
const size_t total_tags = 2 * squelch_tag_pairs;

// Squelch open/close pairs, each pair at one offset and the pairs 3 samples
// apart, as a squelch produces when a signal sits near its threshold.
std::vector<gr::tag_t> squelch_tags() {
  std::vector<gr::tag_t> tags;
  for (int i = 0; i < squelch_tag_pairs; i++) {
    gr::tag_t tag;
    tag.offset = i * 3;
    tag.value = pmt::PMT_NIL;
    tag.key = pmt::intern("squelch_sob");
    tags.push_back(tag);
    tag.key = pmt::intern("squelch_eob");
    tags.push_back(tag);
  }
  return tags;
}

// Runs silence through `block` and returns how many tags its output buffer
// still holds once the flowgraph has finished.
size_t tags_left(gr::block_sptr block) {
  gr::top_block_sptr tb = gr::make_top_block("tag_retention_test");
  std::vector<float> silence(silence_items, 0.0f);
  auto source = gr::blocks::vector_source_f::make(silence, false, 1, squelch_tags());
  auto sink = gr::blocks::null_sink::make(sizeof(float));
  tb->connect(source, 0, block, 0);
  tb->connect(block, 0, sink, 0);
  tb->run();

  gr::buffer_sptr out = block->detail()->output(0);
  return std::distance(out->get_tags_begin(), out->get_tags_end());
}

int check(const std::string &name, gr::block_sptr block, size_t expected) {
  size_t left = tags_left(block);
  bool ok = left == expected;
  std::cout << (ok ? "PASS " : "FAIL ") << name << ": " << left << " of " << total_tags
            << " tags left in its output buffer (expected " << expected << ")" << std::endl;
  return ok ? 0 : 1;
}

gr::block_sptr closed_copy_with_default_policy() {
  gr::blocks::copy::sptr copy = gr::blocks::copy::make(sizeof(float));
  copy->set_enabled(false);
  return copy;
}

} // namespace

int main() {
  int failures = 0;
  failures += check("control: closed blocks::copy, default policy", closed_copy_with_default_policy(), total_tags);
  failures += check("analog_recorder silence gate", analog_recorder::make_silence_gate(), 0);
  failures += check("tps_decoder_sink valve", gr::blocks::tps_decoder_sink_impl::make_valve(), 0);
  return failures == 0 ? 0 : 1;
}
