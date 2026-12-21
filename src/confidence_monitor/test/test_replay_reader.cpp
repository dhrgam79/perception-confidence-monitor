// Copyright 2026 Dhrgam AL Kafaf
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>
#include <zlib.h>

#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "confidence_monitor/replay_reader.hpp"

using confidence_monitor::read_replay;
using confidence_monitor::read_replay_condition;
using confidence_monitor::ReplayFormatError;
using confidence_monitor::ReplayFrame;

namespace fs = std::filesystem;

namespace
{

const char kDetHeader[] =
  "frame_index,image_id,class_id,score,x_min,y_min,x_max,y_max,tp,ignored\n";
const char kFrameHeader[] = "frame_index,image_id,n_gt_driving,n_det\n";

// Three frames; frame 1 has no detections. One TP, one crowd-ignored, one FP.
const char kFrameRows[] =
  "0,101,2,2\n"
  "1,102,1,0\n"
  "2,103,0,1\n";
const char kDetectionRows[] =
  "0,101,1,0.999440849,1.91290283,9.1720314,426.688354,621.753723,1,0\n"
  "0,101,3,0.25,8.60207874e-05,226.341843,0.938971221,240.626907,0,1\n"
  "2,103,10,0.0500012413,0,0,5,5,0,0\n";

std::string frames_csv() {return std::string(kFrameHeader) + kFrameRows;}
std::string detections_csv() {return std::string(kDetHeader) + kDetectionRows;}

/// Fresh directory per test, removed afterwards.
class ReplayReaderTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    const auto * info = ::testing::UnitTest::GetInstance()->current_test_info();
    dir_ = fs::temp_directory_path() /
      (std::string("pcm_reader_") + info->test_suite_name() + "_" + info->name());
    fs::remove_all(dir_);
    fs::create_directories(dir_);
  }

  void TearDown() override {fs::remove_all(dir_);}

  std::string write_text(const std::string & name, const std::string & content) const
  {
    const fs::path path = dir_ / name;
    fs::create_directories(path.parent_path());
    std::ofstream out(path, std::ios::binary);
    out << content;
    return path.string();
  }

  std::string write_gzip(const std::string & name, const std::string & content) const
  {
    const fs::path path = dir_ / name;
    fs::create_directories(path.parent_path());
    gzFile file = gzopen(path.string().c_str(), "wb");
    EXPECT_NE(file, nullptr);
    EXPECT_EQ(
      gzwrite(file, content.data(), static_cast<unsigned>(content.size())),
      static_cast<int>(content.size()));
    EXPECT_EQ(gzclose(file), Z_OK);
    return path.string();
  }

  /// Reads frames_csv() together with the given detections text.
  std::vector<ReplayFrame> read_with_detections(const std::string & detections) const
  {
    return read_replay(write_text("d.csv", detections), write_text("f.csv", frames_csv()));
  }

  /// Expects a ReplayFormatError whose message contains every fragment.
  template<typename Fn>
  void expect_error(Fn fn, const std::vector<std::string> & fragments) const
  {
    try {
      fn();
      ADD_FAILURE() << "expected ReplayFormatError";
    } catch (const ReplayFormatError & error) {
      const std::string message = error.what();
      for (const auto & fragment : fragments) {
        EXPECT_NE(message.find(fragment), std::string::npos) <<
          "message '" << message << "' lacks '" << fragment << "'";
      }
    }
  }

  fs::path dir_;
};

}  // namespace

TEST_F(ReplayReaderTest, ReadsEveryColumnAndKeepsEmptyFrames)
{
  const auto frames = read_with_detections(detections_csv());
  ASSERT_EQ(frames.size(), 3u);

  const ReplayFrame & f0 = frames[0];
  EXPECT_EQ(f0.frame.index, 0u);
  EXPECT_EQ(f0.frame.image_id, 101);
  EXPECT_EQ(f0.n_gt_driving, 2);
  ASSERT_EQ(f0.frame.detections.size(), 2u);
  ASSERT_EQ(f0.labels.size(), 2u);
  EXPECT_EQ(f0.frame.detections[0].class_id, 1);
  EXPECT_DOUBLE_EQ(f0.frame.detections[0].score, 0.999440849);
  EXPECT_DOUBLE_EQ(f0.frame.detections[0].box.x_min, 1.91290283);
  EXPECT_DOUBLE_EQ(f0.frame.detections[0].box.y_min, 9.1720314);
  EXPECT_DOUBLE_EQ(f0.frame.detections[0].box.x_max, 426.688354);
  EXPECT_DOUBLE_EQ(f0.frame.detections[0].box.y_max, 621.753723);
  EXPECT_TRUE(f0.labels[0].tp);
  EXPECT_FALSE(f0.labels[0].ignored);
  // Scientific notation, as the export writes for tiny coordinates.
  EXPECT_DOUBLE_EQ(f0.frame.detections[1].box.x_min, 8.60207874e-05);
  EXPECT_FALSE(f0.labels[1].tp);
  EXPECT_TRUE(f0.labels[1].ignored);

  // An image with zero detections is still a frame.
  const ReplayFrame & f1 = frames[1];
  EXPECT_EQ(f1.frame.index, 1u);
  EXPECT_EQ(f1.frame.image_id, 102);
  EXPECT_EQ(f1.n_gt_driving, 1);
  EXPECT_TRUE(f1.frame.detections.empty());
  EXPECT_TRUE(f1.labels.empty());

  const ReplayFrame & f2 = frames[2];
  ASSERT_EQ(f2.frame.detections.size(), 1u);
  EXPECT_EQ(f2.frame.detections[0].class_id, 10);
  EXPECT_FALSE(f2.labels[0].tp);
  EXPECT_FALSE(f2.labels[0].ignored);
}

TEST_F(ReplayReaderTest, GzipAndPlainGiveTheSameFrames)
{
  write_gzip("evaluation/x.csv.gz", detections_csv());
  write_gzip("evaluation/x_frames.csv.gz", frames_csv());
  const auto gz = read_replay_condition(dir_.string(), "evaluation/x");
  const auto plain = read_with_detections(detections_csv());
  ASSERT_EQ(gz.size(), plain.size());
  for (std::size_t i = 0; i < gz.size(); ++i) {
    ASSERT_EQ(gz[i].frame.detections.size(), plain[i].frame.detections.size());
    EXPECT_EQ(gz[i].frame.image_id, plain[i].frame.image_id);
    for (std::size_t j = 0; j < gz[i].frame.detections.size(); ++j) {
      EXPECT_EQ(gz[i].frame.detections[j].score, plain[i].frame.detections[j].score);
      EXPECT_EQ(gz[i].labels[j].ignored, plain[i].labels[j].ignored);
    }
  }
}

TEST_F(ReplayReaderTest, AcceptsCrlfLineEndings)
{
  const std::string frames = "frame_index,image_id,n_gt_driving,n_det\r\n0,7,0,0\r\n";
  const std::string dets = "frame_index,image_id,class_id,score,x_min,y_min,x_max,y_max,tp,"
    "ignored\r\n";
  const auto result = read_replay(write_text("d.csv", dets), write_text("f.csv", frames));
  ASSERT_EQ(result.size(), 1u);
  EXPECT_EQ(result[0].frame.image_id, 7);
}

TEST_F(ReplayReaderTest, MissingFileIsAnError)
{
  expect_error(
    [&] {read_replay((dir_ / "nope.csv").string(), write_text("f.csv", frames_csv()));},
    {"nope.csv", "cannot open"});
}

TEST_F(ReplayReaderTest, TruncatedGzipIsAnError)
{
  const std::string path = write_gzip("d.csv.gz", detections_csv());
  fs::resize_file(path, fs::file_size(path) - 12);
  expect_error(
    [&] {read_replay(path, write_text("f.csv", frames_csv()));},
    {"d.csv.gz", "truncated or corrupt"});
}

TEST_F(ReplayReaderTest, WrongHeadersAreErrors)
{
  expect_error(
    [&] {
      read_with_detections("frame_index,image_id,class_id,score,x_min,y_min,x_max,y_max,tp\n");
    },
    {"d.csv:1", "unexpected header"});
  expect_error(
    [&] {read_replay(write_text("d.csv", detections_csv()), write_text("f.csv", ""));},
    {"f.csv", "empty file"});
  expect_error(
    [&] {read_replay(write_text("d.csv", detections_csv()), write_text("f.csv", kFrameHeader));},
    {"f.csv", "no frames"});
}

TEST_F(ReplayReaderTest, FramesFileErrors)
{
  const auto with_frames = [&](const std::string & rows) {
      read_replay(
        write_text("d.csv", kDetHeader),
        write_text("f.csv", std::string(kFrameHeader) + rows));
    };
  expect_error([&] {with_frames("1,101,0,0\n");}, {"f.csv:2", "out of order, expected 0"});
  expect_error(
    [&] {with_frames("0,101,0,0\n2,102,0,0\n");},
    {"f.csv:3", "out of order, expected 1"});
  expect_error([&] {with_frames("0,101,0,0\n1,101,0,0\n");}, {"f.csv:3", "appears twice"});
  expect_error([&] {with_frames("0,101,-1,0\n");}, {"n_gt_driving", "negative"});
  expect_error([&] {with_frames("0,101,0\n");}, {"expected 4 fields, got 3"});
  expect_error([&] {with_frames("0,1x1,0,0\n");}, {"image_id", "not an integer"});
  expect_error([&] {with_frames("0,101,0,0\n\n");}, {"f.csv:3", "expected 4 fields, got 1"});
}

TEST_F(ReplayReaderTest, DetectionRowErrors)
{
  const auto row = [&](const std::string & line) {
      read_with_detections(std::string(kDetHeader) + line + "\n");
    };
  expect_error([&] {row("3,104,1,0.5,0,0,1,1,0,0");}, {"d.csv:2", "not in frames file"});
  expect_error([&] {row("0,999,1,0.5,0,0,1,1,0,0");}, {"image_id 999 does not match"});
  expect_error([&] {row("0,101,1,1.5,0,0,1,1,0,0");}, {"score outside [0, 1]"});
  expect_error([&] {row("0,101,1,nan,0,0,1,1,0,0");}, {"score", "not a finite number"});
  expect_error([&] {row("0,101,1,0.5,0,0,1,1e999,0,0");}, {"y_max", "not a finite number"});
  expect_error([&] {row("0,101,1, 0.5,0,0,1,1,0,0");}, {"score", "not a finite number"});
  expect_error([&] {row("0,101,1,0.5,5,0,1,1,0,0");}, {"box has max below min"});
  expect_error([&] {row("0,101,1,0.5,0,0,1,1,2,0");}, {"column tp", "expected 0 or 1"});
  expect_error([&] {row("0,101,1,0.5,0,0,1,1,1,1");}, {"both tp and ignored"});
  expect_error([&] {row("0,101,1,0.5,0,0,1,1,0,0,7");}, {"expected 10 fields, got 11"});
}

TEST_F(ReplayReaderTest, DetectionsMustBeGroupedByFrameInOrder)
{
  const std::string dets = std::string(kDetHeader) +
    "2,103,10,0.5,0,0,5,5,0,0\n"
    "0,101,1,0.9,0,0,5,5,1,0\n";
  expect_error([&] {read_with_detections(dets);}, {"d.csv:3", "ascending order"});
}

TEST_F(ReplayReaderTest, DetectionCountMustMatchNDet)
{
  // Frame 0 says n_det = 2, but only one detection is present.
  const std::string dets = std::string(kDetHeader) +
    "0,101,1,0.9,0,0,5,5,1,0\n"
    "2,103,10,0.5,0,0,5,5,0,0\n";
  expect_error(
    [&] {read_with_detections(dets);},
    {"frame 0 has 1 detections", "n_det = 2"});
}
