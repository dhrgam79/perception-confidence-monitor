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

#include "confidence_monitor/replay_reader.hpp"

#include <zlib.h>

#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <system_error>
#include <unordered_set>
#include <utility>
#include <vector>

namespace confidence_monitor
{
namespace
{

// Column order written by tools/export_replay.py (docs/EXPORT.md).
constexpr std::string_view kDetectionsHeader =
  "frame_index,image_id,class_id,score,x_min,y_min,x_max,y_max,tp,ignored";
constexpr std::string_view kFramesHeader = "frame_index,image_id,n_gt_driving,n_det";
constexpr std::size_t kDetectionsFields = 10;
constexpr std::size_t kFramesFields = 4;

struct GzCloser
{
  void operator()(gzFile_s * file) const noexcept {gzclose(file);}
};

/// Reads a gzip or plain-text file line by line (zlib reads plain files
/// unchanged), keeping the line number for error messages.
class LineReader
{
public:
  explicit LineReader(std::string path)
  : path_(std::move(path)), file_(gzopen(path_.c_str(), "rb"))
  {
    if (!file_) {
      throw ReplayFormatError(path_ + ": cannot open file");
    }
  }

  /// Next line without its line ending; false at end of file.
  bool next(std::string & line)
  {
    line.clear();
    char buffer[4096];
    while (gzgets(file_.get(), buffer, static_cast<int>(sizeof(buffer))) != nullptr) {
      line += buffer;
      if (!line.empty() && line.back() == '\n') {
        break;
      }
    }
    int status = Z_OK;
    const char * message = gzerror(file_.get(), &status);
    if (status != Z_OK && status != Z_STREAM_END) {
      throw ReplayFormatError(
              path_ + ": read error after line " + std::to_string(line_number_) +
              " (" + message + "); the file may be truncated or corrupt");
    }
    if (line.empty()) {
      return false;
    }
    ++line_number_;
    if (line.back() == '\n') {
      line.pop_back();
    }
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    return true;
  }

  [[noreturn]] void fail(const std::string & message) const
  {
    throw ReplayFormatError(path_ + ":" + std::to_string(line_number_) + ": " + message);
  }

  const std::string & path() const noexcept {return path_;}

private:
  std::string path_;
  std::unique_ptr<gzFile_s, GzCloser> file_;
  std::size_t line_number_{0};
};

std::vector<std::string_view> split_fields(std::string_view line)
{
  std::vector<std::string_view> fields;
  std::size_t start = 0;
  while (true) {
    const std::size_t comma = line.find(',', start);
    if (comma == std::string_view::npos) {
      fields.push_back(line.substr(start));
      return fields;
    }
    fields.push_back(line.substr(start, comma - start));
    start = comma + 1;
  }
}

// std::from_chars is locale-independent and rejects trailing characters,
// unlike strtod/stoi, so "1.5x" or " 3" fail instead of being half-read.
std::int64_t parse_int(const LineReader & reader, std::string_view text, const char * column)
{
  std::int64_t value = 0;
  const auto result = std::from_chars(text.data(), text.data() + text.size(), value);
  if (text.empty() || result.ec != std::errc{} || result.ptr != text.data() + text.size()) {
    reader.fail(std::string("column ") + column + ": not an integer: '" + std::string(text) + "'");
  }
  return value;
}

double parse_double(const LineReader & reader, std::string_view text, const char * column)
{
  double value = 0.0;
  const auto result = std::from_chars(text.data(), text.data() + text.size(), value);
  if (text.empty() || result.ec != std::errc{} || result.ptr != text.data() + text.size() ||
    !std::isfinite(value))
  {
    reader.fail(
      std::string("column ") + column + ": not a finite number: '" + std::string(text) + "'");
  }
  return value;
}

std::int64_t parse_non_negative(
  const LineReader & reader, std::string_view text, const char * column)
{
  const std::int64_t value = parse_int(reader, text, column);
  if (value < 0) {
    reader.fail(std::string("column ") + column + ": negative value");
  }
  return value;
}

bool parse_flag(const LineReader & reader, std::string_view text, const char * column)
{
  if (text == "0") {
    return false;
  }
  if (text == "1") {
    return true;
  }
  reader.fail(
    std::string("column ") + column + ": expected 0 or 1, got '" + std::string(text) + "'");
}

void expect_header(LineReader & reader, std::string_view expected)
{
  std::string line;
  if (!reader.next(line)) {
    throw ReplayFormatError(reader.path() + ": empty file, expected a header line");
  }
  if (line != expected) {
    reader.fail("unexpected header '" + line + "', expected '" + std::string(expected) + "'");
  }
}

struct FrameRow
{
  std::int64_t image_id;
  std::int64_t n_gt_driving;
  std::int64_t n_det;
};

std::vector<FrameRow> read_frames(const std::string & path)
{
  LineReader reader(path);
  expect_header(reader, kFramesHeader);
  std::vector<FrameRow> rows;
  std::unordered_set<std::int64_t> seen_images;
  std::string line;
  while (reader.next(line)) {
    const auto fields = split_fields(line);
    if (fields.size() != kFramesFields) {
      reader.fail(
        "expected " + std::to_string(kFramesFields) + " fields, got " +
        std::to_string(fields.size()));
    }
    const std::int64_t frame_index = parse_non_negative(reader, fields[0], "frame_index");
    if (static_cast<std::size_t>(frame_index) != rows.size()) {
      reader.fail(
        "frame_index " + std::to_string(frame_index) + " out of order, expected " +
        std::to_string(rows.size()));
    }
    FrameRow row{};
    row.image_id = parse_int(reader, fields[1], "image_id");
    row.n_gt_driving = parse_non_negative(reader, fields[2], "n_gt_driving");
    row.n_det = parse_non_negative(reader, fields[3], "n_det");
    if (!seen_images.insert(row.image_id).second) {
      reader.fail("image_id " + std::to_string(row.image_id) + " appears twice");
    }
    rows.push_back(row);
  }
  if (rows.empty()) {
    throw ReplayFormatError(path + ": no frames");
  }
  return rows;
}

}  // namespace

std::vector<ReplayFrame> read_replay(
  const std::string & detections_path,
  const std::string & frames_path)
{
  const std::vector<FrameRow> rows = read_frames(frames_path);

  std::vector<ReplayFrame> frames(rows.size());
  for (std::size_t i = 0; i < rows.size(); ++i) {
    frames[i].frame.index = i;
    frames[i].frame.image_id = rows[i].image_id;
    frames[i].n_gt_driving = rows[i].n_gt_driving;
  }

  LineReader reader(detections_path);
  expect_header(reader, kDetectionsHeader);
  std::size_t previous_frame = 0;
  std::string line;
  while (reader.next(line)) {
    const auto fields = split_fields(line);
    if (fields.size() != kDetectionsFields) {
      reader.fail(
        "expected " + std::to_string(kDetectionsFields) + " fields, got " +
        std::to_string(fields.size()));
    }
    const auto frame_index =
      static_cast<std::size_t>(parse_non_negative(reader, fields[0], "frame_index"));
    if (frame_index >= frames.size()) {
      reader.fail(
        "frame_index " + std::to_string(frame_index) + " not in frames file (" +
        std::to_string(frames.size()) + " frames)");
    }
    if (frame_index < previous_frame) {
      reader.fail("detections are not grouped by frame_index in ascending order");
    }
    previous_frame = frame_index;
    ReplayFrame & target = frames[frame_index];
    const std::int64_t image_id = parse_int(reader, fields[1], "image_id");
    if (image_id != target.frame.image_id) {
      reader.fail(
        "image_id " + std::to_string(image_id) + " does not match frame " +
        std::to_string(frame_index) + " (image_id " + std::to_string(target.frame.image_id) +
        ")");
    }

    Detection detection;
    detection.class_id = parse_int(reader, fields[2], "class_id");
    detection.score = parse_double(reader, fields[3], "score");
    if (detection.score < 0.0 || detection.score > 1.0) {
      reader.fail("score outside [0, 1]");
    }
    detection.box.x_min = parse_double(reader, fields[4], "x_min");
    detection.box.y_min = parse_double(reader, fields[5], "y_min");
    detection.box.x_max = parse_double(reader, fields[6], "x_max");
    detection.box.y_max = parse_double(reader, fields[7], "y_max");
    if (detection.box.x_max < detection.box.x_min || detection.box.y_max < detection.box.y_min) {
      reader.fail("box has max below min");
    }

    DetectionLabel label;
    label.tp = parse_flag(reader, fields[8], "tp");
    label.ignored = parse_flag(reader, fields[9], "ignored");
    if (label.tp && label.ignored) {
      reader.fail("a detection cannot be both tp and ignored");
    }

    target.frame.detections.push_back(detection);
    target.labels.push_back(label);
  }

  for (std::size_t i = 0; i < frames.size(); ++i) {
    const auto expected = static_cast<std::size_t>(rows[i].n_det);
    const std::size_t actual = frames[i].frame.detections.size();
    if (actual != expected) {
      throw ReplayFormatError(
              detections_path + ": frame " + std::to_string(i) + " has " +
              std::to_string(actual) + " detections, but " + frames_path + " says n_det = " +
              std::to_string(expected));
    }
  }
  return frames;
}

std::vector<ReplayFrame> read_replay_condition(
  const std::string & replay_dir,
  const std::string & condition)
{
  const std::string base = replay_dir + "/" + condition;
  return read_replay(base + ".csv.gz", base + "_frames.csv.gz");
}

}  // namespace confidence_monitor
