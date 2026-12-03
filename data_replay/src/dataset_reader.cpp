#include "data_replay/dataset_reader.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <unordered_set>
#include <utility>

namespace data_replay
{
namespace
{
constexpr size_t kNpos = std::numeric_limits<size_t>::max();

bool parseCsv(
  std::istream & input, std::vector<std::vector<std::string>> & records, std::string & error)
{
  records.clear();
  std::vector<std::string> record;
  std::string field;
  bool in_quotes = false;
  char c = '\0';

  while (input.get(c)) {
    if (in_quotes) {
      if (c == '"') {
        if (input.peek() == '"') {
          input.get(c);
          field.push_back('"');
        } else {
          in_quotes = false;
        }
      } else {
        field.push_back(c);
      }
      continue;
    }

    if (c == '"' && field.empty()) {
      in_quotes = true;
    } else if (c == ',') {
      record.push_back(std::move(field));
      field.clear();
    } else if (c == '\n') {
      if (!field.empty() && field.back() == '\r') {
        field.pop_back();
      }
      record.push_back(std::move(field));
      field.clear();
      if (record.size() != 1 || !record.front().empty()) {
        records.push_back(std::move(record));
      }
      record.clear();
    } else {
      field.push_back(c);
    }
  }

  if (in_quotes) {
    error = "CSV 存在未闭合的引号";
    return false;
  }
  if (!field.empty() || !record.empty()) {
    if (!field.empty() && field.back() == '\r') {
      field.pop_back();
    }
    record.push_back(std::move(field));
    records.push_back(std::move(record));
  }
  return true;
}

template<typename T>
T requiredValue(const YAML::Node & node, const std::string & key)
{
  if (!node[key]) {
    throw std::runtime_error("manifest 缺少字段: " + key);
  }
  return node[key].as<T>();
}

void requireColumn(const TopicIndex & index, const std::string & column, const std::string & usage)
{
  if (column.empty() || !index.hasColumn(column)) {
    throw std::runtime_error(
            "话题 " + index.name() + " 的 " + usage + " 找不到 CSV 列: " + column);
  }
}

TopicConfig parseTopicConfig(const YAML::Node & node)
{
  TopicConfig config;
  config.name = requiredValue<std::string>(node, "name");
  config.type = requiredValue<std::string>(node, "type");
  config.index = requiredValue<std::string>(node, "index");
  config.time_col = requiredValue<std::string>(node, "time_col");

  if (config.name.empty() || config.name.front() != '/') {
    throw std::runtime_error("话题 name 必须是以 / 开头的非空字符串");
  }
  if (config.type.empty() || config.index.empty() || config.time_col.empty()) {
    throw std::runtime_error("话题 " + config.name + " 的 type/index/time_col 不能为空");
  }

  if (node["field_map"]) {
    if (!node["field_map"].IsMap()) {
      throw std::runtime_error("话题 " + config.name + " 的 field_map 必须是映射");
    }
    for (const auto & item : node["field_map"]) {
      config.field_map.emplace(item.first.as<std::string>(), item.second.as<std::string>());
    }
  }
  if (node["parser"]) {
    config.parser = node["parser"].as<std::string>();
  }
  if (node["frame_id_col"]) {
    config.frame_id_col = node["frame_id_col"].as<std::string>();
  }
  if (node["data_col"]) {
    const auto data_col = node["data_col"];
    if (data_col.IsScalar()) {
      config.data_col.file = data_col.as<std::string>();
    } else if (data_col.IsMap()) {
      config.data_col.file = requiredValue<std::string>(data_col, "file");
      config.data_col.seek_col = requiredValue<std::string>(data_col, "seek_col");
    } else {
      throw std::runtime_error("话题 " + config.name + " 的 data_col 必须是字符串或映射");
    }
  }
  if (node["filter"]) {
    const auto filter = node["filter"];
    if (!filter.IsMap()) {
      throw std::runtime_error("话题 " + config.name + " 的 filter 必须是映射");
    }
    config.filter.column = requiredValue<std::string>(filter, "column");
    config.filter.value = requiredValue<std::string>(filter, "value");
  }
  if (node["qos"]) {
    const auto qos = node["qos"];
    if (!qos.IsMap()) {
      throw std::runtime_error("话题 " + config.name + " 的 qos 必须是映射");
    }
    config.qos.reliability = requiredValue<std::string>(qos, "reliability");
    config.qos.durability = requiredValue<std::string>(qos, "durability");
    if (config.qos.reliability != "reliable" && config.qos.reliability != "best_effort") {
      throw std::runtime_error("话题 " + config.name + " 的 reliability 无效");
    }
    if (config.qos.durability != "volatile" && config.qos.durability != "transient_local") {
      throw std::runtime_error("话题 " + config.name + " 的 durability 无效");
    }
  }
  return config;
}
}  // namespace

TopicIndex::TopicIndex(std::string name, std::string type)
: name_(std::move(name)), type_(std::move(type))
{
}

bool TopicIndex::load(
  const std::string & csv_path, const std::string & time_col, const TopicFilter & filter,
  std::string * error)
{
  if (error) {
    error->clear();
  }
  rows_.clear();
  headers_.clear();
  columns_.clear();
  aliases_.clear();

  auto fail = [&](const std::string & message) {
    rows_.clear();
    if (error) {
      *error = message;
    }
    return false;
  };

  std::ifstream input(csv_path, std::ios::binary);
  if (!input) {
    return fail("无法打开 CSV: " + csv_path);
  }

  std::vector<std::vector<std::string>> records;
  std::string parse_error;
  if (!parseCsv(input, records, parse_error)) {
    return fail(csv_path + ": " + parse_error);
  }
  if (records.empty()) {
    return fail("CSV 缺少表头: " + csv_path);
  }

  headers_ = std::move(records.front());
  records.erase(records.begin());
  if (!headers_.empty() && headers_.front().size() >= 3 &&
    static_cast<unsigned char>(headers_.front()[0]) == 0xEF &&
    static_cast<unsigned char>(headers_.front()[1]) == 0xBB &&
    static_cast<unsigned char>(headers_.front()[2]) == 0xBF)
  {
    headers_.front().erase(0, 3);
  }
  for (const auto & header : headers_) {
    if (header.empty()) {
      return fail("CSV 存在空列名: " + csv_path);
    }
  }
  buildColumnLookup();

  const size_t time_index = columnIndex(time_col);
  if (time_index == kNpos) {
    return fail("CSV 找不到时间列 " + time_col + ": " + csv_path);
  }
  size_t filter_index = kNpos;
  if (!filter.column.empty()) {
    filter_index = columnIndex(filter.column);
    if (filter_index == kNpos) {
      return fail("CSV 找不到过滤列 " + filter.column + ": " + csv_path);
    }
  }

  for (size_t i = 0; i < records.size(); ++i) {
    auto & fields = records[i];
    if (fields.size() != headers_.size()) {
      return fail(
              csv_path + " 第 " + std::to_string(i + 2) + " 行列数不匹配，期望 " +
              std::to_string(headers_.size()) + "，实际 " + std::to_string(fields.size()));
    }
    if (filter_index != kNpos && fields[filter_index] != filter.value) {
      continue;
    }

    double stamp = 0.0;
    size_t consumed = 0;
    try {
      stamp = std::stod(fields[time_index], &consumed);
    } catch (const std::exception &) {
      return fail(csv_path + " 第 " + std::to_string(i + 2) + " 行时间戳无效");
    }
    if (consumed != fields[time_index].size() || !std::isfinite(stamp)) {
      return fail(csv_path + " 第 " + std::to_string(i + 2) + " 行时间戳无效");
    }
    rows_.push_back(Row{stamp, std::move(fields)});
  }

  if (rows_.empty()) {
    return fail("CSV 索引没有匹配的数据行: " + csv_path);
  }
  std::stable_sort(rows_.begin(), rows_.end(), [](const Row & lhs, const Row & rhs) {
    return lhs.stamp < rhs.stamp;
  });
  return true;
}

void TopicIndex::buildColumnLookup()
{
  for (size_t i = 0; i < headers_.size(); ++i) {
    const auto [it, inserted] = columns_.emplace(headers_[i], i);
    if (!inserted) {
      it->second = kNpos;
    }

    const size_t open = headers_[i].rfind('(');
    if (open == std::string::npos || headers_[i].back() != ')') {
      continue;
    }
    const std::string base = headers_[i].substr(0, open);
    const std::string alias = headers_[i].substr(open + 1, headers_[i].size() - open - 2);
    for (const auto & ref : {base, alias}) {
      if (ref.empty() || columns_.count(ref)) {
        continue;
      }
      const auto [alias_it, alias_inserted] = aliases_.emplace(ref, i);
      if (!alias_inserted && alias_it->second != i) {
        alias_it->second = kNpos;
      }
    }
  }
}

size_t TopicIndex::columnIndex(const std::string & column) const
{
  const auto exact = columns_.find(column);
  if (exact != columns_.end()) {
    return exact->second;
  }
  const auto alias = aliases_.find(column);
  return alias == aliases_.end() ? kNpos : alias->second;
}

size_t TopicIndex::lowerBound(double stamp) const
{
  return std::distance(
    rows_.begin(), std::lower_bound(rows_.begin(), rows_.end(), stamp,
    [](const Row & row, double value) {return row.stamp < value;}));
}

const Row & TopicIndex::at(size_t i) const
{
  return rows_.at(i);
}

size_t TopicIndex::size() const
{
  return rows_.size();
}

bool TopicIndex::empty() const
{
  return rows_.empty();
}

const std::string & TopicIndex::name() const
{
  return name_;
}

const std::string & TopicIndex::type() const
{
  return type_;
}

bool TopicIndex::hasColumn(const std::string & column) const
{
  return columnIndex(column) != kNpos;
}

const std::string & TopicIndex::value(const Row & row, const std::string & column) const
{
  static const std::string empty;
  const size_t index = columnIndex(column);
  if (index == kNpos || index >= row.values.size()) {
    return empty;
  }
  return row.values[index];
}

bool DatasetReader::load(const std::string & manifest_path)
{
  clear();
  try {
    const YAML::Node root = YAML::LoadFile(manifest_path);
    if (!root.IsMap()) {
      throw std::runtime_error("manifest 顶层必须是映射");
    }

    dataset_ = requiredValue<std::string>(root, "dataset");
    requiredValue<std::string>(root, "vehicle_id");
    if (requiredValue<int>(root, "version") != 1) {
      throw std::runtime_error("不支持的 manifest version");
    }
    if (requiredValue<std::string>(root, "clock_source") != "header_stamp") {
      throw std::runtime_error("clock_source 必须为 header_stamp");
    }
    if (root["pointcloud_mode"]) {
      pointcloud_mode_ = root["pointcloud_mode"].as<std::string>();
    }
    if (pointcloud_mode_ != "pcd" && pointcloud_mode_ != "image") {
      throw std::runtime_error("pointcloud_mode 必须为 pcd 或 image");
    }

    const auto time_range = root["time_range"];
    if (!time_range || !time_range.IsSequence() || time_range.size() != 2) {
      throw std::runtime_error("time_range 必须包含起点和终点");
    }
    const double range_start = time_range[0].as<double>();
    const double range_end = time_range[1].as<double>();
    if (!std::isfinite(range_start) || !std::isfinite(range_end) || range_start > range_end) {
      throw std::runtime_error("time_range 时间无效");
    }

    const auto topics = root["topics"];
    if (!topics || !topics.IsSequence() || topics.size() == 0) {
      throw std::runtime_error("topics 必须是非空数组");
    }

    const std::filesystem::path dataset_root =
      std::filesystem::absolute(std::filesystem::path(manifest_path).parent_path());
    std::vector<TopicEntry> entries;
    entries.reserve(topics.size());
    std::unordered_set<std::string> topic_names;
    double start_stamp = std::numeric_limits<double>::max();
    double end_stamp = std::numeric_limits<double>::lowest();

    for (const auto & topic_node : topics) {
      TopicEntry entry;
      entry.config = parseTopicConfig(topic_node);
      if (!topic_names.insert(entry.config.name).second) {
        throw std::runtime_error("manifest 存在重复话题: " + entry.config.name);
      }
      const std::filesystem::path index_path(entry.config.index);
      if (index_path.is_absolute()) {
        throw std::runtime_error("话题 " + entry.config.name + " 的 index 必须是相对路径");
      }

      entry.index = TopicIndex(entry.config.name, entry.config.type);
      std::string index_error;
      if (!entry.index.load(
          (dataset_root / index_path).string(), entry.config.time_col, entry.config.filter,
          &index_error))
      {
        throw std::runtime_error(index_error);
      }

      for (const auto & field : entry.config.field_map) {
        requireColumn(entry.index, field.second, "field_map");
      }
      if (!entry.config.frame_id_col.empty()) {
        requireColumn(entry.index, entry.config.frame_id_col, "frame_id_col");
      }
      if (!entry.config.data_col.file.empty()) {
        requireColumn(entry.index, entry.config.data_col.file, "data_col");
      }
      if (!entry.config.data_col.seek_col.empty()) {
        requireColumn(entry.index, entry.config.data_col.seek_col, "seek_col");
      }

      const double topic_start = entry.index.at(0).stamp;
      const double topic_end = entry.index.at(entry.index.size() - 1).stamp;
      if (topic_start < range_start || topic_end > range_end) {
        throw std::runtime_error("话题 " + entry.config.name + " 的时间戳超出 time_range");
      }
      start_stamp = std::min(start_stamp, topic_start);
      end_stamp = std::max(end_stamp, topic_end);
      entries.push_back(std::move(entry));
    }

    entries_ = std::move(entries);
    start_stamp_ = start_stamp;
    end_stamp_ = end_stamp;
    return true;
  } catch (const std::exception & e) {
    const std::string message = e.what();
    clear();
    last_error_ = message;
    return false;
  }
}

std::vector<Event> DatasetReader::nextBatch(double up_to_stamp)
{
  std::vector<Event> events;
  if (!std::isfinite(up_to_stamp)) {
    return events;
  }

  for (auto & entry : entries_) {
    while (entry.cursor < entry.index.size() && entry.index.at(entry.cursor).stamp <= up_to_stamp) {
      events.push_back(Event{&entry.index, entry.cursor, entry.index.at(entry.cursor).stamp});
      ++entry.cursor;
    }
  }
  std::stable_sort(events.begin(), events.end(), [](const Event & lhs, const Event & rhs) {
    if (lhs.stamp != rhs.stamp) {
      return lhs.stamp < rhs.stamp;
    }
    if (lhs.topic_index->name() != rhs.topic_index->name()) {
      return lhs.topic_index->name() < rhs.topic_index->name();
    }
    return lhs.row_index < rhs.row_index;
  });
  return events;
}

double DatasetReader::startStamp() const
{
  return start_stamp_;
}

double DatasetReader::endStamp() const
{
  return end_stamp_;
}

const std::string & DatasetReader::dataset() const
{
  return dataset_;
}

const std::string & DatasetReader::pointcloudMode() const
{
  return pointcloud_mode_;
}

const std::string & DatasetReader::lastError() const
{
  return last_error_;
}

size_t DatasetReader::topicCount() const
{
  return entries_.size();
}

const TopicIndex * DatasetReader::findTopic(const std::string & name) const
{
  for (const auto & entry : entries_) {
    if (entry.index.name() == name) {
      return &entry.index;
    }
  }
  return nullptr;
}

const TopicConfig * DatasetReader::findTopicConfig(const std::string & name) const
{
  for (const auto & entry : entries_) {
    if (entry.config.name == name) {
      return &entry.config;
    }
  }
  return nullptr;
}

void DatasetReader::clear()
{
  dataset_.clear();
  pointcloud_mode_ = "pcd";
  last_error_.clear();
  start_stamp_ = 0.0;
  end_stamp_ = 0.0;
  entries_.clear();
}

}  // namespace data_replay
