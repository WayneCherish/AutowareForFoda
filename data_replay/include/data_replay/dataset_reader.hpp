#ifndef DATA_REPLAY__DATASET_READER_HPP_
#define DATA_REPLAY__DATASET_READER_HPP_

#include "data_replay/topic_index.hpp"

#include <cstddef>
#include <string>
#include <unordered_map>
#include <vector>

namespace data_replay
{

struct QosConfig
{
  std::string reliability{"reliable"};
  std::string durability{"volatile"};
};

struct DataColumn
{
  std::string file;
  std::string seek_col;
};

struct TopicConfig
{
  std::string name;
  std::string type;
  std::string index;
  std::string time_col;
  std::unordered_map<std::string, std::string> field_map;
  std::string parser;
  DataColumn data_col;
  std::string frame_id_col;
  TopicFilter filter;
  QosConfig qos;
};

struct Event
{
  const TopicIndex * topic_index{nullptr};
  size_t row_index{0};
  double stamp{0.0};
};

class DatasetReader
{
public:
  bool load(const std::string & manifest_path);
  std::vector<Event> nextBatch(double up_to_stamp);
  double startStamp() const;
  double endStamp() const;

  const std::string & dataset() const;
  const std::string & pointcloudMode() const;
  const std::string & lastError() const;
  size_t topicCount() const;
  const TopicIndex * findTopic(const std::string & name) const;
  const TopicConfig * findTopicConfig(const std::string & name) const;

private:
  struct TopicEntry
  {
    TopicConfig config;
    TopicIndex index;
    size_t cursor{0};
  };

  void clear();

  std::string dataset_;
  std::string pointcloud_mode_{"pcd"};
  std::string last_error_;
  double start_stamp_{0.0};
  double end_stamp_{0.0};
  std::vector<TopicEntry> entries_;
};

}  // namespace data_replay

#endif  // DATA_REPLAY__DATASET_READER_HPP_
