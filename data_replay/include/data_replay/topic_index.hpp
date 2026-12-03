#ifndef DATA_REPLAY__TOPIC_INDEX_HPP_
#define DATA_REPLAY__TOPIC_INDEX_HPP_

#include <cstddef>
#include <string>
#include <unordered_map>
#include <vector>

namespace data_replay
{

struct Row
{
  double stamp{0.0};
  std::vector<std::string> values;
};

struct TopicFilter
{
  std::string column;
  std::string value;
};

class TopicIndex
{
public:
  TopicIndex() = default;
  TopicIndex(std::string name, std::string type);

  bool load(
    const std::string & csv_path, const std::string & time_col,
    const TopicFilter & filter = TopicFilter{}, std::string * error = nullptr);

  size_t lowerBound(double stamp) const;
  const Row & at(size_t i) const;
  size_t size() const;
  bool empty() const;

  const std::string & name() const;
  const std::string & type() const;
  bool hasColumn(const std::string & column) const;
  const std::string & value(const Row & row, const std::string & column) const;

private:
  size_t columnIndex(const std::string & column) const;
  void buildColumnLookup();

  std::string name_;
  std::string type_;
  std::vector<std::string> headers_;
  std::unordered_map<std::string, size_t> columns_;
  std::unordered_map<std::string, size_t> aliases_;
  std::vector<Row> rows_;
};

}  // namespace data_replay

#endif  // DATA_REPLAY__TOPIC_INDEX_HPP_
