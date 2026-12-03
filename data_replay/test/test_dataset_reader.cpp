#include "data_replay/dataset_reader.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>

namespace data_replay
{
namespace
{
class DatasetReaderTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    root_ = std::filesystem::temp_directory_path() / "data_replay_dataset_reader_test";
    std::filesystem::remove_all(root_);
    std::filesystem::create_directories(root_ / "csv");
  }

  void TearDown() override
  {
    std::filesystem::remove_all(root_);
  }

  void writeFile(const std::filesystem::path & path, const std::string & content)
  {
    std::ofstream output(path, std::ios::binary);
    output << content;
  }

  std::filesystem::path root_;
};

TEST_F(DatasetReaderTest, Reads300VehicleStatesInStampOrder)
{
  std::string csv = "\xEF\xBB\xBF记录时间戳_秒(record_ts_s),【运动-实际车速】_m_s\n";
  for (int i = 299; i >= 0; --i) {
    csv += std::to_string(1000 + i) + "," + std::to_string(static_cast<double>(i) / 10.0) + "\n";
  }
  writeFile(root_ / "csv/vehicle.csv", csv);
  writeFile(
    root_ / "manifest.yaml",
    R"(dataset: unit-test
version: 1
vehicle_id: vehicle-test
time_range: [1000, 1299]
clock_source: header_stamp
topics:
  - name: /vehicle/status/velocity_status
    type: autoware_vehicle_msgs/msg/VelocityReport
    index: csv/vehicle.csv
    time_col: record_ts_s
    field_map: {longitudinal_velocity: "【运动-实际车速】_m_s"}
    qos: {reliability: reliable, durability: volatile}
)");

  DatasetReader reader;
  ASSERT_TRUE(reader.load((root_ / "manifest.yaml").string())) << reader.lastError();
  ASSERT_EQ(reader.topicCount(), 1U);
  EXPECT_EQ(reader.dataset(), "unit-test");
  EXPECT_DOUBLE_EQ(reader.startStamp(), 1000.0);
  EXPECT_DOUBLE_EQ(reader.endStamp(), 1299.0);

  const auto * index = reader.findTopic("/vehicle/status/velocity_status");
  ASSERT_NE(index, nullptr);
  ASSERT_EQ(index->size(), 300U);
  EXPECT_TRUE(index->hasColumn("record_ts_s"));
  EXPECT_TRUE(index->hasColumn("【运动-实际车速】_m_s"));
  for (size_t i = 0; i < index->size(); ++i) {
    const auto & row = index->at(i);
    EXPECT_DOUBLE_EQ(row.stamp, 1000.0 + static_cast<double>(i));
    EXPECT_EQ(index->value(row, "record_ts_s"), std::to_string(1000 + i));
    EXPECT_EQ(
      index->value(row, "【运动-实际车速】_m_s"),
      std::to_string(static_cast<double>(i) / 10.0));
  }
  EXPECT_EQ(index->lowerBound(999.0), 0U);
  EXPECT_EQ(index->lowerBound(1009.5), 10U);
  EXPECT_EQ(index->lowerBound(1300.0), 300U);

  const auto first_batch = reader.nextBatch(1009.5);
  ASSERT_EQ(first_batch.size(), 10U);
  for (size_t i = 0; i < first_batch.size(); ++i) {
    EXPECT_DOUBLE_EQ(first_batch[i].stamp, 1000.0 + static_cast<double>(i));
  }
  EXPECT_EQ(reader.nextBatch(1299.0).size(), 290U);
  EXPECT_TRUE(reader.nextBatch(2000.0).empty());
}

TEST_F(DatasetReaderTest, RejectsUnknownTimeColumn)
{
  writeFile(root_ / "csv/vehicle.csv", "\xEF\xBB\xBF记录时间戳_秒(record_ts_s)\n1000\n");
  writeFile(
    root_ / "manifest.yaml",
    R"(dataset: invalid-test
version: 1
vehicle_id: vehicle-test
time_range: [1000, 1001]
clock_source: header_stamp
topics:
  - name: /vehicle/status/velocity_status
    type: autoware_vehicle_msgs/msg/VelocityReport
    index: csv/vehicle.csv
    time_col: missing_time
)");

  DatasetReader reader;
  EXPECT_FALSE(reader.load((root_ / "manifest.yaml").string()));
  EXPECT_NE(reader.lastError().find("missing_time"), std::string::npos);
  EXPECT_EQ(reader.topicCount(), 0U);
}

TEST(DataSampleTest, LoadsActualManifest)
{
  const char * sample_root = std::getenv("DATA_REPLAY_SAMPLE_ROOT");
  if (!sample_root) {
    GTEST_SKIP() << "未设置 DATA_REPLAY_SAMPLE_ROOT";
  }

  DatasetReader reader;
  const std::string manifest =
    (std::filesystem::path(sample_root) / "manifest.yaml").string();
  ASSERT_TRUE(reader.load(manifest)) << reader.lastError();
  EXPECT_EQ(reader.pointcloudMode(), "image");
  EXPECT_EQ(reader.topicCount(), 5U);
  ASSERT_NE(reader.findTopic("/vehicle/status/velocity_status"), nullptr);
  EXPECT_EQ(reader.findTopic("/vehicle/status/velocity_status")->size(), 299U);
  ASSERT_NE(reader.findTopic("/rslidar_points_back"), nullptr);
  EXPECT_EQ(reader.findTopic("/rslidar_points_back")->size(), 302U);
  ASSERT_NE(reader.findTopic("/cam6/compressed"), nullptr);
  EXPECT_FALSE(reader.findTopic("/cam6/compressed")->empty());
}

TEST(DataSampleTest, ReadsPointCloudIndexUnder100Milliseconds)
{
  const char * sample_root = std::getenv("DATA_REPLAY_SAMPLE_ROOT");
  if (!sample_root) {
    GTEST_SKIP() << "未设置 DATA_REPLAY_SAMPLE_ROOT";
  }

  const std::string csv =
    (std::filesystem::path(sample_root) / "csv/pointcloud_timestamps.csv").string();
  TopicIndex all_points("/all_points", "sensor_msgs/msg/PointCloud2");
  std::string error;
  const auto start = std::chrono::steady_clock::now();
  ASSERT_TRUE(all_points.load(csv, "header_stamp_s", TopicFilter{}, &error)) << error;
  const auto end = std::chrono::steady_clock::now();
  const double elapsed_ms = std::chrono::duration<double, std::milli>(end - start).count();
  EXPECT_EQ(all_points.size(), 1502U);
  EXPECT_LT(elapsed_ms, 100.0);

  TopicIndex back_points("/rslidar_points_back", "sensor_msgs/msg/PointCloud2");
  ASSERT_TRUE(back_points.load(
    csv, "header_stamp_s", TopicFilter{"ros_topic", "/rslidar_points_back"}, &error)) << error;
  EXPECT_EQ(back_points.size(), 302U);
  std::cout << std::fixed << std::setprecision(3)
            << "pointcloud_index_rows=" << all_points.size()
            << " load_time_ms=" << elapsed_ms << std::endl;
}
}  // namespace
}  // namespace data_replay
