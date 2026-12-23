// 闸机感知 C++ TensorRT 节点（Orin 部署版）。
//
// 与 Python 原型 gate_detector_node.py 接口一致：
//   订阅 image_topic（sensor_msgs/Image），检测闸机开/关，
//   时序确认后发布 gate_open_topic（std_msgs/String，"left"/"right"）。
//
// 编译条件：需要 TensorRT（find_package(TensorRT)）。开发机无 TRT 时
// CMakeLists 会自动跳过本目标，不影响 Python 原型编译。
//
// 状态机与 Python 版一致：连续 confirm_frames_ 帧一致才翻转，
// 低置信度帧不参与确认。

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <NvInfer.h>
#include <cuda_runtime_api.h>
#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>

namespace
{

constexpr int kInputSize = 640;  // 与 export_onnx.py 的 --imgsz 一致

class TrtLogger : public nvinfer1::ILogger
{
public:
  void log(Severity severity, const char * msg) noexcept override
  {
    if (severity <= Severity::kWARNING) {
      RCLCPP_WARN(rclcpp::get_logger("trt"), "%s", msg);
    }
  }
};

struct Detection
{
  int class_id{0};
  float confidence{0.f};
  float x1{0.f}, y1{0.f}, x2{0.f}, y2{0.f};
};

struct GateState
{
  std::string gate_id;
  int confirm_frames{5};
  float min_confidence{0.5f};
  std::string state{"unknown"};
  std::string candidate{"unknown"};
  int candidate_count{0};
};

// 解析类别名 → (gate_id, state_label)，与 Python 版 gate_detector_node.py 一致。
// 支持 gate_left_open / gate_right_closed（按左右分组），
// 或 gate_open / gate_closed（单闸机，退化为 gate_id="front"）。
void parse_class_name(
  const std::string & name, std::string & gate_id, std::string & state_label)
{
  std::vector<std::string> parts;
  std::string cur;
  for (char ch : name) {
    if (ch == '_') {
      if (!cur.empty()) {
        parts.push_back(cur);
        cur.clear();
      }
    } else {
      cur.push_back(ch);
    }
  }
  if (!cur.empty()) {
    parts.push_back(cur);
  }
  // 形如 gate_<pos>_<state>，且 pos ∈ {left, right}
  if (parts.size() >= 3 && (parts[1] == "left" || parts[1] == "right")) {
    gate_id = parts[1];
    state_label = parts[2];
    return;
  }
  // 退化：gate_<state> 或任意 → 单闸机 front
  gate_id = "front";
  state_label = (parts.size() >= 2) ? parts[1] : parts[0];
}

// ---------------- YOLO 后处理（端点解码 + NMS） ----------------
// ultralytics 导出的 ONNX 输出为 [1, 4+nc, 8400]（anchor-free）。
// 这里假设导出时已带非极大值抑制（end2end）或在此处手工 NMS。
class YoloPostprocessor
{
public:
  explicit YoloPostprocessor(int num_classes, float conf_thr)
  : num_classes_(num_classes), conf_thr_(conf_thr) {}

  std::vector<Detection> decode(const float * data, int rows, int cols) const
  {
    std::vector<Detection> out;
    // data 布局 [1, 4+nc, num_anchors]；rows=4+nc, cols=num_anchors
    for (int a = 0; a < cols; ++a) {
      float best_score = 0.f;
      int best_cls = -1;
      for (int c = 0; c < num_classes_; ++c) {
        const float score = data[(4 + c) * cols + a];
        if (score > best_score) {
          best_score = score;
          best_cls = c;
        }
      }
      if (best_cls < 0 || best_score < conf_thr_) {
        continue;
      }
      // cx, cy, w, h（像素坐标，模型输入 640x640）
      const float cx = data[0 * cols + a];
      const float cy = data[1 * cols + a];
      const float w = data[2 * cols + a];
      const float h = data[3 * cols + a];
      Detection d;
      d.class_id = best_cls;
      d.confidence = best_score;
      d.x1 = cx - w * 0.5f;
      d.y1 = cy - h * 0.5f;
      d.x2 = cx + w * 0.5f;
      d.y2 = cy + h * 0.5f;
      out.push_back(d);
    }
    return out;
  }

private:
  int num_classes_;
  float conf_thr_;
};

class GateDetectorTrtNode : public rclcpp::Node
{
public:
  GateDetectorTrtNode() : rclcpp::Node("gate_detector_trt")
  {
    declare_parameter<std::string>("engine_path", "");
    declare_parameter<std::string>("image_topic", "/gate/perception/image_in");
    declare_parameter<std::string>("gate_open_topic", "/gate/open");
    declare_parameter<int>("confirm_frames", 5);
    declare_parameter<double>("min_confidence", 0.5);
    declare_parameter<std::vector<std::string>>(
      "class_names", std::vector<std::string>{
        "gate_left_open", "gate_left_closed",
        "gate_right_open", "gate_right_closed"});

    const std::string engine_path = get_parameter("engine_path").as_string();
    if (engine_path.empty()) {
      RCLCPP_FATAL(get_logger(), "engine_path 未配置（.engine/.plan 文件）");
      throw std::runtime_error("engine_path empty");
    }

    load_engine(engine_path);

    class_names_ = get_parameter("class_names").as_string_array();
    if (static_cast<int>(class_names_.size()) != num_classes_) {
      RCLCPP_WARN(
        get_logger(),
        "class_names 数量(%zu) 与引擎类别数(%d) 不一致，请核对训练类别顺序",
        class_names_.size(), num_classes_);
    }
    // 按类别名解析出的 gate_id 建立状态机（left/right 分组，或 front 单闸机）。
    const int confirm_frames = get_parameter("confirm_frames").as_int();
    const float min_confidence =
      static_cast<float>(get_parameter("min_confidence").as_double());
    for (const auto & name : class_names_) {
      std::string gate_id, state_label;
      parse_class_name(name, gate_id, state_label);
      auto it = gates_.find(gate_id);
      if (it == gates_.end()) {
        GateState st;
        st.gate_id = gate_id;
        st.confirm_frames = confirm_frames;
        st.min_confidence = min_confidence;
        gates_[gate_id] = st;
      }
    }

    pub_gate_ = create_publisher<std_msgs::msg::String>(
      get_parameter("gate_open_topic").as_string(), 10);
    sub_image_ = image_transport::create_subscription(
      this, get_parameter("image_topic").as_string(),
      std::bind(&GateDetectorTrtNode::on_image, this, std::placeholders::_1),
      "raw", rmw_qos_profile_sensor_data);

    RCLCPP_INFO(get_logger(), "gate_detector_trt ready: engine=%s gates=%zu",
                engine_path.c_str(), gates_.size());
  }

private:
  void load_engine(const std::string & path)
  {
    std::ifstream file(path, std::ios::binary);
    if (!file) {
      throw std::runtime_error("无法打开 engine 文件: " + path);
    }
    std::vector<char> buffer((std::istreambuf_iterator<char>(file)),
                             std::istreambuf_iterator<char>());
    TrtLogger logger;
    runtime_ = nvinfer1::createInferRuntime(logger);
    engine_ = runtime_->deserializeCudaEngine(buffer.data(), buffer.size());
    if (!engine_) {
      throw std::runtime_error("engine 反序列化失败（确认 TRT 版本与构建机一致）");
    }
    context_ = engine_->createExecutionContext();
    // 输入输出绑定；输出维度按引擎实际形状读取，避免硬编码类数/锚点数。
    // YOLO anchor-free：output [1, 4+nc, num_anchors]。
    for (int i = 0; i < engine_->getNbIOTensors(); ++i) {
      const char * name = engine_->getIOTensorName(i);
      const auto mode = engine_->getTensorIOMode(name);
      if (mode == nvinfer1::TensorIOMode::kINPUT) {
        input_name_ = name;
        const auto dims = engine_->getTensorShape(name);
        input_size_ = dims.d[2] * dims.d[3];
      } else {
        output_name_ = name;
        const auto dims = engine_->getTensorShape(name);
        // dims.d[0]=batch(1), d[1]=4+nc, d[2]=num_anchors
        const int rows = dims.d[1];
        const int cols = dims.d[2];
        num_classes_ = rows - 4;
        num_anchors_ = cols;
        if (num_classes_ <= 0 || num_anchors_ <= 0) {
          throw std::runtime_error(
            "输出张量形状异常，期望 [1,4+nc,anchors]，实际 [" +
            std::to_string(dims.d[0]) + "," + std::to_string(rows) + "," +
            std::to_string(cols) + "]");
        }
        output_elems_ = static_cast<size_t>(rows) * cols;
        RCLCPP_INFO(
          get_logger(), "engine output [%dx%d] -> num_classes=%d anchors=%d",
          rows, cols, num_classes_, num_anchors_);
      }
    }
    if (num_classes_ <= 0) {
      throw std::runtime_error("未找到输出张量维度信息");
    }
    cudaMalloc(&input_buf_, input_size_ * 3 * sizeof(float));
    cudaMalloc(&output_buf_, output_elems_ * sizeof(float));
    cudaStreamCreate(&stream_);
  }

  void on_image(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvShare(msg, "bgr8");
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_WARN(get_logger(), "cv_bridge: %s", e.what());
      return;
    }
    // 预处理：resize 640x640 + BGR→RGB + /255 + CHW（与 export 时一致）
    cv::Mat resized;
    cv::resize(cv_ptr->image, resized, cv::Size(kInputSize, kInputSize));
    cv::Mat rgb;
    cv::cvtColor(resized, rgb, cv::COLOR_BGR2RGB);
    std::vector<float> host(input_size_ * 3);
    for (int c = 0; c < 3; ++c) {
      for (int y = 0; y < kInputSize; ++y) {
        const auto * row = rgb.ptr<cv::Vec3b>(y);
        for (int x = 0; x < kInputSize; ++x) {
          host[c * input_size_ * kInputSize + y * kInputSize + x] =
            static_cast<float>(row[x][c]) / 255.0f;
        }
      }
    }
    cudaMemcpy(input_buf_, host.data(), host.size() * sizeof(float), cudaMemcpyHostToDevice);

    void * bindings[] = {input_buf_, output_buf_};
    context_->setTensorAddress(input_name_.c_str(), input_buf_);
    context_->setTensorAddress(output_name_.c_str(), output_buf_);
    context_->enqueueV3(*stream_);
    host.resize(output_elems_);
    cudaMemcpy(
      host.data(), output_buf_, output_elems_ * sizeof(float), cudaMemcpyDeviceToHost);

    const float conf_thr = static_cast<float>(get_parameter("min_confidence").as_double());
    YoloPostprocessor post(num_classes_, conf_thr);
    const auto dets = post.decode(host.data(), 4 + num_classes_, num_anchors_);

    // 按类别名解析 (gate_id, state_label)，分组喂状态机（与 Python 版一致）。
    for (const auto & d : dets) {
      if (d.class_id < 0 || d.class_id >= static_cast<int>(class_names_.size())) {
        continue;
      }
      std::string gate_id, state_label;
      parse_class_name(class_names_[d.class_id], gate_id, state_label);
      auto it = gates_.find(gate_id);
      if (it == gates_.end()) {
        continue;
      }
      GateState & st = it->second;
      if (d.confidence < st.min_confidence) {
        continue;  // 低置信度帧不参与确认
      }
      if (st.state == state_label) {
        st.candidate = "unknown";
        st.candidate_count = 0;
        continue;
      }
      if (st.candidate == state_label) {
        ++st.candidate_count;
      } else {
        st.candidate = state_label;
        st.candidate_count = 1;
      }
      if (st.candidate_count >= st.confirm_frames) {
        st.state = st.candidate;
        st.candidate = "unknown";
        st.candidate_count = 0;
        if (st.state == "open") {
          std_msgs::msg::String out;
          out.data = gate_id;
          pub_gate_->publish(out);
          RCLCPP_INFO(get_logger(), "gate confirmed open: %s", gate_id.c_str());
        }
      }
    }
  }

  std::unique_ptr<nvinfer1::IRuntime> runtime_;
  std::unique_ptr<nvinfer1::ICudaEngine> engine_;
  std::unique_ptr<nvinfer1::IExecutionContext> context_;
  cudaStream_t stream_{nullptr};
  ~GateDetectorTrtNode() override
  {
    if (stream_) {
      cudaStreamDestroy(stream_);
    }
    if (input_buf_) {
      cudaFree(input_buf_);
    }
    if (output_buf_) {
      cudaFree(output_buf_);
    }
  }
  void * input_buf_{nullptr};
  void * output_buf_{nullptr};
  std::string input_name_{"images"};
  std::string output_name_{"output0"};
  int input_size_{kInputSize * kInputSize};
  int num_classes_{0};
  int num_anchors_{0};
  size_t output_elems_{0};
  std::vector<std::string> class_names_;

  std::unordered_map<std::string, GateState> gates_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_gate_;
  image_transport::Subscriber sub_image_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<GateDetectorTrtNode>();
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("gate_detector_trt"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
