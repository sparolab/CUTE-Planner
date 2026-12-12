#include <ros/ros.h>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <grid_map_cv/GridMapCvConverter.hpp>
#include <opencv2/imgcodecs.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_eigen/tf2_eigen.h>
#include <array>
#include <fstream>

class ConfidenceAccumulationNode {
public:
  ConfidenceAccumulationNode()
  : nh_("~"), tf_buf_(), tf_(tf_buf_) {

    // ────── 파라미터 ───────────────────────────────────────
    nh_.param<std::string>("local_map_topic",  local_map_topic_,  "/height_mapping/local/map");
    nh_.param<std::string>("global_frame",     global_frame_,     "world");
    nh_.param<std::string>("output_dir",       output_dir_,       "/workspace/docker_root/height_mapping/src/height_mapping/global_map");
    nh_.param<bool>("publish_global_map",      publish_map_,      true);

    // 히스토그램 CSV 파일 경로
    // hist_file_ = output_dir_ + "/confidence_hist_" +
    //              std::to_string(ros::Time::now().toNSec()) + ".csv";

    // // ────── CSV 파일 오픈 및 헤더 기록 ─────────────────────
    // hist_file_stream_.open(hist_file_);
    // if (!hist_file_stream_.is_open())
    //   ROS_ERROR_STREAM("Failed to open histogram file: " << hist_file_);
    // else {
    //   hist_file_stream_ << "stamp";
    //   for (int b = 0; b < kBins; ++b)
    //     hist_file_stream_ << ",bin" << b;
    //   hist_file_stream_ << "\n";
    //   hist_file_stream_.flush();
    // }

    // ────── 글로벌 맵 초기화 ───────────────────────────────
    const double kLen = 100.0;    // [m] for moon1, moon2 world
    const double kRes = 0.20;     // [m]
    global_map_.setFrameId(global_frame_);
    global_map_.setGeometry(grid_map::Length(kLen, kLen), kRes);
    global_map_.add("confidence", std::numeric_limits<float>::quiet_NaN());

    // ────── ROS 통신 ─────────────────────────────────────
    sub_ = nh_.subscribe(local_map_topic_, 10,
                         &ConfidenceAccumulationNode::localMapCallback, this);

    if (publish_map_)
      pub_ = nh_.advertise<grid_map_msgs::GridMap>(
               "/height_mapping/global/confidence_map", 1);

    ROS_INFO_STREAM("[ConfidenceAccumulationNode] Started. Listening on "
                    << local_map_topic_);
  }

  ~ConfidenceAccumulationNode() {
    saveImage();            // EXR
    // if (hist_file_stream_.is_open())
    //   hist_file_stream_.close();    // 프레임별 CSV 닫기
    // saveTotalHistogram();   // 누적 CSV 저장
  }

private:
  // ────── 상수 & 멤버 ───────────────────────────────────
  static constexpr int kBins = 10;
    // 이번 로컬 맵의 bin 카운트
  std::array<uint32_t, kBins> local_bins{};  // 0으로 초기화
    // ───── 멤버 추가 ─────
  std::array<uint64_t, kBins> total_bins_{};  // 누적

  ros::NodeHandle nh_;
  ros::Subscriber sub_;
  ros::Publisher  pub_;
  tf2_ros::Buffer tf_buf_;
  tf2_ros::TransformListener tf_;

  std::string local_map_topic_, global_frame_, output_dir_, hist_file_;
  bool publish_map_;

  grid_map::GridMap global_map_;
  std::ofstream hist_file_stream_;
  
  // ────── 콜백: confidence 누적 & 히스토그램 기록 ──────
  void localMapCallback(const grid_map_msgs::GridMapConstPtr& msg) {
    grid_map::GridMap local_map;
    grid_map::GridMapRosConverter::fromMessage(*msg, local_map);
    if (!local_map.exists("confidence")) return;

    // 로컬→글로벌 TF
    Eigen::Isometry3d T_l2g = Eigen::Isometry3d::Identity();
    if (local_map.getFrameId() != global_frame_) {
      try {
        auto tf = tf_buf_.lookupTransform(
            global_frame_, local_map.getFrameId(),
            msg->info.header.stamp, ros::Duration(0.1));
        T_l2g = tf2::transformToEigen(tf);
      } catch (tf2::TransformException&) { return; }
    }


    // 셀 순회
    for (grid_map::GridMapIterator it(local_map); !it.isPastEnd(); ++it) {
      const grid_map::Index& l_idx = *it;
      float c_local = local_map.at("confidence", l_idx);
      if (!std::isfinite(c_local)) continue;

      // ① 히스토그램 카운트
      if (0.0f <= c_local && c_local <= 1.0f) {
        int bin = std::min(static_cast<int>(c_local * 10.0f), 9);
        ++local_bins[bin];          // 로컬용
        ++total_bins_[bin];         // 전역 누적
      }

      // ② 전역 confidence 맵 최대값 유지
      grid_map::Position p_local;
      local_map.getPosition(l_idx, p_local);
      Eigen::Vector3d p_g = T_l2g * Eigen::Vector3d(p_local.x(), p_local.y(), 0.0);
      grid_map::Index g_idx;
      if (!global_map_.getIndex(grid_map::Position(p_g.x(), p_g.y()), g_idx))
        continue;
      float& c_global = global_map_.at("confidence", g_idx);
      c_global = std::isfinite(c_global) ? std::max(c_global, c_local) : c_local;
    }

    // ③ CSV에 한 줄 쓰기 (실시간)
    // if (hist_file_stream_.is_open()) {
    //   hist_file_stream_ << msg->info.header.stamp.toSec();
    //   for (int b = 0; b < kBins; ++b)
    //     hist_file_stream_ << "," << local_bins[b];
    //   hist_file_stream_ << "\n";
    //   hist_file_stream_.flush();
    // }

    // ④ 전역 맵 퍼블리시
    if (publish_map_) {
      grid_map_msgs::GridMap out_msg;
      grid_map::GridMapRosConverter::toMessage(global_map_, out_msg);
      pub_.publish(out_msg);
    }
  }

  // ────── 전역 confidence EXR 저장 ─────────────────────
  void saveImage() const {
    cv::Mat img32;
    grid_map::GridMapCvConverter::toImage<float, 1>(
        global_map_, "confidence", CV_32FC1, 0.0, 1.0, img32);
    std::ostringstream ss;
    ss << output_dir_ << "/confidence_bev_" << ros::Time::now().toNSec() << ".exr";
    cv::imwrite(ss.str(), img32);
  }

  // void saveTotalHistogram() const {
  //   std::string path = output_dir_ + "/confidence_hist_total_" +
  //                      std::to_string(ros::Time::now().toNSec()) + ".csv";
  //   std::ofstream f(path);
  //   if (!f.is_open()) {
  //     ROS_ERROR_STREAM("Cannot open total histogram file: " << path);
  //     return;
  //   }
  //   f << "bin_low,bin_high,count\n";
  //   for (int i = 0; i < kBins; ++i) {
  //     float low  = i * 0.1f;
  //     float high = (i + 1) * 0.1f;
  //     f << low << "," << high << "," << total_bins_[i] << "\n";
  //   }
  //   f.close();
  //   ROS_INFO_STREAM("[ConfidenceAccumulationNode] TOTAL histogram saved to "
  //                   << path);
  // }  

};

int main(int argc, char** argv) {
  ros::init(argc, argv, "confidence_accumulation_node");
  ConfidenceAccumulationNode node;
  ros::spin();
  return 0;
}
