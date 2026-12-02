// Đọc posegraph của slam_toolbox (<prefix>.posegraph/.data, do serialize_map ghi) và xuất ra CSV để
// đánh giá bản đồ (slam/docs/ROADMAP.md Phase 4): tư thế ĐÃ TỐI ƯU của mọi scan trong đồ thị kèm scan
// thô, và danh sách cạnh của đồ thị.
//
// Dùng: posegraph_dump <prefix> <out>
//   <out>.scans.csv  một dòng mỗi scan (đỉnh của đồ thị):
//                    id,t,x,y,yaw,odom_x,odom_y,odom_yaw,sensor_x,sensor_y,sensor_yaw,
//                    angle_min,angle_increment,range_min,range_max,n,r0,...,r(n-1)
//                    x,y,yaw: tư thế base_footprint đã tối ưu (khung map); odom_*: tư thế theo odom lúc
//                    thêm scan; sensor_*: tư thế lidar đã tối ưu; r: tầm đo thô (m), như slam_toolbox lưu.
//   <out>.edges.csv  source,target: id hai đỉnh của mỗi cạnh (liên kết liên tiếp, liên kết gần, khép vòng)
//
// Chỉ đọc file, không cần ROS đang chạy. Cách nạp giống slam_toolbox khi deserialize: nạp Mapper và
// Dataset, đăng ký lidar của Dataset vào SensorManager (scan tra thông số lidar qua tên).
#include <cmath>
#include <cstdio>
#include <exception>
#include <string>

#include "karto_sdk/Mapper.h"

int main(int argc, char ** argv)
{
  if (argc != 3) {
    std::fprintf(stderr, "Dùng: %s <prefix> <out>\n  đọc <prefix>.posegraph/.data, ghi "
      "<out>.scans.csv và <out>.edges.csv\n", argv[0]);
    return 2;
  }
  const std::string prefix(argv[1]), out(argv[2]);
  try {
    karto::Mapper mapper;
    karto::Dataset dataset;
    mapper.LoadFromFile(prefix + ".posegraph");
    dataset.LoadFromFile(prefix + ".data");
    for (karto::Object * obj : dataset.GetLasers()) {
      auto * sensor = dynamic_cast<karto::Sensor *>(obj);
      if (sensor != nullptr) {
        karto::SensorManager::GetInstance()->RegisterSensor(sensor);
      }
    }
    const karto::LocalizedRangeScanVector scans = mapper.GetAllProcessedScans();
    if (scans.empty()) {
      std::fprintf(stderr, "LỖI: %s.posegraph không có scan nào\n", prefix.c_str());
      return 1;
    }

    FILE * f = std::fopen((out + ".scans.csv").c_str(), "w");
    if (f == nullptr) {
      std::fprintf(stderr, "LỖI: không ghi được %s.scans.csv\n", out.c_str());
      return 1;
    }
    std::fprintf(f, "id,t,x,y,yaw,odom_x,odom_y,odom_yaw,sensor_x,sensor_y,sensor_yaw,"
      "angle_min,angle_increment,range_min,range_max,n,ranges...\n");
    for (karto::LocalizedRangeScan * s : scans) {
      const karto::Pose2 & c = s->GetCorrectedPose();
      const karto::Pose2 & o = s->GetOdometricPose();
      const karto::Pose2 sp = s->GetSensorPose();
      karto::LaserRangeFinder * lr = s->GetLaserRangeFinder();
      const int n = static_cast<int>(s->GetNumberOfRangeReadings());
      std::fprintf(f, "%d,%.6f,%.6f,%.6f,%.8f,%.6f,%.6f,%.8f,%.6f,%.6f,%.8f,%.9f,%.9f,%.4f,%.4f,%d",
        s->GetUniqueId(), s->GetTime(), c.GetX(), c.GetY(), c.GetHeading(), o.GetX(), o.GetY(),
        o.GetHeading(), sp.GetX(), sp.GetY(), sp.GetHeading(), lr->GetMinimumAngle(),
        lr->GetAngularResolution(), lr->GetMinimumRange(), lr->GetMaximumRange(), n);
      const double * r = s->GetRangeReadings();
      for (int i = 0; i < n; ++i) {
        if (std::isfinite(r[i])) {
          std::fprintf(f, ",%.4f", r[i]);
        } else {
          std::fprintf(f, ",inf");
        }
      }
      std::fprintf(f, "\n");
    }
    std::fclose(f);

    f = std::fopen((out + ".edges.csv").c_str(), "w");
    if (f == nullptr) {
      std::fprintf(stderr, "LỖI: không ghi được %s.edges.csv\n", out.c_str());
      return 1;
    }
    std::fprintf(f, "source,target\n");
    size_t n_edges = 0;
    for (karto::Edge<karto::LocalizedRangeScan> * e : mapper.GetGraph()->GetEdges()) {
      std::fprintf(f, "%d,%d\n", e->GetSource()->GetObject()->GetUniqueId(),
        e->GetTarget()->GetObject()->GetUniqueId());
      ++n_edges;
    }
    std::fclose(f);
    std::printf("%zu scan -> %s.scans.csv; %zu cạnh -> %s.edges.csv\n", scans.size(), out.c_str(),
      n_edges, out.c_str());
  } catch (const karto::Exception & e) {
    std::fprintf(stderr, "LỖI Karto: %s\n", e.GetErrorMessage().c_str());
    return 1;
  } catch (const std::exception & e) {
    std::fprintf(stderr, "LỖI: %s\n", e.what());
    return 1;
  }
  return 0;
}
