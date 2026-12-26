#include <rclcpp/rclcpp.hpp>

#include <fsd_common_msgs/msg/cone.hpp>
#include <fsd_common_msgs/msg/cone_detections.hpp>

#include <gz/msgs/pose_v.pb.h>
#include <gz/transport/Node.hh>

#include <cmath>
#include <memory>
#include <string>

namespace {

std::string ConeColorFromLinkName(const std::string &name) {
    if (name.rfind("blue_cone", 0) == 0) {
        return "blue";
    }
    if (name.rfind("yellow_cone", 0) == 0) {
        return "yellow";
    }
    return {};
}

} // namespace

// 仿真底座 · 感知层（map_node）：
//   - 订阅 Gazebo 世界插件 autofuture_sim::ConeMapSystem 发布的实体世界位姿
//     （锥桶 link + 车辆模型）；
//   - 以车辆位姿为参考，把锥桶位置从世界坐标系转换到车辆坐标系（base_link）；
//   - 直接将车体系锥桶以 fsd_common_msgs/ConeDetections 发布到 /map/cones，
//     由 slam_node 转为世界坐标系并进行定位与建图。
class MapNode : public rclcpp::Node {
public:
    MapNode() : Node("map_node") {
        declare_parameter<std::string>(
            "entity_map_topic", "/world/small_track_world/cone_map");
        declare_parameter<std::string>("vehicle_entity", "car");
        declare_parameter<std::string>("cones_topic", "/map/cones");

        entity_map_topic_ = get_parameter("entity_map_topic").as_string();
        vehicle_entity_ = get_parameter("vehicle_entity").as_string();

        cones_pub_ = create_publisher<fsd_common_msgs::msg::ConeDetections>(
            get_parameter("cones_topic").as_string(),
            rclcpp::QoS(rclcpp::KeepLast(1)).transient_local());

        if (!gz_node_.Subscribe(entity_map_topic_, &MapNode::OnWorldEntities,
                                this)) {
            RCLCPP_ERROR(get_logger(),
                         "failed to subscribe to Gazebo entity topic '%s'",
                         entity_map_topic_.c_str());
        }

        RCLCPP_INFO(get_logger(),
                    "map_node ready: publishing vehicle-frame cones from '%s'",
                    entity_map_topic_.c_str());
    }

private:
    void OnWorldEntities(const gz::msgs::Pose_V &msg) {
        const gz::msgs::Pose *vehicle_pose = nullptr;
        for (int i = 0; i < msg.pose_size(); ++i) {
            if (msg.pose(i).name() == vehicle_entity_) {
                vehicle_pose = &msg.pose(i);
                break;
            }
        }
        if (vehicle_pose == nullptr) {
            return;
        }

        const auto &vp = vehicle_pose->position();
        const auto &vq = vehicle_pose->orientation();
        const double yaw = std::atan2(
            2.0 * (vq.w() * vq.z() + vq.x() * vq.y()),
            1.0 - 2.0 * (vq.y() * vq.y() + vq.z() * vq.z()));
        const double c = std::cos(yaw);
        const double s = std::sin(yaw);

        fsd_common_msgs::msg::ConeDetections detections;
        detections.header.stamp.sec = msg.header().stamp().sec();
        detections.header.stamp.nanosec = msg.header().stamp().nsec();
        detections.header.frame_id = "base_link";

        for (int i = 0; i < msg.pose_size(); ++i) {
            const auto &pose = msg.pose(i);
            const std::string color = ConeColorFromLinkName(pose.name());
            if (color.empty()) {
                continue;
            }

            const double dx = pose.position().x() - vp.x();
            const double dy = pose.position().y() - vp.y();
            fsd_common_msgs::msg::Cone cone;
            cone.position.x = c * dx + s * dy;
            cone.position.y = -s * dx + c * dy;
            cone.position.z = pose.position().z() - vp.z();
            cone.color = color;
            detections.cone_detections.push_back(cone);
        }

        if (detections.cone_detections.empty()) {
            return;
        }

        cones_pub_->publish(detections);
        RCLCPP_INFO_ONCE(get_logger(),
                         "publishing %zu vehicle-frame cones",
                         detections.cone_detections.size());
    }

    std::string entity_map_topic_;
    std::string vehicle_entity_;
    gz::transport::Node gz_node_;
    rclcpp::Publisher<fsd_common_msgs::msg::ConeDetections>::SharedPtr
        cones_pub_;
};

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MapNode>());
    rclcpp::shutdown();
    return 0;
}