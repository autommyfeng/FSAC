#include <gz/common/Console.hh>
#include <gz/msgs/pose_v.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/transport/Node.hh>

#include <chrono>
#include <sdf/Element.hh>
#include <string>
#include <utility>
#include <vector>

namespace autofuture_sim {

using gz::sim::Entity;
using gz::sim::EntityComponentManager;
using gz::sim::EventManager;
using gz::sim::ISystemConfigure;
using gz::sim::ISystemPreUpdate;
using gz::sim::System;
using gz::sim::UpdateInfo;
using gz::sim::kNullEntity;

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

void SetPoseMsg(gz::msgs::Pose *msg, const std::string &name,
                const gz::math::Pose3d &pose) {
    msg->set_name(name);
    auto *position = msg->mutable_position();
    position->set_x(pose.Pos().X());
    position->set_y(pose.Pos().Y());
    position->set_z(pose.Pos().Z());
    auto *orientation = msg->mutable_orientation();
    orientation->set_x(pose.Rot().X());
    orientation->set_y(pose.Rot().Y());
    orientation->set_z(pose.Rot().Z());
    orientation->set_w(pose.Rot().W());
}

} // namespace

// Gazebo 世界系统插件：从运行时世界中枚举锥桶 link 实体以及车辆模型实体，
// 读取它们的世界位姿并周期性发布 gz.msgs.Pose_V。
// map_node 订阅后以车辆位姿为参考，将锥桶转换到车辆坐标系再发布到 ROS2。
class ConeMapSystem : public System,
                      public ISystemConfigure,
                      public ISystemPreUpdate {
public:
    ConeMapSystem() = default;
    ~ConeMapSystem() override = default;

    void Configure(const Entity &_entity,
                   const std::shared_ptr<const sdf::Element> &_sdf,
                   EntityComponentManager &,
                   EventManager &) override {
        world_entity_ = _entity;

        if (_sdf != nullptr) {
            if (_sdf->HasElement("topic")) {
                topic_ = _sdf->Get<std::string>("topic");
            }
            if (_sdf->HasElement("publish_period")) {
                publish_period_ = _sdf->Get<double>("publish_period");
            }
            if (_sdf->HasElement("vehicle_model")) {
                vehicle_model_ = _sdf->Get<std::string>("vehicle_model");
            }
        }
        if (topic_.empty()) {
            gzerr << "ConeMapSystem: topic name must not be empty"
                  << std::endl;
            return;
        }
        if (!(publish_period_ > 0.0)) {
            publish_period_ = 0.1;
        }

        publisher_ = node_.Advertise<gz::msgs::Pose_V>(topic_);
        if (!publisher_) {
            gzerr << "ConeMapSystem: failed to advertise topic '" << topic_
                  << "'" << std::endl;
        }
    }

    void PreUpdate(const UpdateInfo &_info,
                   EntityComponentManager &_ecm) override {
        if (world_entity_ == kNullEntity || !publisher_) {
            return;
        }

        const auto period =
            std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(publish_period_));
        if (has_published_ &&
            _info.simTime - last_publish_time_ < period) {
            return;
        }

        const Entity vehicle_entity = _ecm.EntityByComponents(
            gz::sim::components::Model(),
            gz::sim::components::Name(vehicle_model_));
        if (vehicle_entity == kNullEntity) {
            return;
        }

        std::vector<std::pair<std::string, gz::math::Pose3d>> cone_entities;
        _ecm.Each<gz::sim::components::Link, gz::sim::components::Name>(
            [&](const Entity &_entity,
                const gz::sim::components::Link *,
                const gz::sim::components::Name *_name) -> bool {
                if (_name == nullptr) {
                    return true;
                }
                const std::string &name = _name->Data();
                if (ConeColorFromLinkName(name).empty()) {
                    return true;
                }
                cone_entities.emplace_back(name,
                                           gz::sim::worldPose(_entity, _ecm));
                return true;
            });

        if (cone_entities.empty()) {
            return;
        }

        gz::msgs::Pose_V msg;
        const auto stamp_ns =
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                _info.simTime)
                .count();
        auto *stamp = msg.mutable_header()->mutable_stamp();
        stamp->set_sec(static_cast<int32_t>(stamp_ns / 1000000000LL));
        stamp->set_nsec(static_cast<int32_t>(stamp_ns % 1000000000LL));

        // 车辆实体世界位姿供 map_node 做 world -> vehicle 坐标变换
        SetPoseMsg(msg.add_pose(), vehicle_model_,
                   gz::sim::worldPose(vehicle_entity, _ecm));
        for (const auto &[name, pose] : cone_entities) {
            SetPoseMsg(msg.add_pose(), name, pose);
        }

        publisher_.Publish(msg);
        last_publish_time_ = _info.simTime;
        has_published_ = true;

        if (!logged_once_) {
            logged_once_ = true;
            gzmsg << "ConeMapSystem: publishing " << cone_entities.size()
                  << " cone entities and vehicle '" << vehicle_model_
                  << "' on '" << topic_ << "'" << std::endl;
        }
    }

private:
    Entity world_entity_ = kNullEntity;
    gz::transport::Node node_;
    gz::transport::Node::Publisher publisher_;
    std::string topic_ = "/world/small_track_world/cone_map";
    std::string vehicle_model_ = "car";
    double publish_period_ = 0.1;
    std::chrono::steady_clock::duration last_publish_time_{0};
    bool has_published_ = false;
    bool logged_once_ = false;
};

} // namespace autofuture_sim

GZ_ADD_PLUGIN(
    autofuture_sim::ConeMapSystem,
    gz::sim::System,
    gz::sim::ISystemConfigure,
    gz::sim::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(
    autofuture_sim::ConeMapSystem,
    "autofuture_sim::ConeMapSystem")