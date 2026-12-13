#include <initializer_list>
#include <memory>

#include <OgreEntity.h>
#include <OgreMaterial.h>
#include <OgreQuaternion.h>
#include <OgreRenderQueue.h>
#include <OgreSceneNode.h>

#include <nav_msgs/msg/odometry.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/ros_topic_display.hpp>
#include <rviz_common/validate_floats.hpp>
#include <rviz_rendering/objects/arrow.hpp>
#include <rviz_rendering/objects/shape.hpp>

namespace prior_map_localization {
class RobotPoseDisplay : public rviz_common::RosTopicDisplay<nav_msgs::msg::Odometry> {
public:
    void reset() override {
        RTDClass::reset();
        if (arrow_) {
            arrow_->getSceneNode()->setVisible(false);
        }
    }

protected:
    void onInitialize() override {
        RTDClass::onInitialize();
        topic_property_->setMessageType("nav_msgs/msg/Odometry");
        arrow_ = std::make_unique<rviz_rendering::Arrow>(context_->getSceneManager(), scene_node_,
                                                        2.0F, 0.36F, 0.82F, 0.64F);
        arrow_->setColor(1.0F, 0.62F, 0.23F, 1.0F);
        // Keep the pose at its measured position while drawing it over dense surfaces.
        for (auto* part : {arrow_->getShaft(), arrow_->getHead()}) {
            part->getMaterial()->setDepthCheckEnabled(false);
            part->getMaterial()->setDepthWriteEnabled(false);
            part->getEntity()->setRenderQueueGroup(Ogre::RENDER_QUEUE_9);
        }
        arrow_->getSceneNode()->setVisible(false);
    }

    void processMessage(nav_msgs::msg::Odometry::ConstSharedPtr message) override {
        using rviz_common::properties::StatusProperty;
        Ogre::Vector3 position;
        Ogre::Quaternion orientation;
        const bool valid = rviz_common::validateFloats(message->pose.pose) &&
            context_->getFrameManager()->transform(message->header, message->pose.pose, position, orientation);

        arrow_->getSceneNode()->setVisible(valid);
        if (valid) {
            arrow_->setPosition(position);
            arrow_->setDirection(orientation * Ogre::Vector3::UNIT_X);
            setStatus(StatusProperty::Ok, "Pose", "OK");
        } else {
            setStatus(StatusProperty::Warn, "Pose", "Waiting for a valid pose in the fixed frame");
        }
        context_->queueRender();
    }

private:
    std::unique_ptr<rviz_rendering::Arrow> arrow_;
};
}  // namespace prior_map_localization

PLUGINLIB_EXPORT_CLASS(prior_map_localization::RobotPoseDisplay, rviz_common::Display)
