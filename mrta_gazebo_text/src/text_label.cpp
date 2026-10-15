// Gazebo Classic 11 visual plugin: a camera-facing text label attached to a <visual>.
//
//   <visual name="label">
//     <plugin name="label_robot0" filename="libmrta_text_label.so">
//       <text>robot0</text>              initial / static text (\n makes extra lines)
//       <height>0.4</height>             character height in metres
//       <color>0 0 0</color>             r g b in [0,1]
//       <topic>/robot0/label</topic>     optional: std_msgs/String replaces the text live
//     </plugin>
//   </visual>
//
// Visual plugins run inside gzclient only, so headless runs (gzserver) simply show nothing.
#include <algorithm>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

#include <gazebo/common/Console.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/rendering/MovableText.hh>
#include <gazebo/rendering/RenderTypes.hh>
#include <gazebo/rendering/Scene.hh>
#include <gazebo/rendering/Visual.hh>
#include <gazebo_ros/node.hpp>
#include <ignition/math/Color.hh>
#include <ignition/math/Vector3.hh>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

namespace mrta_gazebo_text
{

class TextLabel : public gazebo::VisualPlugin
{
public:
  ~TextLabel() override
  {
    pre_render_.reset();
    if (label_) {
      // The scene node may already be gone (entity deleted); only detach if still attached.
      if (label_->getParentSceneNode()) {
        label_->getParentSceneNode()->detachObject(label_);
      }
      delete label_;
      label_ = nullptr;
    }
  }

  void Load(gazebo::rendering::VisualPtr visual, sdf::ElementPtr sdf) override
  {
    visual_ = visual;
    text_ = sdf->HasElement("text") ? sdf->Get<std::string>("text") : std::string();
    height_ = sdf->HasElement("height") ? static_cast<float>(sdf->Get<double>("height")) : 0.3f;
    on_top_ = sdf->HasElement("on_top") ? sdf->Get<bool>("on_top") : true;
    if (sdf->HasElement("color")) {
      const auto c = sdf->Get<ignition::math::Vector3d>("color");
      color_ = ignition::math::Color(c.X(), c.Y(), c.Z());
    }
    if (sdf->HasElement("topic")) {
      ros_node_ = gazebo_ros::Node::Get(sdf);
      sub_ = ros_node_->create_subscription<std_msgs::msg::String>(
        sdf->Get<std::string>("topic"), 10,
        [this](std_msgs::msg::String::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          pending_ = msg->data;
          dirty_ = true;
        });
    }
    gzmsg << "[mrta_text_label] loaded on visual '" << visual_->Name() << "', text='" << text_
          << "'" << (sdf->HasElement("topic") ? ", live topic" : "") << std::endl;
    // Scene objects may only be touched on the render thread.
    pre_render_ = gazebo::event::Events::ConnectPreRender(
      std::bind(&TextLabel::OnPreRender, this));
  }

private:
  void OnPreRender()
  {
    if (!label_) {
      // Gazebo scales a primitive visual's scene node to the primitive's size and MovableText
      // inherits that scale, so divide it out to get a label of `height_` metres.
      const float scale = std::max(1e-6f, visual_->GetSceneNode()->_getDerivedScale().x);
      label_ = new gazebo::rendering::MovableText();
      label_->Load(visual_->Name() + "_text", text_, "Arial", height_ / scale, color_);
      label_->SetTextAlignment(gazebo::rendering::MovableText::H_CENTER,
                               gazebo::rendering::MovableText::V_ABOVE);
      label_->SetShowOnTop(on_top_);
      label_->setVisibilityFlags(GZ_VISIBILITY_ALL);   // match the user camera's visibility mask
      label_->setVisible(true);
      visual_->GetSceneNode()->attachObject(label_);
      // Build the geometry and bounding box now: Ogre culls objects with an empty box before
      // MovableText would otherwise get a chance to compute it, so it would never appear.
      label_->Update();
      gzmsg << "[mrta_text_label] label created for '" << visual_->Name() << "' (node scale "
            << scale << ")" << std::endl;
    }
    std::string update;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!dirty_) {
        return;
      }
      update = pending_;
      dirty_ = false;
    }
    if (update != text_) {
      text_ = update;
      label_->SetText(text_);
      label_->Update();
    }
  }

  gazebo::rendering::VisualPtr visual_;
  gazebo::rendering::MovableText * label_{nullptr};
  gazebo::event::ConnectionPtr pre_render_;
  ignition::math::Color color_{ignition::math::Color::Black};
  std::string text_;
  float height_{0.3f};
  bool on_top_{true};

  gazebo_ros::Node::SharedPtr ros_node_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
  std::mutex mutex_;
  std::string pending_;
  bool dirty_{false};
};

GZ_REGISTER_VISUAL_PLUGIN(TextLabel)

}  // namespace mrta_gazebo_text
