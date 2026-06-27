#ifndef CIO_LIO_MAP_DISPLAY_HPP
#define CIO_LIO_MAP_DISPLAY_HPP
#include  <rviz_common/message_filter_display.hpp>
#include <rviz_rendering/rviz_rendering.hpp>
#include <rviz_rendering/objects/shape.hpp>
#include <cio_lio_msgs/msg/map.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_common/properties/int_property.hpp>
#include <rviz_common/properties/color_property.hpp>

namespace cio_lio_rviz {
    class CioLioMapDisplay : public rviz_common::MessageFilterDisplay<cio_lio_msgs::msg::Map> {
    Q_OBJECT
    protected:
        void onInitialize() override;
        void processMessage(const cio_lio_msgs::msg::Map::ConstSharedPtr msg) override;
        void reset() override;
        void onEnable() override;
        void onDisable() override;
    private:
        Ogre::SceneNode* scene_node_ = nullptr;
        std::vector<std::unique_ptr<rviz_rendering::Shape>> ellipsoids_;

        rviz_common::properties::FloatProperty* alpha_property_ = nullptr;
        rviz_common::properties::IntProperty*   min_points_property_ = nullptr;
        rviz_common::properties::ColorProperty* color_property_ = nullptr;

        Q_SLOT void UpdateVisual();
    };
}
#endif // CIO_LIO_MAP_DISPLAY_HPP