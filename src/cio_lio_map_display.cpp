#include <rviz_common/logging.hpp>
#include <cio_lio_rviz/cio_lio_map_display.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_common/properties/int_property.hpp>
#ifdef Success
#undef Success
#endif
#include <Eigen/Eigenvalues>

namespace cio_lio_rviz {

    void CioLioMapDisplay::onInitialize() {
        MessageFilterDisplay::onInitialize();
        scene_node_ = scene_manager_->getRootSceneNode()->createChildSceneNode();
        alpha_property_ = new rviz_common::properties::FloatProperty(
            "Alpha",
            0.8f,
            "Cio Lio Map transparency",
            this,
            SLOT(UpdateVisual()),
            this
        );
        alpha_property_->setMin(0.0);
        alpha_property_->setMax(1.0);

        min_points_property_ = new rviz_common::properties::IntProperty(
            "Min points",
            5,
            "Ellipsoid min number point to be rendered",
            this
        );

        color_property_ = new rviz_common::properties::ColorProperty(
            "Color",
            QColor(0, 255, 127),  // default: verde acqua
            "Colore degli ellissoidi",
            this,
            SLOT(UpdateVisual()),  // riusa lo stesso slot che ridisegna
            this
        );

    }

    void CioLioMapDisplay::processMessage(const cio_lio_msgs::msg::Map::ConstSharedPtr msg) {
        reset();

        int red,green,blue;
        const int min_points = min_points_property_->getValue().toInt();
        const float alpha = alpha_property_->getFloat();
        color_property_->getColor().getRgb(&red,&green,&blue);

        ellipsoids_.reserve(msg->voxels.size());

        for (const auto& voxel : msg->voxels ) {
            if(voxel.point_num < static_cast<uint32_t>(min_points)) continue;

             Eigen::Matrix3d cov;
            cov << voxel.covariance[0], voxel.covariance[1], voxel.covariance[2],
                    voxel.covariance[3], voxel.covariance[4], voxel.covariance[5],
                    voxel.covariance[6], voxel.covariance[7], voxel.covariance[8];

            Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(cov);

            if(solver.info() != Eigen::Success) continue;
            const Eigen::Vector3d eigenvalues  = solver.eigenvalues();
            const Eigen::Matrix3d eigenvectors = solver.eigenvectors();

            const double sx = std::max(std::sqrt(std::abs(eigenvalues(0))), 1e-6);
            const double sy = std::max(std::sqrt(std::abs(eigenvalues(1))), 1e-6);
            const double sz = std::max(std::sqrt(std::abs(eigenvalues(2))), 1e-6);

            auto shape = std::make_unique<rviz_rendering::Shape>(
            rviz_rendering::Shape::Sphere,
            scene_manager_,
            scene_node_
            );

            shape->setPosition(Ogre::Vector3(
                static_cast<float>(voxel.position.x),
                static_cast<float>(voxel.position.y),
                static_cast<float>(voxel.position.z)
            ));

            shape->setScale(Ogre::Vector3(
                static_cast<float>(sx * 2.0),
                static_cast<float>(sy * 2.0),
                static_cast<float>(sz * 2.0)
            ));

            Eigen::Quaterniond q(eigenvectors);
            q.normalize();
            shape->setOrientation(Ogre::Quaternion(
                static_cast<float>(q.w()),
                static_cast<float>(q.x()),
                static_cast<float>(q.y()),
                static_cast<float>(q.z())
            ));

            shape->setColor(
                red,
                green,
                blue,
                alpha
            );

            ellipsoids_.push_back(std::move(shape));
        }
        ellipsoids_.shrink_to_fit();
    }

    void CioLioMapDisplay::UpdateVisual() {
        const float alpha = alpha_property_->getFloat();
        const Ogre::ColourValue color = color_property_->getOgreColor();
        for (auto& ellipsoid : ellipsoids_) {
            ellipsoid->setColor(color.r, color.g, color.b, alpha);
        }
    }
    void CioLioMapDisplay::reset() {
        MessageFilterDisplay::reset();
        ellipsoids_.clear(); // unique_ptr → destructor chiama ~Shape() automaticamente
    }
    void CioLioMapDisplay::onEnable() {
        scene_node_->setVisible(true);
    }

    void CioLioMapDisplay::onDisable() {
        scene_node_->setVisible(false);
    }

}
#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(cio_lio_rviz::CioLioMapDisplay, rviz_common::Display)