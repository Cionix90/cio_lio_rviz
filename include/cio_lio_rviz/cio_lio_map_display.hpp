#ifndef CIO_LIO_MAP_DISPLAY_HPP
#define CIO_LIO_MAP_DISPLAY_HPP

#include <rviz_common/message_filter_display.hpp>
#include <rviz_rendering/rviz_rendering.hpp>
#include <cio_lio_msgs/msg/map.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_common/properties/int_property.hpp>
#include <rviz_common/properties/color_property.hpp>

#include <OgreManualObject.h>
#include <OgreSceneNode.h>
#include <OgreMaterial.h>
#include <OgreQuaternion.h>
#include <OgreVector.h>

#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <cstdint>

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
    struct EllipsoidInstance {
        Ogre::Vector3    position;
        Ogre::Vector3    scale;
        Ogre::Quaternion orientation;
    };

    struct SphereVertex {
        Ogre::Vector3 position;
        Ogre::Vector3 normal;
    };

    // Voxel cache-ato: dati geometrici + firma per il change-detection
    // + a quale chunk appartiene.
    struct CachedVoxel {
        EllipsoidInstance instance;
        uint64_t signature = 0;   // hash di covarianza+point_num, per rilevare modifiche
        int64_t chunk_key = 0;
        bool seen_this_update = false; // per rilevare voxel rimossi
    };

    void buildSphereTemplate(unsigned int rings, unsigned int segments);
    void ensureMaterial();
    int64_t chunkKeyFromPosition(const Ogre::Vector3& pos) const;
    uint64_t voxelKeyFromPosition(const Ogre::Vector3& pos) const;
    uint64_t computeSignature(const std::array<double,9>& cov, uint32_t point_num) const;
    void rebuildChunk(int64_t chunk_key);
    void applyColorToAllChunks(); // per UpdateVisual, che deve toccare tutti i chunk

    Ogre::SceneNode*    scene_node_ = nullptr;
    Ogre::MaterialPtr   material_;

    std::vector<SphereVertex> sphere_template_vertices_;
    std::vector<uint32_t>     sphere_template_indices_;

    static constexpr float kChunkSize = 8.0f; // metri, esponibile come property

    std::unordered_map<uint64_t, CachedVoxel> voxel_cache_;
    std::unordered_map<int64_t, Ogre::ManualObject*> chunk_objects_;
    std::unordered_map<int64_t, std::vector<uint64_t>> chunk_voxel_keys_; // chunk -> lista voxel_key

    rviz_common::properties::FloatProperty* alpha_property_ = nullptr;
    rviz_common::properties::IntProperty*   min_points_property_ = nullptr;
    rviz_common::properties::ColorProperty* color_property_ = nullptr;

    Q_SLOT void UpdateVisual();
};

}  // namespace cio_lio_rviz
#endif  // CIO_LIO_MAP_DISPLAY_HPP