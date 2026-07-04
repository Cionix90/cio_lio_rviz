#include <rviz_common/logging.hpp>
#include <cio_lio_rviz/cio_lio_map_display.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_common/properties/int_property.hpp>
#ifdef Success
#undef Success
#endif
#include <Eigen/Eigenvalues>

#include <OgreMaterialManager.h>
#include <OgreTechnique.h>
#include <OgrePass.h>
#include <OgreSceneManager.h>

#include <cmath>
#include <array>
#include <unordered_set>

namespace cio_lio_rviz {

    void CioLioMapDisplay::onInitialize() {
        MessageFilterDisplay::onInitialize();
        scene_node_ = scene_manager_->getRootSceneNode()->createChildSceneNode();

        alpha_property_ = new rviz_common::properties::FloatProperty(
            "Alpha", 0.8f, "Cio Lio Map transparency", this, SLOT(UpdateVisual()), this);
        alpha_property_->setMin(0.0);
        alpha_property_->setMax(1.0);

        min_points_property_ = new rviz_common::properties::IntProperty(
            "Min points", 5, "Ellipsoid min number point to be rendered",
            this, SLOT(UpdateVisual()), this);

        color_property_ = new rviz_common::properties::ColorProperty(
            "Color", QColor(0, 255, 127), "Colore degli ellissoidi",
            this, SLOT(UpdateVisual()), this);

        buildSphereTemplate(6, 8);
        ensureMaterial();
    }

    void CioLioMapDisplay::ensureMaterial() {
        const std::string mat_name =
            "CioLioMapDisplayMaterial_" + std::to_string(reinterpret_cast<uintptr_t>(this));

        material_ = Ogre::MaterialManager::getSingleton().getByName(mat_name, "rviz_rendering");
        if (material_) return;

        material_ = Ogre::MaterialManager::getSingleton().create(mat_name, "rviz_rendering");
        Ogre::Pass* pass = material_->getTechnique(0)->getPass(0);
        pass->setSceneBlending(Ogre::SBT_TRANSPARENT_ALPHA);
        pass->setDepthWriteEnabled(false);
        pass->setDepthCheckEnabled(true);
        pass->setLightingEnabled(true);
        pass->setVertexColourTracking(Ogre::TVC_DIFFUSE | Ogre::TVC_AMBIENT);
        pass->setCullingMode(Ogre::CULL_CLOCKWISE);
    }

    void CioLioMapDisplay::buildSphereTemplate(unsigned int rings, unsigned int segments) {
        sphere_template_vertices_.clear();
        sphere_template_indices_.clear();

        for (unsigned int r = 0; r <= rings; ++r) {
            const double theta = static_cast<double>(r) * M_PI / rings;
            const double st = std::sin(theta), ct = std::cos(theta);
            for (unsigned int s = 0; s <= segments; ++s) {
                const double phi = static_cast<double>(s) * 2.0 * M_PI / segments;
                const double sp = std::sin(phi), cp = std::cos(phi);
                Ogre::Vector3 pos(
                    static_cast<float>(st * cp),
                    static_cast<float>(st * sp),
                    static_cast<float>(ct));
                sphere_template_vertices_.push_back({pos, pos});
            }
        }

        const unsigned int vpr = segments + 1;
        for (unsigned int r = 0; r < rings; ++r) {
            for (unsigned int s = 0; s < segments; ++s) {
                const uint32_t a = r * vpr + s, b = a + vpr, c = a + 1, d = b + 1;
                sphere_template_indices_.insert(sphere_template_indices_.end(), {a, b, c, c, b, d});
            }
        }
    }

    int64_t CioLioMapDisplay::chunkKeyFromPosition(const Ogre::Vector3& pos) const {
        const int32_t cx = static_cast<int32_t>(std::floor(pos.x / kChunkSize));
        const int32_t cy = static_cast<int32_t>(std::floor(pos.y / kChunkSize));
        const int32_t cz = static_cast<int32_t>(std::floor(pos.z / kChunkSize));
        // Pack in 64 bit: 21 bit per componente, sufficiente per mappe molto grandi (+-1M celle)
        return (static_cast<int64_t>(cx) & 0x1FFFFF) << 42
             | (static_cast<int64_t>(cy) & 0x1FFFFF) << 21
             | (static_cast<int64_t>(cz) & 0x1FFFFF);
    }

    uint64_t CioLioMapDisplay::voxelKeyFromPosition(const Ogre::Vector3& pos) const {
        // ATTENZIONE: assume che la posizione del voxel sia stabile/quantizzata
        // dalla grid del sistema SLAM (stesso voxel = stessa posizione esatta
        // tra un messaggio e l'altro). Se il tuo voxel ha un id esplicito nel
        // messaggio, sostituisci questa funzione con quello: è più robusto.
        auto quant = [](float v) -> int64_t {
            return static_cast<int64_t>(std::round(v * 1000.0f)); // precisione 1mm
        };
        const int64_t qx = quant(pos.x);
        const int64_t qy = quant(pos.y);
        const int64_t qz = quant(pos.z);
        uint64_t h = 1469598103934665603ULL; // FNV offset basis
        auto mix = [&h](int64_t v) {
            h ^= static_cast<uint64_t>(v);
            h *= 1099511628211ULL; // FNV prime
        };
        mix(qx); mix(qy); mix(qz);
        return h;
    }

    uint64_t CioLioMapDisplay::computeSignature(const std::array<double,9>& cov, uint32_t point_num) const {
        uint64_t h = 1469598103934665603ULL;
        auto mix = [&h](uint64_t v) {
            h ^= v;
            h *= 1099511628211ULL;
        };
        for (double c : cov) {
            uint64_t bits;
            std::memcpy(&bits, &c, sizeof(bits));
            mix(bits);
        }
        mix(static_cast<uint64_t>(point_num));
        return h;
    }

    void CioLioMapDisplay::processMessage(const cio_lio_msgs::msg::Map::ConstSharedPtr msg) {
        const int min_points = min_points_property_->getValue().toInt();

        std::unordered_set<int64_t> dirty_chunks;

        // Reset flag "seen" per rilevare voxel rimossi in questo giro
        for (auto& kv : voxel_cache_) kv.second.seen_this_update = false;

        for (const auto& voxel : msg->voxels) {
            if (voxel.point_num < static_cast<uint32_t>(min_points)) continue;

            const Ogre::Vector3 pos(
                static_cast<float>(voxel.position.x),
                static_cast<float>(voxel.position.y),
                static_cast<float>(voxel.position.z));

            const uint64_t vkey = voxelKeyFromPosition(pos);

            std::array<double,9> cov;
            for (int i = 0; i < 9; ++i) cov[i] = voxel.covariance[i];
            const uint64_t sig = computeSignature(cov, voxel.point_num);

            auto it = voxel_cache_.find(vkey);
            if (it != voxel_cache_.end()) {
                it->second.seen_this_update = true;
                if (it->second.signature == sig) {
                    continue; // voxel invariato, nessun lavoro da fare
                }
                // Voxel modificato: segna dirty il vecchio chunk (potrebbe
                // essere diverso dal nuovo se il voxel si "sposta", raro ma
                // gestito comunque) e ricalcola.
                dirty_chunks.insert(it->second.chunk_key);
            }

            // Calcolo PCA solo per voxel nuovi o modificati
            Eigen::Matrix3d covm;
            covm << cov[0], cov[1], cov[2],
                    cov[3], cov[4], cov[5],
                    cov[6], cov[7], cov[8];

            Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covm);
            if (solver.info() != Eigen::Success) continue;

            const Eigen::Vector3d ev = solver.eigenvalues();
            Eigen::Matrix3d evec = solver.eigenvectors();
            if (evec.determinant() < 0) {
                evec.col(0) *= -1.0;  // forza determinante = +1 (rotazione propria)
            }

            const double sx = std::max(std::sqrt(std::abs(ev(0))), 1e-6);
            const double sy = std::max(std::sqrt(std::abs(ev(1))), 1e-6);
            const double sz = std::max(std::sqrt(std::abs(ev(2))), 1e-6);

            Eigen::Quaterniond q(evec);
            q.normalize();

            CachedVoxel cv;
            cv.instance.position = pos;
            cv.instance.scale = Ogre::Vector3(
                static_cast<float>(sx * 2.0),
                static_cast<float>(sy * 2.0),
                static_cast<float>(sz * 2.0));
            cv.instance.orientation = Ogre::Quaternion(
                static_cast<float>(q.w()), static_cast<float>(q.x()),
                static_cast<float>(q.y()), static_cast<float>(q.z()));
            cv.signature = sig;
            cv.chunk_key = chunkKeyFromPosition(pos);
            cv.seen_this_update = true;

            const int64_t new_chunk = cv.chunk_key;

            voxel_cache_[vkey] = cv;
            chunk_voxel_keys_[new_chunk].push_back(vkey);
            dirty_chunks.insert(new_chunk);
        }

        // Rimuovi voxel non più presenti nel messaggio (opzionale: dipende
        // se la tua mappa è "solo crescente" o può anche rimuovere voxel
        // vecchi/obsoleti). Se la mappa è sempre crescente, questo blocco
        // non farà mai nulla e puoi anche ometterlo per risparmiare tempo.
        for (auto it = voxel_cache_.begin(); it != voxel_cache_.end(); ) {
            if (!it->second.seen_this_update) {
                dirty_chunks.insert(it->second.chunk_key);
                auto& list = chunk_voxel_keys_[it->second.chunk_key];
                list.erase(std::remove(list.begin(), list.end(), it->first), list.end());
                it = voxel_cache_.erase(it);
            } else {
                ++it;
            }
        }

        for (int64_t chunk_key : dirty_chunks) {
            rebuildChunk(chunk_key);
        }
    }

    void CioLioMapDisplay::rebuildChunk(int64_t chunk_key) {
        auto obj_it = chunk_objects_.find(chunk_key);
        Ogre::ManualObject* obj = nullptr;

        auto voxel_list_it = chunk_voxel_keys_.find(chunk_key);
        const bool chunk_empty = (voxel_list_it == chunk_voxel_keys_.end() || voxel_list_it->second.empty());

        if (chunk_empty) {
            // Chunk vuoto: rimuovi l'oggetto se esisteva
            if (obj_it != chunk_objects_.end()) {
                scene_node_->detachObject(obj_it->second);
                scene_manager_->destroyManualObject(obj_it->second);
                chunk_objects_.erase(obj_it);
            }
            return;
        }

        if (obj_it == chunk_objects_.end()) {
            obj = scene_manager_->createManualObject();
            obj->setDynamic(true);
            scene_node_->attachObject(obj);
            chunk_objects_[chunk_key] = obj;
        } else {
            obj = obj_it->second;
        }

        const float alpha = alpha_property_->getFloat();
        int red, green, blue;
        color_property_->getColor().getRgb(&red, &green, &blue);
        const Ogre::ColourValue colour(red / 255.0f, green / 255.0f, blue / 255.0f, alpha);

        const auto& voxel_keys = voxel_list_it->second;

        obj->clear();
        obj->estimateVertexCount(voxel_keys.size() * sphere_template_vertices_.size());
        obj->estimateIndexCount(voxel_keys.size() * sphere_template_indices_.size());

        obj->begin(material_->getName(), Ogre::RenderOperation::OT_TRIANGLE_LIST, "rviz_rendering");

        uint32_t base_index = 0;
        for (const uint64_t vkey : voxel_keys) {
            auto vit = voxel_cache_.find(vkey);
            if (vit == voxel_cache_.end()) continue; // difensivo
            const auto& inst = vit->second.instance;

            for (const auto& v : sphere_template_vertices_) {
                const Ogre::Vector3 scaled(
                    v.position.x * inst.scale.x * 0.5f,
                    v.position.y * inst.scale.y * 0.5f,
                    v.position.z * inst.scale.z * 0.5f);
                const Ogre::Vector3 world_pos = inst.orientation * scaled + inst.position;
                const Ogre::Vector3 world_normal = (inst.orientation * v.normal).normalisedCopy();

                obj->position(world_pos);
                obj->normal(world_normal);
                obj->colour(colour);
            }
            for (const auto idx : sphere_template_indices_) {
                obj->index(base_index + idx);
            }
            base_index += static_cast<uint32_t>(sphere_template_vertices_.size());
        }

        obj->end();
    }

    void CioLioMapDisplay::applyColorToAllChunks() {
        // Cambiare colore/alpha tocca comunque tutti i chunk esistenti,
        // ma è un'azione manuale rara (l'utente cambia una property),
        // non un evento continuo — quindi va bene rigenerarli tutti qui.
        for (auto& kv : chunk_objects_) {
            rebuildChunk(kv.first);
        }
    }

    void CioLioMapDisplay::UpdateVisual() {
        applyColorToAllChunks();
    }

    void CioLioMapDisplay::reset() {
        MessageFilterDisplay::reset();
        for (auto& kv : chunk_objects_) {
            scene_node_->detachObject(kv.second);
            scene_manager_->destroyManualObject(kv.second);
        }
        chunk_objects_.clear();
        chunk_voxel_keys_.clear();
        voxel_cache_.clear();
    }

    void CioLioMapDisplay::onEnable() { scene_node_->setVisible(true); }
    void CioLioMapDisplay::onDisable() { scene_node_->setVisible(false); }

}  // namespace cio_lio_rviz

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(cio_lio_rviz::CioLioMapDisplay, rviz_common::Display)