#pragma once 
#include "geometry_msgs/msg/pose_stamped.hpp"
#include <unordered_map>
#include <string>
#include <vector>

struct TagPosition {
    std::string id;
    double x;
    double y;
    double z;
};

// Known reference tags, indexed by an integer so particles can keep their
// per-tag state in a vector, plus the parameters of the phase model.
class RfidTagsInfo {
private:
    std::unordered_map<std::string, int> m_indexById;
    std::vector<TagPosition> m_tags;
    double m_wavelength = 0.34;
    // Antenna phase centre: x, y in the robot frame, z as height above the floor
    double m_antennaX = 0.0;
    double m_antennaY = 0.0;
    double m_antennaZ = 0.0;

public:
    
    RfidTagsInfo(){};

    void addTagInfo(const std::string& tagId,
                    const geometry_msgs::msg::PoseStamped& tagPose) {
        TagPosition tag{tagId, tagPose.pose.position.x, tagPose.pose.position.y, tagPose.pose.position.z};
        auto it = m_indexById.find(tagId);
        if(it != m_indexById.end()) {
            m_tags[it->second] = tag;
            return;
        }
        m_indexById[tagId] = static_cast<int>(m_tags.size());
        m_tags.push_back(tag);
    }

    // Index of a known tag, -1 if the id is not a reference tag
    int getTagIndex(const std::string& id) const {
        auto it = m_indexById.find(id);
        return it != m_indexById.end() ? it->second : -1;
    }

    const TagPosition& getTag(int index) const { return m_tags[index]; }

    size_t size() const { return m_tags.size(); }

    void setPhaseModel(double wavelength, double antennaX, double antennaY, double antennaZ) {
        m_wavelength = wavelength;
        m_antennaX = antennaX;
        m_antennaY = antennaY;
        m_antennaZ = antennaZ;
    }

    double getWavelength() const { return m_wavelength; }
    double getAntennaX() const { return m_antennaX; }
    double getAntennaY() const { return m_antennaY; }
    double getAntennaZ() const { return m_antennaZ; }
};
