#pragma once

#include <array>
#include <vector>

namespace rokae_vr_sim {

struct SimUdpSample {
    const char *name;
    // Raw UDP left-controller position in meters, before VRHandler mapping
    // and before the arm-node ROKAE/IK mapping.
    //
    // Field meaning:
    //   left_raw_x_m: raw UDP x, positive becomes final ROKAE/IK -Z.
    //   left_raw_y_m: raw UDP y, positive becomes final ROKAE/IK -Y.
    //   left_raw_z_m: raw UDP z, positive becomes final ROKAE/IK +X.
    //
    // Current translation chain:
    //   raw [x, y, z]
    //   -> VRHandler [z, -x, y]
    //   -> ROKAE/IK [z, -y, -x]
    //
    // Therefore, in this simulator:
    //   left_raw_x_m increases -> final ROKAE/IK -Z translation
    //   left_raw_y_m increases -> final ROKAE/IK -Y translation
    //   left_raw_z_m increases -> final ROKAE/IK +X translation
    double left_raw_x_m;
    double left_raw_y_m;
    double left_raw_z_m;
    // Raw UDP left-controller quaternion [w, x, y, z].
    double left_qw;
    double left_qx;
    double left_qy;
    double left_qz;
    // Simulated left LB/action button. The arm node still requires the real
    // bridge packet to have LB pressed before it plays these samples.
    bool left_lb;
};

// Ten cumulative left-controller UDP samples. The raw position moves along
// -raw_x, which becomes +ROKAE/IK z after the existing VRHandler and arm-node
// translation mappings. Keep the first sample at zero so it behaves like the
// LB press anchor frame.
inline constexpr std::array<SimUdpSample, 10> kSimUdpSamples{{
    {"sim_udp_00_anchor", 0.000, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, true},
    {"sim_udp_01_z_020mm", -0.020, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, true},
    {"sim_udp_02_z_040mm", -0.040, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, true},
    {"sim_udp_03_z_050mm", -0.050, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, true},
    {"sim_udp_04_z_080mm", -0.080, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, true},
    {"sim_udp_05_z_100mm", -0.100, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, true},
    {"sim_udp_06_z_150mm", -0.150, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, true},
    {"sim_udp_07_z_180mm", -0.180, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, true},
    {"sim_udp_08_z_200mm", -0.200, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, true},
    {"sim_udp_09_z_250mm", -0.250, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, true},
}};

inline bool left_lb_pressed(const std::vector<float> &raw)
{
    return raw.size() == 48u * 7u && raw[1u * 7u + 2u] > 0.5f;
}

inline std::vector<float> make_bridge_raw_data(const SimUdpSample &sample, bool left_lb)
{
    std::vector<float> raw(48u * 7u, 0.0f);

    auto set_row = [&](const int row,
                       const double x,
                       const double y,
                       const double z,
                       const double qw,
                       const double qx,
                       const double qy,
                       const double qz) {
        const size_t base = static_cast<size_t>(row) * 7u;
        raw[base + 0u] = static_cast<float>(x);
        raw[base + 1u] = static_cast<float>(y);
        raw[base + 2u] = static_cast<float>(z);
        raw[base + 3u] = static_cast<float>(qw);
        raw[base + 4u] = static_cast<float>(qx);
        raw[base + 5u] = static_cast<float>(qy);
        raw[base + 6u] = static_cast<float>(qz);
    };

    set_row(0, sample.left_raw_x_m, sample.left_raw_y_m, sample.left_raw_z_m,
            sample.left_qw, sample.left_qx, sample.left_qy, sample.left_qz);
    set_row(24, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0);

    if (left_lb && sample.left_lb) {
        raw[1u * 7u + 2u] = 1.0f;
    }

    return raw;
}

inline std::vector<float> apply_sample_to_bridge_raw_data(
    std::vector<float> raw,
    const SimUdpSample &sample)
{
    if (raw.size() != 48u * 7u) {
        raw = make_bridge_raw_data(sample, true);
    }

    raw[0u] = static_cast<float>(sample.left_raw_x_m);
    raw[1u] = static_cast<float>(sample.left_raw_y_m);
    raw[2u] = static_cast<float>(sample.left_raw_z_m);
    raw[3u] = static_cast<float>(sample.left_qw);
    raw[4u] = static_cast<float>(sample.left_qx);
    raw[5u] = static_cast<float>(sample.left_qy);
    raw[6u] = static_cast<float>(sample.left_qz);
    raw[1u * 7u + 2u] = sample.left_lb ? 1.0f : 0.0f;
    return raw;
}

}  // namespace rokae_vr_sim
