#pragma once

#include <cstdint>
#include <memory>

#include "mavsdk_export.h"

namespace mavsdk {

class MavsdkImpl;
class ServerComponentImpl;
class ServerPluginImplBase;

/**
 * @brief This class represents a component, used to initialize a server plugin.
 */
class MAVSDK_PUBLIC ServerComponent {
public:
    /**
     * @private Constructor, used internally
     *
     * This constructor is not (and should not be) directly called by application code.
     */
    ServerComponent(MavsdkImpl& mavsdk_impl, uint8_t component_id, uint8_t mav_type);

    /**
     * @brief Destructor.
     */
    ~ServerComponent() = default;

    /**
     * @brief MAVLink component ID of this component
     */
    uint8_t component_id() const;

    /**
     * @brief Set system status of this MAVLink entity.
     *
     * The default system status is MAV_STATE_UNINIT.
     *
     * @param system_status system status.
     */
    void set_system_status(uint8_t system_status);

    /**
     * @brief Set the flight software version reported in AUTOPILOT_VERSION.
     *
     * Exposed here so the A35 bridge can spoof a PX4 Pro firmware version.
     * The upstream public API omits this; the impl method is exported in
     * libmavsdk.a. Value uses PX4 big-endian packing: major<<24|minor<<16|patch<<8|type.
     */
    void set_flight_sw_version(uint32_t flight_sw_version);

    /**
     * @brief Set the base mode reported in HEARTBEAT.
     *
     * Exposed so the A35 bridge can spoof a PX4 base_mode (e.g.
     * MAV_MODE_FLAG_CUSTOM_MODE_ENABLED). Upstream omits this public API.
     */
    void set_base_mode(uint8_t base_mode);

    /**
     * @brief Set the custom mode reported in HEARTBEAT (PX4 main/sub mode).
     */
    void set_custom_mode(uint32_t custom_mode);

    /**
     * @brief Add capability bits to the AUTOPILOT_VERSION response.
     *
     * ORs the given bits into the built-in AUTOPILOT_VERSION (msg 148)
     * capabilities mask, so the A35 bridge can report a full PX4 capability
     * set (e.g. 0x7FFF) instead of the default MAVLINK2-only value.
     */
    void add_capabilities(uint64_t capabilities);

    /**
     * @brief Set the vendor ID reported in AUTOPILOT_VERSION (msg 148).
     *
     * Exposed so the A35 bridge can report the AFC-7 vendor code (0x3838)
     * instead of the default 0, so QGC identifies the board vendor.
     * Upstream omits this public API; the impl method is exported in libmavsdk.a.
     */
    void set_vendor_id(uint16_t vendor_id);

    /**
     * @brief Set the product ID reported in AUTOPILOT_VERSION (msg 148).
     *
     * Exposed so the A35 bridge can report the AFC-7 board model (0x0701)
     * instead of the default 0, so QGC identifies the board model.
     * Upstream omits this public API; the impl method is exported in libmavsdk.a.
     */
    void set_product_id(uint16_t product_id);

private:
    std::shared_ptr<ServerComponentImpl> _impl;

    friend MavsdkImpl;
    friend ServerPluginImplBase;
};

} // namespace mavsdk
