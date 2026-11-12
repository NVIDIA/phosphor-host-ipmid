/*
 * SPDX-FileCopyrightText: Copyright (c) 2024 NVIDIA CORPORATION & AFFILIATES.
 * All rights reserved. SPDX-License-Identifier: Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include <ipmiallowlist.hpp>
#include <ipmid/api.hpp>
#include <ipmid/utils.hpp>
#include <phosphor-logging/lg2.hpp>
#include <settings.hpp>
#include <xyz/openbmc_project/Control/Security/RestrictionMode/server.hpp>

#include <algorithm>
#include <functional>
#include <map>
#include <string>
#include <variant>
#include <vector>

using namespace sdbusplus::xyz::openbmc_project::Control::Security::server;

namespace ipmi
{

// put the filter provider in an unnamed namespace
namespace
{

/** @class AllowlistFilter
 *
 * Class that implements an IPMI message filter based
 * on incoming interface and a restriction mode setting
 */
class AllowlistFilter
{
  public:
    AllowlistFilter();
    ~AllowlistFilter() = default;
    AllowlistFilter(const AllowlistFilter&) = delete;
    AllowlistFilter(AllowlistFilter&&) = delete;
    AllowlistFilter& operator=(const AllowlistFilter&) = delete;
    AllowlistFilter& operator=(AllowlistFilter&&) = delete;

  private:
    void postInit();
    void cacheOsState();
    void handleOsStateChange(sdbusplus::message_t& m);
    void updateOsState(const std::string& value);
    void cacheRestrictedMode();
    void readStringProperty(const char* path, const char* intf,
                            const char* prop,
                            std::function<void(const std::string&)> onValue);
    void handleRestrictedModeChange(sdbusplus::message_t& m);
    void updateRestrictionMode(const std::string& value);
    ipmi::Cc filterMessage(ipmi::message::Request::ptr request);

    static constexpr RestrictionMode::Modes restrictionModeNone =
        RestrictionMode::Modes::None;
    static constexpr RestrictionMode::Modes restrictionModeAllowlist =
        RestrictionMode::Modes::Allowlist;
    static constexpr RestrictionMode::Modes restrictionModeRestricted =
        RestrictionMode::Modes::ProvisionedHostAllowlist;
    static constexpr RestrictionMode::Modes restrictionModeDenyAll =
        RestrictionMode::Modes::ProvisionedHostDisabled;

    RestrictionMode::Modes restrictionMode = restrictionModeNone;
    // Enforce the allowlist until OperatingSystemState says the host is
    // off or in POST.
    bool postCompleted = true;
    int channelSMM = -1;
    std::shared_ptr<sdbusplus::asio::connection> bus;
    std::unique_ptr<sdbusplus::bus::match_t> modeChangeMatch;
    std::unique_ptr<sdbusplus::bus::match_t> modeIntfAddedMatch;
    std::unique_ptr<sdbusplus::bus::match_t> osStateChangeMatch;
    std::unique_ptr<sdbusplus::bus::match_t> osStateIntfAddedMatch;

    static constexpr const char* restrictionModeIntf =
        "xyz.openbmc_project.Control.Security.RestrictionMode";
    static constexpr const char* restrictionModePath =
        "/xyz/openbmc_project/control/host0/restriction_mode";
    static constexpr const char* osStateIntf =
        "xyz.openbmc_project.State.OperatingSystem.Status";
    static constexpr const char* osStatePath =
        "/xyz/openbmc_project/state/host0";
    static constexpr const char* osStateInactive =
        "xyz.openbmc_project.State.OperatingSystem.Status.OSStatus.Inactive";
};

/**
 * @brief Find and return the channel number for the system interface.
 *
 * @return The channel number if found, otherwise -1.
 */
static inline int getSystemInterfaceChannel()
{
    ipmi::ChannelInfo chInfo;

    for (int channel = 0; channel < ipmi::maxIpmiChannels; channel++)
    {
        if (ipmi::getChannelInfo(channel, chInfo) != ipmi::ccSuccess)
        {
            continue;
        }

        if (static_cast<ipmi::EChannelMediumType>(chInfo.mediumType) ==
                ipmi::EChannelMediumType::systemInterface &&
            channel != ipmi::channelSystemIface)
        {
            lg2::info("System Interface channel number: {CHANNEL}", "CHANNEL",
                      channel);
            return channel;
        }
    }

    lg2::error("Unable to find System Interface Channel Info");
    return -1;
}

/**
 * @brief Constructor for the AllowlistFilter class.
 *
 * Initializes the D-Bus connection, registers the IPMI message filter,
 * and caches the restricted mode and POST complete status.
 */
AllowlistFilter::AllowlistFilter()
{
    lg2::info("Loading Allowlist filter");

    // Defer all use of globals defined in other translation units
    // (getSdBus, getSystemInterfaceChannel) to the asio post callback —
    // by the time post_work fires, all module-load constructors have run
    // so the static-init-order hazard is gone. Registering the filter is
    // safe here because ipmi::registerFilter only mutates a function-local
    // static container.
    ipmi::registerFilter(ipmi::prioOpenBmcBase,
                         [this](ipmi::message::Request::ptr request) {
        return filterMessage(request);
    });

    post_work([this]() {
        bus = getSdBus();
        channelSMM = getSystemInterfaceChannel();
        postInit();
    });
}

/**
 * @brief Read a string property without blocking the event loop.
 *
 * Looks up the owning service through the object mapper, then reads the
 * property. On failure the current cached value is kept.
 */
void AllowlistFilter::readStringProperty(
    const char* path, const char* intf, const char* prop,
    std::function<void(const std::string&)> onValue)
{
    bus->async_method_call(
        [this, path, intf, prop, onValue = std::move(onValue)](
            const boost::system::error_code& ec,
            const std::map<std::string, std::vector<std::string>>& objects) {
        if (ec || objects.empty())
        {
            lg2::info("{INTF} not available yet on {PATH}", "INTF", intf,
                      "PATH", path);
            return;
        }
        bus->async_method_call(
            [intf, prop, onValue](const boost::system::error_code& ec2,
                                  const std::variant<std::string>& value) {
            if (ec2)
            {
                lg2::error("Failed to read {INTF}.{PROP}: {ERR}", "INTF", intf,
                           "PROP", prop, "ERR", ec2.message());
                return;
            }
            onValue(std::get<std::string>(value));
        },
            objects.begin()->first, path, "org.freedesktop.DBus.Properties",
            "Get", intf, prop);
    },
        "xyz.openbmc_project.ObjectMapper",
        "/xyz/openbmc_project/object_mapper",
        "xyz.openbmc_project.ObjectMapper", "GetObject", path,
        std::vector<std::string>{intf});
}

/**
 * @brief Cache the restricted mode.
 *
 * Reads RestrictionMode from D-Bus; it stays None until the read succeeds.
 */
void AllowlistFilter::cacheRestrictedMode()
{
    readStringProperty(
        restrictionModePath, restrictionModeIntf, "RestrictionMode",
        [this](const std::string& mode) { updateRestrictionMode(mode); });
}

/**
 * @brief Update the restriction mode.
 *
 * Converts the string value to a RestrictionMode enum and updates the internal
 * variable.
 */
void AllowlistFilter::updateRestrictionMode(const std::string& value)
{
    restrictionMode = RestrictionMode::convertModesFromString(value);
    lg2::info("Updated restriction mode: {MODE}", "MODE",
              static_cast<int>(restrictionMode));
}

/**
 * @brief Handle changes in the restriction mode.
 *
 * Reads the signal member from the message and updates the restriction mode
 * based on the property changes.
 */
void AllowlistFilter::handleRestrictedModeChange(sdbusplus::message_t& m)
{
    std::string signal = m.get_member();
    if (signal == "PropertiesChanged")
    {
        std::string intf;
        std::vector<std::pair<std::string, ipmi::Value>> propertyList;
        m.read(intf, propertyList);
        for (const auto& property : propertyList)
        {
            if (property.first == "RestrictionMode")
            {
                updateRestrictionMode(std::get<std::string>(property.second));
            }
        }
    }
    else if (signal == "InterfacesAdded")
    {
        sdbusplus::object_path path;
        DbusInterfaceMap restModeObj;
        m.read(path, restModeObj);
        auto intfItr = restModeObj.find(restrictionModeIntf);
        if (intfItr == restModeObj.end())
        {
            return;
        }
        PropertyMap& propertyList = intfItr->second;
        auto itr = propertyList.find("RestrictionMode");
        if (itr == propertyList.end())
        {
            return;
        }
        updateRestrictionMode(std::get<std::string>(itr->second));
    }
}

/**
 * @brief Track POST complete from the host OperatingSystemState.
 *
 * Inactive means the host is off or in POST; any other state means POST
 * has completed.
 */
void AllowlistFilter::updateOsState(const std::string& value)
{
    bool completed = (value != osStateInactive);
    if (completed != postCompleted)
    {
        postCompleted = completed;
        lg2::info(postCompleted ? "Updated to POST Complete"
                                : "Updated to !POST Complete");
    }
}

void AllowlistFilter::cacheOsState()
{
    readStringProperty(
        osStatePath, osStateIntf, "OperatingSystemState",
        [this](const std::string& state) { updateOsState(state); });
}

void AllowlistFilter::handleOsStateChange(sdbusplus::message_t& m)
{
    std::string signal = m.get_member();
    if (signal == "PropertiesChanged")
    {
        std::string intf;
        PropertyMap propertyList;
        m.read(intf, propertyList);
        auto itr = propertyList.find("OperatingSystemState");
        if (itr != propertyList.end())
        {
            updateOsState(std::get<std::string>(itr->second));
        }
    }
    else if (signal == "InterfacesAdded")
    {
        sdbusplus::object_path path;
        DbusInterfaceMap objects;
        m.read(path, objects);
        auto intfItr = objects.find(osStateIntf);
        if (intfItr == objects.end())
        {
            return;
        }
        auto itr = intfItr->second.find("OperatingSystemState");
        if (itr != intfItr->second.end())
        {
            updateOsState(std::get<std::string>(itr->second));
        }
    }
}

/**
 * @brief Initialize the matches for the restriction mode and POST complete
 * status.
 *
 * Sets up the D-Bus matches for the restriction mode and POST complete status
 * signals and connects them to the respective handler functions.
 */
void AllowlistFilter::postInit()
{
    namespace rules = sdbusplus::bus::match::rules;

    const std::string filterStrModeChange =
        rules::type::signal() + rules::member("PropertiesChanged") +
        rules::interface("org.freedesktop.DBus.Properties") +
        rules::argN(0, restrictionModeIntf);

    const std::string filterStrModeIntfAdd =
        rules::interfacesAdded() + rules::argNpath(0, restrictionModePath);

    modeChangeMatch = std::make_unique<sdbusplus::bus::match_t>(
        *bus, filterStrModeChange,
        [this](sdbusplus::message_t& m) { handleRestrictedModeChange(m); });

    modeIntfAddedMatch = std::make_unique<sdbusplus::bus::match_t>(
        *bus, filterStrModeIntfAdd,
        [this](sdbusplus::message_t& m) { handleRestrictedModeChange(m); });

    osStateChangeMatch = std::make_unique<sdbusplus::bus::match_t>(
        *bus, rules::propertiesChanged(osStatePath, osStateIntf),
        [this](sdbusplus::message_t& m) { handleOsStateChange(m); });

    osStateIntfAddedMatch = std::make_unique<sdbusplus::bus::match_t>(
        *bus, rules::interfacesAdded() + rules::argNpath(0, osStatePath),
        [this](sdbusplus::message_t& m) { handleOsStateChange(m); });

    cacheRestrictedMode();
    cacheOsState();
}

/**
 * @brief Check if the request is in the allowlist.
 *
 * @param[in] request - IPMI messahe request
 * @returns true if the request is in the allowlist, false otherwise.
 */
bool isInAllowlist(const ipmi::message::Request::ptr& request)
{
    // not check channel mask
    return std::any_of(allowlist.cbegin(), allowlist.cend(),
                       [&](const netfncmd_tuple& entry) {
        return std::get<0>(entry) == request->ctx->netFn &&
               std::get<1>(entry) == request->ctx->cmd;
    });
}

/**
 * @brief Check if the request is in the allowlist with channel mask.
 *
 * @param[in] request - IPMI messahe request
 * @returns true if the request is in the allowlist, false otherwise.
 */
bool isInAllowlistWithChannel(const ipmi::message::Request::ptr& request)
{
    // check channel mask
    auto channelMask = static_cast<unsigned short>(1 << request->ctx->channel);
    return std::binary_search(
        allowlist.cbegin(), allowlist.cend(),
        std::make_tuple(request->ctx->netFn, request->ctx->cmd, channelMask),
        [](const netfncmd_tuple& first, const netfncmd_tuple& value) {
        return (std::get<2>(first) & std::get<2>(value))
                   ? first <
                         std::make_tuple(std::get<0>(value), std::get<1>(value),
                                         std::get<2>(first))
                   : first < value;
    });
}

/**
 * @brief Filter IPMI messages with RestrictedMode
 *
 * @param[in] request - IPMI messahe request
 * @returns IPMI completion code success or error.
 */
ipmi::Cc AllowlistFilter::filterMessage(ipmi::message::Request::ptr request)
{
    // no special handling for non-system-interface channels
    if (!(request->ctx->channel == ipmi::channelSystemIface ||
          request->ctx->channel == channelSMM))
    {
        return ipmi::ccSuccess;
    }

    // Allow all commands before POST completes
    if (!postCompleted)
    {
        return ipmi::ccSuccess;
    }

    bool allowed = true;
    switch (restrictionMode)
    {
        case restrictionModeNone: // None mode
            allowed = true;
            break;
        case restrictionModeAllowlist: // Allowlist mode
            allowed = isInAllowlist(request);
            break;
        case restrictionModeRestricted: // ProvisionedHostAllowlist mode
            allowed = isInAllowlistWithChannel(request);
            break;
        case restrictionModeDenyAll: // ProvisionedHostDisabled mode
        default:                     // mode not supported
            allowed = false;
            break;
    }

    if (!allowed)
    {
        lg2::error(
            "Blocked IPMI cmd netfn={NETFN} cmd={CMD} ch={CH} reason=not-in-allowlist",
            "NETFN", request->ctx->netFn, "CMD", request->ctx->cmd, "CH",
            request->ctx->channel);
        return ipmi::ccInsufficientPrivilege;
    }

    return ipmi::ccSuccess;
}

// instantiate the AllowlistFilter when this shared object is loaded.
// Use a function-local static + __attribute__((constructor)) trigger so the
// AllowlistFilter ctor runs at module-init time but its dependencies on
// globals defined in other translation units (getSdBus / getIoContext via
// post_work) only resolve on first call to getAllowlistFilter(), which the
// constructor attribute schedules with the lowest user priority (65535,
// i.e. last) — by then every other global has been constructed, closing
// the static-init-order hazard Coverity flags as GLOBAL_INIT_ORDER.
AllowlistFilter& getAllowlistFilter()
{
    static AllowlistFilter instance;
    return instance;
}

__attribute__((constructor(65535))) static void registerAllowlistFilter()
{
    (void)getAllowlistFilter();
}

} // namespace

} // namespace ipmi
