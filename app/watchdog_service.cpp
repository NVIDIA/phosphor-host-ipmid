#include "watchdog_service.hpp"

#include <systemd/sd-bus.h>

#include <ipmid/api.hpp>
#include <phosphor-logging/elog-errors.hpp>
#include <phosphor-logging/elog.hpp>
#include <phosphor-logging/lg2.hpp>
#include <sdbusplus/bus.hpp>
#include <sdbusplus/exception.hpp>
#include <sdbusplus/message.hpp>
#include <xyz/openbmc_project/Common/error.hpp>
#include <xyz/openbmc_project/State/Watchdog/server.hpp>

#include <exception>
#include <map>
#include <stdexcept>
#include <string>
#include <variant>

using phosphor::logging::elog;
using phosphor::logging::entry;
using phosphor::logging::level;
using phosphor::logging::log;
using sdbusplus::common::xyz::openbmc_project::state::convertForMessage;
using sdbusplus::error::xyz::openbmc_project::common::InternalFailure;
using sdbusplus::server::xyz::openbmc_project::state::Watchdog;

static constexpr auto wdService = "xyz.openbmc_project.Watchdog";
static constexpr auto wdPath = "/xyz/openbmc_project/watchdog/host0";
static constexpr auto propIntf = "org.freedesktop.DBus.Properties";

/** @brief Propagate a missing watchdog owner to the IPMI handler. */
static void rethrowIfNoOwner(const std::exception& e)
{
    const auto* error =
        dynamic_cast<const sdbusplus::exception::SdBusError*>(&e);
    if (error &&
        sd_bus_error_has_names(error->get_error(), SD_BUS_ERROR_SERVICE_UNKNOWN,
                               SD_BUS_ERROR_NAME_HAS_NO_OWNER))
    {
        throw;
    }
}

WatchdogService::WatchdogService() : bus(ipmid_get_sd_bus_connection()) {}

void WatchdogService::resetTimeRemaining(bool enableWatchdog)
{
    auto request = bus.new_method_call(
        wdService, wdPath, Watchdog::interface, "ResetTimeRemaining");
    request.append(enableWatchdog);
    try
    {
        auto response = bus.call(request);
    }
    catch (const std::exception& e)
    {
        rethrowIfNoOwner(e);
        lg2::error("WatchdogService: Method error resetting time remaining, "
                   "ENABLE_WATCHDOG: {ENABLE_WATCHDOG}, ERROR: {ERROR}",
                   "ENABLE_WATCHDOG", enableWatchdog, "ERROR", e);
        elog<InternalFailure>();
    }
}

WatchdogService::Properties WatchdogService::getProperties()
{
    auto request = bus.new_method_call(wdService, wdPath, propIntf, "GetAll");
    request.append(Watchdog::interface);

    std::map<std::string, std::variant<bool, uint64_t, std::string>> properties;
    try
    {
        auto response = bus.call(request);
        response.read(properties);
    }
    catch (const std::exception& e)
    {
        rethrowIfNoOwner(e);
        lg2::error("WatchdogService: Method error getting properties: {ERROR}",
                   "ERROR", e);
        elog<InternalFailure>();
    }

    try
    {
        Properties wdProp;
        wdProp.initialized = std::get<bool>(properties.at("Initialized"));
        wdProp.enabled = std::get<bool>(properties.at("Enabled"));
        wdProp.expireAction = Watchdog::convertActionFromString(
            std::get<std::string>(properties.at("ExpireAction")));
        wdProp.timerUse = Watchdog::convertTimerUseFromString(
            std::get<std::string>(properties.at("CurrentTimerUse")));
        wdProp.expiredTimerUse = Watchdog::convertTimerUseFromString(
            std::get<std::string>(properties.at("ExpiredTimerUse")));

        wdProp.interval = std::get<uint64_t>(properties.at("Interval"));
        wdProp.timeRemaining =
            std::get<uint64_t>(properties.at("TimeRemaining"));
        return wdProp;
    }
    catch (const std::exception& e)
    {
        lg2::error("WatchdogService: Decode error in get properties: {ERROR}",
                   "ERROR", e);
        elog<InternalFailure>();
    }

    // Needed instead of elog<InternalFailure>() since the compiler can't
    // deduce the that elog<>() always throws
    throw std::runtime_error(
        "WatchdogService: Should not reach end of getProperties");
}

template <typename T>
T WatchdogService::getProperty(const std::string& key)
{
    auto request = bus.new_method_call(wdService, wdPath, propIntf, "Get");
    request.append(Watchdog::interface, key);
    try
    {
        auto response = bus.call(request);
        auto value = response.unpack<std::variant<T>>();

        return std::get<T>(value);
    }
    catch (const std::exception& e)
    {
        rethrowIfNoOwner(e);
        lg2::error("WatchdogService: Method error getting {PROPERTY}: {ERROR}",
                   "PROPERTY", key, "ERROR", e);
        elog<InternalFailure>();
    }

    // Needed instead of elog<InternalFailure>() since the compiler can't
    // deduce the that elog<>() always throws
    throw std::runtime_error(
        "WatchdogService: Should not reach end of getProperty");
}

template <typename T>
void WatchdogService::setProperty(const std::string& key, const T& val)
{
    auto request = bus.new_method_call(wdService, wdPath, propIntf, "Set");
    request.append(Watchdog::interface, key, std::variant<T>(val));
    try
    {
        auto response = bus.call(request);
    }
    catch (const std::exception& e)
    {
        rethrowIfNoOwner(e);
        lg2::error("WatchdogService: Method error setting {PROPERTY}: {ERROR}",
                   "PROPERTY", key, "ERROR", e);
        elog<InternalFailure>();
    }
}

bool WatchdogService::getInitialized()
{
    return getProperty<bool>("Initialized");
}

void WatchdogService::setInitialized(bool initialized)
{
    setProperty("Initialized", initialized);
}

void WatchdogService::setEnabled(bool enabled)
{
    setProperty("Enabled", enabled);
}

void WatchdogService::setLogTimeout(bool LogTimeout)
{
    setProperty("LogTimeout", LogTimeout);
}

void WatchdogService::setExpireAction(Action expireAction)
{
    setProperty("ExpireAction", convertForMessage(expireAction));
}

void WatchdogService::setTimerUse(TimerUse timerUse)
{
    setProperty("CurrentTimerUse", convertForMessage(timerUse));
}

void WatchdogService::setExpiredTimerUse(TimerUse timerUse)
{
    setProperty("ExpiredTimerUse", convertForMessage(timerUse));
}

void WatchdogService::setInterval(uint64_t interval)
{
    setProperty("Interval", interval);
}
