#include "config.h"

#include "dbus-sdr/sdrutils.hpp"
#include "dbus-sdr/storagecommands.hpp"
#include "fru_discovery.hpp"
#include "sdr_build.hpp"
#include "sdr_metadata.hpp"
#include "sdr_repository.hpp"
#include "stable_ids.hpp"

#include <boost/algorithm/string.hpp>
#include <boost/asio/detached.hpp>
#include <boost/container/flat_map.hpp>
#include <ipmid/api.hpp>
#include <ipmid/message.hpp>
#include <ipmid/types.hpp>
#include <phosphor-logging/lg2.hpp>
#include <sdbusplus/message/types.hpp>
#include <sdbusplus/timer.hpp>

#include <array>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <string_view>

static constexpr bool DEBUG = false;

namespace ipmi
{

namespace storage
{

constexpr static const size_t maxFruSdrNameSize = 16;
using ObjectType =
    boost::container::flat_map<std::string,
                               boost::container::flat_map<std::string, Value>>;
using ManagedObjectType =
    boost::container::flat_map<sdbusplus::message::object_path, ObjectType>;
using ManagedEntry = std::pair<sdbusplus::message::object_path, ObjectType>;

constexpr static const char* fruDeviceServiceName =
    "xyz.openbmc_project.FruDevice";
constexpr static const size_t writeTimeoutSeconds = 10;
constexpr static const char* chassisTypeRackMount = "23";
constexpr static const char* chassisTypeMainServer = "17";

static std::vector<uint8_t> fruCache;
static constexpr uint16_t invalidBus = 0xFFFF;
static constexpr uint8_t invalidAddr = 0xFF;
static constexpr uint8_t typeASCIILatin8 = 0xC0;
static uint16_t cacheBus = invalidBus;
static uint8_t cacheAddr = invalidAddr;
static uint8_t lastDevId = 0xFF;

static uint16_t writeBus = invalidBus;
static uint8_t writeAddr = invalidAddr;

std::unique_ptr<sdbusplus::Timer> writeTimer = nullptr;
static std::vector<sdbusplus::bus::match_t> fruMatches;

ManagedObjectType frus;
static bool fruIdsExhausted = false;
static FruDiscoveryState fruDiscovery;
static uint64_t fruProviderEpoch = 0;
static sensor::FruNames fruNames;
#ifdef USING_ENTITY_MANAGER_DECORATORS
static std::unique_ptr<boost::asio::steady_timer> fruNamesTimer;
static bool fruNamesRunning = false;
static bool fruNamesScheduled = false;
static bool fruNamesDirty = false;
static sensor::SdrBuildRecovery fruNamesRecovery;
static constexpr const char* i2cDecorator =
    "xyz.openbmc_project.Inventory.Decorator.I2CDevice";
#endif
// IDs remain bound to physical locations throughout the daemon lifetime.
boost::container::flat_map<uint8_t, std::pair<uint16_t, uint8_t>> deviceHashes;

std::optional<sensor::FruDirectory> cachedFruDirectory()
{
    if (!fruDiscovery.ready() || fruIdsExhausted)
    {
        return std::nullopt;
    }
    sensor::FruDirectory result{fruProviderEpoch, {}};
    result.bindings.insert(deviceHashes.begin(), deviceHashes.end());
    return result;
}

std::map<sensor::FruLocation, std::string> cachedFruNames()
{
    return fruNames.resolved();
}

void registerStorageFRUFunctions() __attribute__((constructor));

bool writeFru(const std::vector<uint8_t>& fru)
{
    if (writeBus == invalidBus && writeAddr == invalidAddr)
    {
        return true;
    }
    lastDevId = 0xFF;
    std::shared_ptr<sdbusplus::asio::connection> dbus = getSdBus();
    sdbusplus::message_t writeFru = dbus->new_method_call(
        fruDeviceServiceName, "/xyz/openbmc_project/FruDevice",
        "xyz.openbmc_project.FruDeviceManager", "WriteFru");
    writeFru.append(writeBus, writeAddr, fru);
    try
    {
        sdbusplus::message_t writeFruResp = dbus->call(writeFru);
    }
    catch (const sdbusplus::exception_t&)
    {
        // todo: log sel?
        lg2::error("error writing fru");
        return false;
    }
    writeBus = invalidBus;
    writeAddr = invalidAddr;
    return true;
}

void writeFruCache()
{
    writeFru(fruCache);
}

void createTimers()
{
    writeTimer = std::make_unique<sdbusplus::Timer>(writeFruCache);
}

void recalculateHashes()
{
    using Location = std::pair<uint16_t, uint8_t>;
    static sensor::StableIds<Location, uint8_t> ids([] {
        std::vector<uint8_t> pool;
        for (uint16_t id = 1; id < 0xff; ++id)
        {
            pool.push_back(static_cast<uint8_t>(id));
        }
        return pool;
    }());
    static std::optional<Location> baseboard;
    decltype(deviceHashes) nextHashes;
    for (const auto& fru : frus)
    {
        auto fruIface = fru.second.find("xyz.openbmc_project.FruDevice");
        if (fruIface == fru.second.end())
        {
            continue;
        }

        auto busFind = fruIface->second.find("BUS");
        auto addrFind = fruIface->second.find("ADDRESS");
        if (busFind == fruIface->second.end() ||
            addrFind == fruIface->second.end())
        {
            lg2::info("fru device missing Bus or Address, fru: {FRU}", "FRU",
                      fru.first.str);
            continue;
        }

        uint16_t fruBus = std::get<uint32_t>(busFind->second);
        uint8_t fruAddr = std::get<uint32_t>(addrFind->second);
        auto chassisFind = fruIface->second.find("CHASSIS_TYPE");
        std::string chassisType;
        if (chassisFind != fruIface->second.end())
        {
            chassisType = std::get<std::string>(chassisFind->second);
        }

        std::pair<uint16_t, uint8_t> newDev(fruBus, fruAddr);

        const bool isBaseboard = chassisType == chassisTypeRackMount ||
                                 chassisType == chassisTypeMainServer;
        if (isBaseboard && (!baseboard || *baseboard == newDev))
        {
            baseboard = newDev;
            nextHashes.emplace(0, newDev);
            continue;
        }
        // Keep the legacy preferred ID on first discovery, then bind it to
        // the physical location so later label changes cannot redirect it.
        auto preferred =
            static_cast<uint8_t>(std::hash<std::string>{}(fru.first.str));
        if (preferred == 0 || preferred == 0xff)
        {
            preferred = 1;
        }
        auto id = ids.allocate(newDev, preferred);
        if (!id)
        {
            lg2::error("FRU device ID space exhausted");
            fruIdsExhausted = true;
            invalidateSdrRepository();
            return;
        }
        nextHashes.emplace(*id, newDev);
    }
    deviceHashes = std::move(nextHashes);
    fruIdsExhausted = false;
    invalidateSdrRepository();
}

static void replaceCacheFru(
    const std::shared_ptr<sdbusplus::asio::connection>& bus,
    boost::asio::yield_context& yield,
    [[maybe_unused]] const std::optional<std::string>& path = std::nullopt)
{
    const auto revision = fruDiscovery.beginRefresh();
    if (!revision)
    {
        return;
    }
    try
    {
        boost::system::error_code ec;
        auto nextFrus = bus->yield_method_call<ManagedObjectType>(
            yield, ec, fruDeviceServiceName, "/",
            "org.freedesktop.DBus.ObjectManager", "GetManagedObjects");
        if (!fruDiscovery.finishRefresh(*revision, !ec))
        {
            if (ec)
            {
                lg2::error("FRU directory acquisition failed: {ERROR}", "ERROR",
                           ec.message());
            }
            return;
        }
        frus = std::move(nextFrus);
        recalculateHashes();
        lastDevId = 0xFF;
    }
    catch (...)
    {
        fruDiscovery.finishRefresh(*revision, false);
        fruDiscovery.invalidate();
        throw;
    }
}

static bool ensureFruDiscovery(const ipmi::Context::ptr& ctx)
{
    if (!fruDiscovery.ready() && ctx)
    {
        replaceCacheFru(ctx->bus, ctx->yield);
    }
    return fruDiscovery.ready();
}

std::pair<ipmi::Cc, std::vector<uint8_t>> getFru(
    ipmi::Context::ptr ctx, uint8_t devId, bool forWrite = false)
{
    if (!ensureFruDiscovery(ctx))
    {
        return {ipmi::ccBusy, {}};
    }
    if (lastDevId == devId && devId != 0xFF)
    {
        return {ipmi::ccSuccess, fruCache};
    }

    auto deviceFind = deviceHashes.find(devId);
    if (deviceFind == deviceHashes.end())
    {
        return {IPMI_CC_SENSOR_INVALID, {}};
    }

    const auto [bus, address] = deviceFind->second;
    const auto revision = fruDiscovery.revision();

    boost::system::error_code ec;

    std::vector<uint8_t> fru =
        ctx->bus->yield_method_call<std::vector<uint8_t>>(
            ctx->yield, ec, fruDeviceServiceName,
            "/xyz/openbmc_project/FruDevice",
            "xyz.openbmc_project.FruDeviceManager", "GetRawFru", bus, address);
    if (ec)
    {
        lg2::error("Couldn't get raw fru: {ERROR}", "ERROR", ec.message());

        return {ipmi::ccResponseError, {}};
    }
    if (revision != fruDiscovery.revision())
    {
        return {ipmi::ccBusy, {}};
    }

    // A partial write owns fruCache until the timer commits it. Check
    // after the D-Bus yield as another command may have started a write.
    if (writeTimer && writeTimer->isRunning())
    {
        if (bus == writeBus && address == writeAddr)
        {
            return {ipmi::ccSuccess, fruCache};
        }
        if (forWrite)
        {
            return {ipmi::ccBusy, {}};
        }
        // Serve other reads without replacing the pending data or target.
        return {ipmi::ccSuccess, std::move(fru)};
    }

    cacheBus = bus;
    cacheAddr = address;
    lastDevId = devId;
    fruCache = fru;

    return {ipmi::ccSuccess, fru};
}

void writeFruIfRunning()
{
    if (!writeTimer->isRunning())
    {
        return;
    }
    writeTimer->stop();
    writeFruCache();
}

#ifdef USING_ENTITY_MANAGER_DECORATORS
static void scheduleFruNames(std::chrono::steady_clock::duration delay,
                             bool reset = true);

static void refreshFruNames(boost::asio::yield_context yield)
{
    using Tree =
        std::map<std::string, std::map<std::string, std::vector<std::string>>>;
    auto bus = getSdBus();
    boost::system::error_code ec;
    auto tree = bus->yield_method_call<Tree>(
        yield, ec, "xyz.openbmc_project.ObjectMapper",
        "/xyz/openbmc_project/object_mapper",
        "xyz.openbmc_project.ObjectMapper", "GetSubTree", inventoryRootPath, 0,
        std::vector<std::string>{i2cDecorator});
    if (ec)
    {
        throw sensor::SdrBuildError("FRU name inventory acquisition failed");
    }
    bool failed = false;
    for (const auto& [path, providers] : tree)
    {
        for (const auto& [provider, interfaces] : providers)
        {
            auto token = fruNames.begin({provider, path});
            auto props = bus->yield_method_call<PropertyMap>(
                yield, ec, provider, path, "org.freedesktop.DBus.Properties",
                "GetAll", i2cDecorator);
            if (ec)
            {
                failed = true;
                continue;
            }
            auto busProp = props.find("Bus");
            auto addressProp = props.find("Address");
            auto nameProp = props.find("Name");
            const auto* busValue =
                busProp == props.end()
                    ? nullptr
                    : std::get_if<uint64_t>(&busProp->second);
            const auto* address =
                addressProp == props.end()
                    ? nullptr
                    : std::get_if<uint64_t>(&addressProp->second);
            const auto* name =
                nameProp == props.end()
                    ? nullptr
                    : std::get_if<std::string>(&nameProp->second);
            if (!busValue || !address || *busValue > UINT16_MAX ||
                *address > UINT8_MAX || (nameProp != props.end() && !name))
            {
                failed = true;
                continue;
            }
            auto committed = fruNames.commit(
                token,
                {static_cast<uint16_t>(*busValue),
                 static_cast<uint8_t>(*address)},
                name ? *name : "");
            if (!committed)
            {
                failed = true;
            }
            else if (*committed)
            {
                lg2::info(
                    "FRU locator name resolved: bus={BUS} address={ADDRESS} name={FRU_NAME}",
                    "BUS", *busValue, "ADDRESS", *address, "FRU_NAME",
                    name ? name->substr(0, maxFruSdrNameSize) : "");
                notifyFruNamesChanged();
            }
        }
    }
    if (failed)
    {
        throw sensor::SdrBuildError("FRU name acquisition incomplete");
    }
}

static void scheduleFruNames(std::chrono::steady_clock::duration delay,
                             bool reset)
{
    if (reset)
    {
        fruNamesRecovery.reset();
    }
    if (fruNamesRunning)
    {
        fruNamesDirty = true;
        return;
    }
    if (fruNamesScheduled)
    {
        return;
    }
    fruNamesScheduled = true;
    if (!fruNamesTimer)
    {
        fruNamesTimer =
            std::make_unique<boost::asio::steady_timer>(*getIoContext());
    }
    fruNamesTimer->expires_after(delay);
    fruNamesTimer->async_wait([](const boost::system::error_code& error) {
        fruNamesScheduled = false;
        if (error)
        {
            return;
        }
        fruNamesRunning = true;
        fruNamesDirty = false;
        try
        {
            boost::asio::spawn(*getIoContext(), refreshFruNames,
                               [](std::exception_ptr error) {
                fruNamesRunning = false;
                if (fruNamesDirty)
                {
                    scheduleFruNames(std::chrono::milliseconds(50));
                }
                else if (error)
                {
                    bool retryable = false;
                    try
                    {
                        std::rethrow_exception(error);
                    }
                    catch (const sensor::SdrBuildError&)
                    {
                        retryable = true;
                    }
                    catch (const sdbusplus::exception_t&)
                    {
                        retryable = true;
                    }
                    catch (...)
                    {}
                    if (auto delay = fruNamesRecovery.failed(retryable))
                    {
                        scheduleFruNames(*delay, false);
                    }
                    else
                    {
                        lg2::warning(
                            "FRU name refresh degraded; retaining completed metadata");
                    }
                }
                else
                {
                    fruNamesRecovery.reset();
                }
            });
        }
        catch (const std::exception& exception)
        {
            fruNamesRunning = false;
            fruNamesRecovery.failed(false);
            lg2::warning("FRU name coroutine setup failed: {ERROR}", "ERROR",
                         exception.what());
        }
    });
}

// Inspect interface names without decoding arbitrary inventory property types.
static bool hasI2cDecorator(sdbusplus::message_t& message, std::string& path,
                            bool added)
{
    auto* raw = message.get();
    const char* object = nullptr;
    if (sd_bus_message_read_basic(raw, 'o', &object) <= 0 || !object)
    {
        return false;
    }
    path = object;
    if (!added)
    {
        std::vector<std::string> interfaces;
        message.read(interfaces);
        return std::ranges::find(interfaces, i2cDecorator) != interfaces.end();
    }
    if (sd_bus_message_enter_container(raw, 'a', "{sa{sv}}") <= 0)
    {
        return false;
    }
    while (sd_bus_message_enter_container(raw, 'e', "sa{sv}") > 0)
    {
        const char* interface = nullptr;
        if (sd_bus_message_read_basic(raw, 's', &interface) <= 0 || !interface)
        {
            return false;
        }
        if (std::string_view(interface) == i2cDecorator)
        {
            return true;
        }
        if (sd_bus_message_skip(raw, "a{sv}") < 0 ||
            sd_bus_message_exit_container(raw) < 0)
        {
            return false;
        }
    }
    return false;
}
#endif

void startMatch(void)
{
    if (fruMatches.size())
    {
        return;
    }

    fruMatches.reserve(7);

    auto bus = getSdBus();
    fruMatches.emplace_back(*bus,
                            "type='signal',arg0path='/xyz/openbmc_project/"
                            "FruDevice/',member='InterfacesAdded'",
                            [](sdbusplus::message_t& message) {
        sdbusplus::message::object_path path;
        ObjectType object;
        try
        {
            message.read(path, object);
        }
        catch (const sdbusplus::exception_t&)
        {
            return;
        }
        auto findType = object.find("xyz.openbmc_project.FruDevice");
        if (findType == object.end())
        {
            return;
        }
        writeFruIfRunning();
        fruDiscovery.changed();
        frus[path] = object;
        recalculateHashes();
        lastDevId = 0xFF;
    });

    fruMatches.emplace_back(*bus,
                            "type='signal',arg0path='/xyz/openbmc_project/"
                            "FruDevice/',member='InterfacesRemoved'",
                            [](sdbusplus::message_t& message) {
        sdbusplus::message::object_path path;
        std::set<std::string> interfaces;
        try
        {
            message.read(path, interfaces);
        }
        catch (const sdbusplus::exception_t&)
        {
            return;
        }
        auto findType = interfaces.find("xyz.openbmc_project.FruDevice");
        if (findType == interfaces.end())
        {
            return;
        }
        writeFruIfRunning();
        fruDiscovery.changed();
        frus.erase(path);
        recalculateHashes();
        lastDevId = 0xFF;
    });

    fruMatches.emplace_back(
        *bus,
        "type='signal',sender='org.freedesktop.DBus',"
        "interface='org.freedesktop.DBus',member='NameOwnerChanged',"
        "arg0='xyz.openbmc_project.FruDevice'",
        [](sdbusplus::message_t& message) {
        std::string name, previous, current;
        try
        {
            message.read(name, previous, current);
        }
        catch (const sdbusplus::exception_t& error)
        {
            lg2::warning("Ignoring malformed FRU provider signal: {ERROR}",
                         "ERROR", error.what());
            return;
        }
        if (previous == current)
        {
            return;
        }
        ++fruProviderEpoch;
        // Provider loss need not emit InterfacesRemoved. Do not reuse its
        // directory, raw bytes, pending writes or in-flight refresh reply.
        fruDiscovery.invalidate();
        if (writeTimer && writeTimer->isRunning())
        {
            writeTimer->stop();
            lg2::error("FRU provider changed with an uncommitted write");
        }
        writeBus = invalidBus;
        writeAddr = invalidAddr;
        lastDevId = 0xFF;
        cacheBus = invalidBus;
        cacheAddr = invalidAddr;
        fruCache.clear();
        frus.clear();
        deviceHashes.clear();
        fruIdsExhausted = false;
        // The builder owns the retry budget; the refresh helper only rejects
        // stale replies.
        invalidateSdrRepository();
    });

#ifdef USING_ENTITY_MANAGER_DECORATORS
    for (bool added : {true, false})
    {
        fruMatches.emplace_back(
            *bus,
            std::string(
                "type='signal',interface='org.freedesktop.DBus.ObjectManager',member='") +
                (added ? "InterfacesAdded" : "InterfacesRemoved") +
                "',arg0path='/xyz/openbmc_project/inventory/'",
            [added](sdbusplus::message_t& message) {
            std::string path;
            try
            {
                const bool relevant = hasI2cDecorator(message, path, added);
                sd_bus_message_rewind(message.get(), true);
                if (!relevant)
                {
                    return;
                }
            }
            catch (const sdbusplus::exception_t&)
            {
                sd_bus_message_rewind(message.get(), true);
                return;
            }
            if (added)
            {
                fruNames.changed(path);
            }
            else
            {
                fruNames.removed(path);
                notifyFruNamesChanged();
            }
            scheduleFruNames(std::chrono::milliseconds(50));
        });
    }
    fruMatches.emplace_back(
        *bus,
        "type='signal',interface='org.freedesktop.DBus.Properties',member='PropertiesChanged',arg0='xyz.openbmc_project.Inventory.Decorator.I2CDevice',path_namespace='/xyz/openbmc_project/inventory'",
        [](sdbusplus::message_t& message) {
        fruNames.changed(message.get_path());
        scheduleFruNames(std::chrono::milliseconds(50));
    });
    fruMatches.emplace_back(
        *bus,
        "type='signal',sender='org.freedesktop.DBus',interface='org.freedesktop.DBus',member='NameOwnerChanged'",
        [](sdbusplus::message_t& message) {
        std::string name, previous, current;
        try
        {
            message.read(name, previous, current);
        }
        catch (const sdbusplus::exception_t&)
        {
            sd_bus_message_rewind(message.get(), true);
            return;
        }
        sd_bus_message_rewind(message.get(), true);
        if (previous == current)
        {
            return;
        }
        const bool changed = fruNames.providerChanged(name);
        if (changed)
        {
            notifyFruNamesChanged();
        }
        if (changed || name == "xyz.openbmc_project.ObjectMapper")
        {
            scheduleFruNames(std::chrono::milliseconds(50));
        }
    });
    scheduleFruNames(std::chrono::milliseconds(0));
#endif

    // call once to populate
    boost::asio::spawn(*getIoContext(), [](boost::asio::yield_context yield) {
        replaceCacheFru(getSdBus(), yield);
    }, boost::asio::detached);
}

/** @brief implements the read FRU data command
 *  @param fruDeviceId        - FRU Device ID
 *  @param fruInventoryOffset - FRU Inventory Offset to write
 *  @param countToRead        - Count to read
 *
 *  @returns ipmi completion code plus response data
 *   - countWritten  - Count written
 */
ipmi::RspType<uint8_t,             // Count
              std::vector<uint8_t> // Requested data
              >
    ipmiStorageReadFruData(ipmi::Context::ptr ctx, uint8_t fruDeviceId,
                           uint16_t fruInventoryOffset, uint8_t countToRead)
{
    if (fruDeviceId == 0xFF)
    {
        return ipmi::responseInvalidFieldRequest();
    }

    auto [status, fru] = getFru(ctx, fruDeviceId);
    if (status != ipmi::ccSuccess)
    {
        return ipmi::response(status);
    }

    size_t fromFruByteLen = 0;
    if (countToRead + fruInventoryOffset < fru.size())
    {
        fromFruByteLen = countToRead;
    }
    else if (fru.size() > fruInventoryOffset)
    {
        fromFruByteLen = fru.size() - fruInventoryOffset;
    }
    else
    {
        return ipmi::responseReqDataLenExceeded();
    }

    std::vector<uint8_t> requestedData;

    requestedData.insert(
        requestedData.begin(), fru.begin() + fruInventoryOffset,
        fru.begin() + fruInventoryOffset + fromFruByteLen);

    return ipmi::responseSuccess(
        static_cast<uint8_t>(requestedData.size()), requestedData);
}

/** @brief implements the write FRU data command
 *  @param fruDeviceId        - FRU Device ID
 *  @param fruInventoryOffset - FRU Inventory Offset to write
 *  @param dataToWrite        - Data to write
 *
 *  @returns ipmi completion code plus response data
 *   - countWritten  - Count written
 */
ipmi::RspType<uint8_t> ipmiStorageWriteFruData(
    ipmi::Context::ptr ctx, uint8_t fruDeviceId, uint16_t fruInventoryOffset,
    std::vector<uint8_t>& dataToWrite)
{
    if (fruDeviceId == 0xFF)
    {
        return ipmi::responseInvalidFieldRequest();
    }

    size_t writeLen = dataToWrite.size();

    auto [status, fru] = getFru(ctx, fruDeviceId, /*forWrite=*/true);
    if (status != ipmi::ccSuccess)
    {
        return ipmi::response(status);
    }
    size_t lastWriteAddr = fruInventoryOffset + writeLen;
    if (fru.size() < lastWriteAddr)
    {
        fru.resize(fruInventoryOffset + writeLen);
    }

    std::copy(dataToWrite.begin(), dataToWrite.begin() + writeLen,
              fru.begin() + fruInventoryOffset);

    bool atEnd = false;

    if (fru.size() >= sizeof(FRUHeader))
    {
        FRUHeader* header = reinterpret_cast<FRUHeader*>(fru.data());

        size_t areaLength = 0;
        size_t lastRecordStart = std::max(
            {header->internalOffset, header->chassisOffset, header->boardOffset,
             header->productOffset, header->multiRecordOffset});
        lastRecordStart *= 8; // header starts in are multiples of 8 bytes

        if (header->multiRecordOffset)
        {
            // This FRU has a MultiRecord Area
            uint8_t endOfList = 0;
            // Walk the MultiRecord headers until the last record
            while (!endOfList)
            {
                // The MSB in the second byte of the MultiRecord header signals
                // "End of list"
                endOfList = fru[lastRecordStart + 1] & 0x80;
                // Third byte in the MultiRecord header is the length
                areaLength = fru[lastRecordStart + 2];
                // This length is in bytes (not 8 bytes like other headers)
                areaLength += 5; // The length omits the 5 byte header
                if (!endOfList)
                {
                    // Next MultiRecord header
                    lastRecordStart += areaLength;
                }
            }
        }
        else
        {
            // This FRU does not have a MultiRecord Area
            // Get the length of the area in multiples of 8 bytes
            if (lastWriteAddr > (lastRecordStart + 1))
            {
                // second byte in record area is the length
                areaLength = fru[lastRecordStart + 1];
                areaLength *= 8; // it is in multiples of 8 bytes
            }
        }
        if (lastWriteAddr >= (areaLength + lastRecordStart))
        {
            atEnd = true;
        }
    }
    uint8_t countWritten = 0;

    writeBus = cacheBus;
    writeAddr = cacheAddr;
    if (atEnd)
    {
        // cancel timer, we're at the end so might as well send it
        writeTimer->stop();
        if (!writeFru(fru))
        {
            return ipmi::responseInvalidFieldRequest();
        }
        countWritten = std::min(fru.size(), static_cast<size_t>(0xFF));
    }
    else
    {
        fruCache = fru; // Write-back
        // start a timer, if no further data is sent  to check to see if it is
        // valid
        writeTimer->start(std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::seconds(writeTimeoutSeconds)));
        countWritten = 0;
    }

    return ipmi::responseSuccess(countWritten);
}

/** @brief implements the get FRU inventory area info command
 *  @param fruDeviceId  - FRU Device ID
 *
 *  @returns IPMI completion code plus response data
 *   - inventorySize - Number of possible allocation units
 *   - accessType    - Allocation unit size in bytes.
 */
ipmi::RspType<uint16_t, // inventorySize
              uint8_t>  // accessType
    ipmiStorageGetFruInvAreaInfo(ipmi::Context::ptr ctx, uint8_t fruDeviceId)
{
    if (fruDeviceId == 0xFF)
    {
        return ipmi::responseInvalidFieldRequest();
    }

    auto [ret, fru] = getFru(ctx, fruDeviceId);
    if (ret != ipmi::ccSuccess)
    {
        return ipmi::response(ret);
    }

    constexpr uint8_t accessType =
        static_cast<uint8_t>(GetFRUAreaAccessType::byte);

    return ipmi::responseSuccess(fru.size(), accessType);
}

std::vector<uint8_t> getFruSdrIds(ipmi::Context::ptr ctx)
{
    if (!ensureFruDiscovery(ctx))
    {
#if !defined(SDR_REQUIRE_FRU) || SDR_REQUIRE_FRU
        throw sensor::SdrBuildError("FRU directory is not ready");
#else
        return {};
#endif
    }
    if (fruIdsExhausted)
    {
        throw sensor::SdrBuildError(
            "FRU ID pool exhausted; directory retained");
    }
    std::vector<uint8_t> result;
    for (const auto& [id, location] : deviceHashes)
    {
        result.push_back(id);
    }
    return result;
}

ipmi::Cc getFruSdrById(ipmi::Context::ptr ctx, uint8_t id,
                       get_sdr::SensorDataFruRecord& resp)
{
    if (!ensureFruDiscovery(ctx))
    {
        return ipmi::ccBusy;
    }
    if (fruIdsExhausted)
    {
        return ipmi::ccResponseError;
    }
    auto device = deviceHashes.find(id);
    if (device == deviceHashes.end())
    {
        return ipmi::ccSensorInvalid;
    }
    return getFruSdrs(ctx, device - deviceHashes.begin(), resp);
}

ipmi_ret_t getFruSdrCount(ipmi::Context::ptr ctx, size_t& count)
{
    if (!ensureFruDiscovery(ctx))
    {
        count = 0;
#if !defined(SDR_REQUIRE_FRU) || SDR_REQUIRE_FRU
        return ipmi::ccBusy;
#else
        return ipmi::ccSuccess;
#endif
    }
    if (fruIdsExhausted)
    {
        count = 0;
        return ipmi::ccResponseError;
    }
    count = deviceHashes.size();
    return IPMI_CC_OK;
}

ipmi_ret_t getFruSdrs(ipmi::Context::ptr ctx, size_t index,
                      get_sdr::SensorDataFruRecord& resp)
{
    if (!ensureFruDiscovery(ctx))
    {
        return ipmi::ccBusy;
    }
    if (fruIdsExhausted)
    {
        return ipmi::ccResponseError;
    }
    if (deviceHashes.size() <= index)
    {
        return IPMI_CC_INVALID_FIELD_REQUEST;
    }
    auto device = deviceHashes.begin() + index;
    const auto deviceId = device->first;
    const auto [bus, address] = device->second;
    std::string propertyName;

    boost::container::flat_map<std::string, Value>* fruData = nullptr;
    auto fru = std::find_if(frus.begin(), frus.end(),
                            [bus, address, &fruData](ManagedEntry& entry) {
        auto findFruDevice = entry.second.find("xyz.openbmc_project.FruDevice");
        if (findFruDevice == entry.second.end())
        {
            return false;
        }
        fruData = &(findFruDevice->second);
        auto findBus = findFruDevice->second.find("BUS");
        auto findAddress = findFruDevice->second.find("ADDRESS");
        if (findBus == findFruDevice->second.end() ||
            findAddress == findFruDevice->second.end())
        {
            return false;
        }
        if (std::get<uint32_t>(findBus->second) != bus)
        {
            return false;
        }
        if (std::get<uint32_t>(findAddress->second) != address)
        {
            return false;
        }
        return true;
    });
    if (fru == frus.end())
    {
        return IPMI_CC_RESPONSE_ERROR;
    }

    std::vector<std::string> nameProperties = {
        "PRODUCT_PRODUCT_NAME",  "BOARD_PRODUCT_NAME",   "PRODUCT_PART_NUMBER",
        "BOARD_PART_NUMBER",     "PRODUCT_MANUFACTURER", "BOARD_MANUFACTURER",
        "PRODUCT_SERIAL_NUMBER", "BOARD_SERIAL_NUMBER"};
    // Iterate through the list of property names

    for (const std::string& prop : nameProperties)
    {
        auto findProp = fruData->find(prop);
        if (findProp != fruData->end())
        {
            propertyName = std::get<std::string>(findProp->second);
            break;
        }
    }

    std::string name;

#ifdef USING_ENTITY_MANAGER_DECORATORS

    std::optional<PropertyMap> entityData;

    using SubTreeType =
        std::map<std::string, std::map<std::string, std::vector<std::string>>>;
    boost::system::error_code ec;

    const std::vector<std::string> interfaces = {
        "xyz.openbmc_project.Inventory.Decorator.I2CDevice"};

    auto subtree = ctx->bus->yield_method_call<SubTreeType>(
        ctx->yield, ec, "xyz.openbmc_project.ObjectMapper",
        "/xyz/openbmc_project/object_mapper",
        "xyz.openbmc_project.ObjectMapper", "GetSubTree", inventoryRootPath, 0,
        interfaces);

    if (ec)
    {
        lg2::error("GetMangagedObjects for ipmiStorageGetFruInvAreaInfo "
                   "failed: {ERROR}",
                   "ERROR", ec.message());

        return ipmi::ccResponseError;
    }

    auto entity = std::find_if(
        subtree.begin(), subtree.end(),
        [ctx, bus, address, &entityData, &name](const auto& entry) {
        const auto& path = entry.first;
        const auto& services = entry.second;

        // Get the properties for this object
        for (const auto& [service, interfaces] : services)
        {
            try
            {
                boost::system::error_code ec;
                auto properties = ctx->bus->yield_method_call<PropertyMap>(
                    ctx->yield, ec, service, path,
                    "org.freedesktop.DBus.Properties", "GetAll",
                    "xyz.openbmc_project.Inventory.Decorator.I2CDevice");

                if (ec)
                {
                    continue;
                }
                auto findBus = properties.find("Bus");
                auto findAddress = properties.find("Address");

                if (findBus == properties.end() ||
                    findAddress == properties.end())
                {
                    continue;
                }

                if ((std::get<uint64_t>(findBus->second) != bus) ||
                    (std::get<uint64_t>(findAddress->second) != address))
                {
                    continue;
                }

                auto fruName = properties.find("Name");
                if (fruName != properties.end())
                {
                    name = std::get<std::string>(fruName->second);
                }

                // Get IPMI properties if available
                auto ipmiProps = ctx->bus->yield_method_call<PropertyMap>(
                    ctx->yield, ec, service, path,
                    "org.freedesktop.DBus.Properties", "GetAll",
                    "xyz.openbmc_project.Inventory.Decorator.Ipmi");

                if (!ec)
                {
                    entityData = std::move(ipmiProps);
                }
                if constexpr (DEBUG)
                {
                    phosphor::logging::log<phosphor::logging::level::INFO>(
                        ("FRU Device Info - BUS=0x" + std::to_string(bus) +
                         " ADDR=0x" + std::to_string(address) +
                         " NAME=" + name + " ENTITY_DATA=" +
                         (entityData ? "Present" : "Not Present"))
                            .c_str());
                }

                return true;
            }
            catch (const std::exception& e)
            {
                continue;
            }
        }
        return false;
    });

    if (entity == subtree.end())
    {
        if constexpr (DEBUG)
        {
            std::fprintf(stderr, "Ipmi or FruDevice Decorator interface "
                                 "not found for Fru\n");
        }
    }

#endif
    if (name.empty())
    {
        if (propertyName.empty())
        {
            name = "UNKNOWN";
        }
        else
        {
            name = propertyName;
        }
    }
    if (name.size() > maxFruSdrNameSize)
    {
        name = name.substr(0, maxFruSdrNameSize);
    }
    size_t sizeDiff = maxFruSdrNameSize - name.size();

    resp.header.record_id_lsb = 0x0; // calling code is to implement these
    resp.header.record_id_msb = 0x0;
    resp.header.sdr_version = ipmiSdrVersion;
    resp.header.record_type = get_sdr::SENSOR_DATA_FRU_RECORD;
    resp.header.record_length = sizeof(resp.body) + sizeof(resp.key) - sizeDiff;
    resp.key.deviceAddress = 0x20;
    resp.key.fruID = deviceId;
    resp.key.accessLun = 0x80; // logical / physical fru device
    resp.key.channelNumber = 0x0;
    resp.body.reserved = 0x0;
    resp.body.deviceType = 0x10;
    resp.body.deviceTypeModifier = 0x0;

    uint8_t entityID = 0;
    uint8_t entityInstance = 0x1;

#ifdef USING_ENTITY_MANAGER_DECORATORS
    if (entityData)
    {
        auto entityIdProperty = entityData->find("EntityId");
        auto entityInstanceProperty = entityData->find("EntityInstance");

        if (entityIdProperty != entityData->end())
        {
            entityID = static_cast<uint8_t>(
                std::get<uint64_t>(entityIdProperty->second));
        }
        if (entityInstanceProperty != entityData->end())
        {
            entityInstance = static_cast<uint8_t>(
                std::get<uint64_t>(entityInstanceProperty->second));
        }
    }
#endif

    resp.body.entityID = entityID;
    resp.body.entityInstance = entityInstance;

    resp.body.oem = 0x0;
    resp.body.deviceIDLen = ipmi::storage::typeASCIILatin8 | name.size();
    name.copy(resp.body.deviceID, name.size());

    return IPMI_CC_OK;
}

std::vector<uint8_t> getType8SDRs(
    ipmi::sensor::EntityInfoMap::const_iterator& entity, uint16_t recordId)
{
    std::vector<uint8_t> resp;
    get_sdr::SensorDataEntityRecord data{};

    /* Header */
    get_sdr::header::set_record_id(recordId, &(data.header));
    // Based on IPMI Spec v2.0 rev 1.1
    data.header.sdr_version = SDR_VERSION;
    data.header.record_type = 0x08;
    data.header.record_length = sizeof(data.key) + sizeof(data.body);

    /* Key */
    data.key.containerEntityId = entity->second.containerEntityId;
    data.key.containerEntityInstance = entity->second.containerEntityInstance;
    get_sdr::key::set_flags(
        entity->second.isList, entity->second.isLinked, &(data.key));
    data.key.entityId1 = entity->second.containedEntities[0].first;
    data.key.entityInstance1 = entity->second.containedEntities[0].second;

    /* Body */
    data.body.entityId2 = entity->second.containedEntities[1].first;
    data.body.entityInstance2 = entity->second.containedEntities[1].second;
    data.body.entityId3 = entity->second.containedEntities[2].first;
    data.body.entityInstance3 = entity->second.containedEntities[2].second;
    data.body.entityId4 = entity->second.containedEntities[3].first;
    data.body.entityInstance4 = entity->second.containedEntities[3].second;

    const auto* bytes = reinterpret_cast<const uint8_t*>(&data);
    resp.insert(resp.end(), bytes, bytes + 5 + bytes[4]);

    return resp;
}

std::vector<uint8_t> getType12SDRs(uint16_t index, uint16_t recordId)
{
    std::vector<uint8_t> resp;
    if (index == 0)
    {
        std::string bmcName = "Basbrd Mgmt Ctlr";
        Type12Record bmc(recordId, 0x20, 0, 0, 0xbf, 0x2e, 1, 0, bmcName);
        uint8_t* bmcPtr = reinterpret_cast<uint8_t*>(&bmc);
        resp.insert(resp.end(), bmcPtr, bmcPtr + 5 + bmcPtr[4]);
    }
    else if (index == 1)
    {
        std::string meName = "Mgmt Engine";
        Type12Record me(recordId, 0x2c, 6, 0x24, 0x21, 0x2e, 2, 0, meName);
        uint8_t* mePtr = reinterpret_cast<uint8_t*>(&me);
        resp.insert(resp.end(), mePtr, mePtr + 5 + mePtr[4]);
    }
    else
    {
        throw std::runtime_error(
            "getType12SDRs:: Illegal index " + std::to_string(index));
    }

    return resp;
}

void registerStorageFRUFunctions()
{
    createTimers();
    startMatch();

    // <Get FRU Inventory Area Info>
    ipmi::registerHandler(ipmi::prioOpenBmcBase, ipmi::netFnStorage,
                          ipmi::storage::cmdGetFruInventoryAreaInfo,
                          ipmi::Privilege::User, ipmiStorageGetFruInvAreaInfo);
    // <READ FRU Data>
    ipmi::registerHandler(ipmi::prioOpenBmcBase, ipmi::netFnStorage,
                          ipmi::storage::cmdReadFruData, ipmi::Privilege::User,
                          ipmiStorageReadFruData);

    // <WRITE FRU Data>
    ipmi::registerHandler(ipmi::prioOpenBmcBase, ipmi::netFnStorage,
                          ipmi::storage::cmdWriteFruData,
                          ipmi::Privilege::Operator, ipmiStorageWriteFruData);
}
} // namespace storage
} // namespace ipmi
