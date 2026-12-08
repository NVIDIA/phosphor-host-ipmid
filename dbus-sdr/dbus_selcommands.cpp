#include "config.h"

#include "commonselutility.hpp"
#include "dbus-sdr/sdrutils.hpp"
#include "dbus-sdr/sel_sensor_identity.hpp"
#include "dbus-sdr/storagecommands.hpp"
#include "xyz/openbmc_project/Logging/Entry/server.hpp"

#include <ipmid/api.hpp>
#include <ipmid/utils.hpp>
#include <phosphor-logging/elog-errors.hpp>
#include <xyz/openbmc_project/Common/error.hpp>
#include <xyz/openbmc_project/Logging/SEL/error.hpp>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
constexpr auto DEFALUT_SENSOR_NUMBER = 0xff;
constexpr auto MAX_ALLOWED_SEL_ENTRIES = 4000;
// The SELs are limited by IPMITOOL to 64KB. Each SEL entry
// is 16 bytes, meaning a maximum of 4000 SELs is allowed.
static_assert(MAX_SEL_ENTRIES <= MAX_ALLOWED_SEL_ENTRIES,
              "MAX_SEL_ENTRIES must be less than or equal to 4000");
// Read the SEL persistence path from the bb append file. If it is not
// initialized, the SEL init function will not check the number of the SEL
// persistence files.
const char* selPersistPath = SEL_PERSISTENCE_PATH;
constexpr auto selEraseTimestamp = "/var/lib/ipmi/sel_erase_time";
constexpr auto selAddTimestamp = "/var/lib/ipmi/sel_add_time";
static constexpr auto logObjPath = "/xyz/openbmc_project/logging";
static constexpr auto logInterface = "xyz.openbmc_project.Logging.Create";
static constexpr auto capacityInterface =
    "xyz.openbmc_project.Logging.Capacity";
constexpr auto dbusProperty = "org.freedesktop.DBus.Properties";
using ErrLvl = sdbusplus::xyz::openbmc_project::Logging::server::Entry::Level;
using InternalFailure =
    sdbusplus::xyz::openbmc_project::Common::Error::InternalFailure;

namespace
{
constexpr auto logWatchPath = "/xyz/openbmc_project/logging";
constexpr auto logEntryIntf = "xyz.openbmc_project.Logging.Entry";

} // namespace

void registerStorageFunctions() __attribute__((constructor));

using InternalFailure =
    sdbusplus::xyz::openbmc_project::Common::Error::InternalFailure;
using namespace phosphor::logging;

// SEL record number
using SELRecordID = uint16_t;
// Phosphor-logging path name ID
/// For example this xyz/openbmc_project/logging/entry/60267 will be stored as
/// 60267
using LogID = uint32_t;
struct SELEntry
{
    LogID loggingId;
    ipmi::sel::SELEventRecordFormat record;
    std::string sensorPath;
};
using SELCacheMap = std::map<SELRecordID, SELEntry>;
// This is used to store the SEL record ID and the corresponding
// phosphor-logging path ID
// This map is used to improve the performance of the delete SEL
using SELLoggingIdMap = std::map<LogID, SELRecordID>;

SELCacheMap selCacheMap __attribute__((init_priority(101)));
SELLoggingIdMap selLoggingIdMap __attribute__((init_priority(101)));
bool selCacheMapInitialized = false;
// This tracks the number of restored logging entries identified as SELs. An
// entry might still fail conversion and not be added to the cache, but it must
// count toward restoration completion so it does not trigger endless retries.
static uint16_t selRestoredEntryCount = 0;
std::unique_ptr<sdbusplus::bus::match::match> selAddedMatch
    __attribute__((init_priority(101)));
std::unique_ptr<sdbusplus::bus::match::match> selRemovedMatch
    __attribute__((init_priority(101)));
std::unique_ptr<sdbusplus::bus::match::match> selUpdatedMatch
    __attribute__((init_priority(101)));

inline uint32_t getLoggingId(const std::string& p)
{
    namespace fs = std::filesystem;
    fs::path entryPath(p);
    return std::stoul(entryPath.filename().string());
}

namespace ipmi
{

namespace sel
{

namespace internal
{

static GetSELEntryResponse createSELEntryFromMaps(
    const std::string& objPath, const entryDataMap& entryData,
    std::chrono::milliseconds chronoTimeStamp, uint16_t dbusRecordId,
    std::string& sensorPath)
{
    ipmi::sel::GetSELEntryResponse record{};
    uint32_t loggingId;
    uint16_t selRecordId;
    record.event.eventRecord.recordID = dbusRecordId;
    additionalDataMap m;
    auto iterData = entryData.find(propAdditionalData);
    if (iterData == entryData.end())
    {
        log<level::ERR>("SEL AdditionalData  Not available");
        elog<InternalFailure>();
    }

    const auto& addData = std::get<AdditionalData>(iterData->second);
    m = parseAdditionalData(addData);
    auto recordType = static_cast<uint8_t>(convert(m[strRecordType]));
    auto iter = m.find("namespace");
    if (iter == m.end() || iter->second != "SEL")
    {
        return ipmi::sel::GetSELEntryResponse{};
    }
    selRestoredEntryCount++;
    if (recordType != systemEventRecord)
    {
        log<level::ERR>("Record type is not system event record");
        elog<InternalFailure>();
    }
    // Default values when there is no matched sensor
    record.event.eventRecord.sensorType = 0;
    record.event.eventRecord.sensorNum = DEFALUT_SENSOR_NUMBER;
    record.event.eventRecord.eventType = 0;
    iter = m.find(strSensorPath);
    if (iter != m.end())
    {
        sensorPath = iter->second;
    }
    else
    {
        log<level::ERR>("Event not from matched sensor, Hence logging it with "
                        "default values");
    }
    iter = m.find(strSensorNumber);
    if (iter != m.end())
    {
        // Get the sensor number from the SEL dbus object
        record.event.eventRecord.sensorNum =
            static_cast<uint8_t>(convert(iter->second));
    }

    loggingId = getLoggingId(objPath);
    // Try to find the SEL_RECORD_ID field in the additional data of logging
    // entry.
    iter = m.find("SEL_RECORD_ID");
    if (iter != m.end())
    {
        try
        {
            // If SEL_RECORD_ID is present, get the logging entry ID from the
            // object path.
            selRecordId = static_cast<uint16_t>(convert(iter->second));
        }
        catch (const std::exception& e)
        {
            // If no SEL_RECORD_ID is found or conversion fails, throw an error.
            // This entry will not be presented in the SEL list.
            log<level::ERR>("Failed to convert SEL_RECORD_ID",
                            entry("ERROR=%s", e.what()));
            elog<InternalFailure>();
        }
    }
    else
    {
        log<level::INFO>("No SEL Record ID found in AdditionalData");
        selRecordId = convertSelIdToU16(loggingId);
    }
    record.event.eventRecord.recordID = selRecordId;
    selLoggingIdMap.insert_or_assign(loggingId, selRecordId);

    if (!sensorPath.empty())
    {
        record.event.eventRecord.eventType =
            getSensorEventTypeFromPath(sensorPath);
        record.event.eventRecord.sensorType = getSensorTypeFromPath(sensorPath);
    }

    record.event.eventRecord.eventMsgRevision = eventMsgRevision;
    record.event.eventRecord.generatorID = 0;

    iter = m.find(strGenerateId);
    if (iter != m.end())
    {
        record.event.eventRecord.generatorID =
            static_cast<uint16_t>(convert(iter->second));
    }

    iter = m.find(strEventDir);
    if (iter != m.end())
    {
        auto eventDir = static_cast<uint8_t>(convert(iter->second));
        uint8_t assert = eventDir ? assertEvent : deassertEvent;
        record.event.eventRecord.eventType |= assert;
    }

    record.event.eventRecord.recordType = recordType;
    record.event.eventRecord.timeStamp = static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::seconds>(chronoTimeStamp)
            .count());

    auto sensorData = std::vector<unsigned char>(0);
    iter = m.find(strSensorData);
    if (iter != m.end())
        sensorData = convertVec(iter->second);

    // The remaining 3 bytes are the sensor data
    memcpy(&record.event.eventRecord.eventData1, sensorData.data(),
           std::min(sensorData.size(), static_cast<size_t>(selDataSize)));

    return record;
}

GetSELEntryResponse createSELEntry(const std::string& objPath,
                                   std::string& sensorPath)
{
    entryDataMap entryData;
    uint16_t recordId;
    std::chrono::milliseconds chronoTimeStamp =
        getEntryData(objPath, entryData, recordId);
    return createSELEntryFromMaps(
        objPath, entryData, chronoTimeStamp, recordId, sensorPath);
}

GetSELEntryResponse createSELEntry(const std::string& objPath,
                                   const entryDataMap& entryData,
                                   std::string& sensorPath)
{
    uint16_t recordId;
    std::chrono::milliseconds chronoTimeStamp =
        getEntryData(entryData, recordId);
    return createSELEntryFromMaps(
        objPath, entryData, chronoTimeStamp, recordId, sensorPath);
}

} // namespace internal
} // namespace sel
} // namespace ipmi

std::optional<std::pair<uint16_t, SELEntry>> parseLoggingEntry(
    const std::string& p,
    const ipmi::sel::internal::entryDataMap* entryData = nullptr)
{
    try
    {
        auto id = getLoggingId(p);
        ipmi::sel::GetSELEntryResponse record{};
        std::string sensorPath;
        if (entryData)
            record =
                ipmi::sel::internal::createSELEntry(p, *entryData, sensorPath);
        else
            record = ipmi::sel::internal::createSELEntry(p, sensorPath);

        if (record.event.eventRecord.recordID == 0)
        {
            log<level::DEBUG>("Empty SEL record, can be due to none SEL type");
            return std::nullopt;
        }
        uint16_t selRecordID = record.event.eventRecord.recordID;
        return std::make_pair(selRecordID, SELEntry{id, std::move(record.event),
                                                    std::move(sensorPath)});
    }
    catch (const std::exception& e)
    {
        log<level::INFO>("Failed to convert to SEL",
                         entry("PATH=%s", p.c_str()),
                         entry("ERROR=%s", e.what()));
    }
    return std::nullopt;
}

static ipmi::sel::SensorIdentity getSelSensorIdentity(const SELEntry& selEntry)
{
    const auto& record = selEntry.record.eventRecord;
    if (selEntry.sensorPath.empty())
    {
        return {record.generatorID, record.sensorNum};
    }
    try
    {
        // Resolve saved paths even when the logger had no sensor mapping.
        // Keep the sensor number and its LUN together in the response.
        return ipmi::sel::remapSensorIdentity(
            record.generatorID, getSensorNumberFromPath(selEntry.sensorPath));
    }
    catch (const std::exception&)
    {
        return {record.generatorID, DEFALUT_SENSOR_NUMBER};
    }
}

std::string getLoggingObjPath(uint32_t id)
{
    return std::string(ipmi::sel::logBasePath) + "/" + std::to_string(id);
}

void saveTimeStamp(const std::string& timestamp)
{
    std::filesystem::path path(timestamp);
    std::ofstream timeFile(path);
    if (!timeFile.good())
    {
        std::cerr << "Failed to open sel time file:" << timestamp;
    }

    timeFile.close();
}

void selAddedCallback(sdbusplus::message::message& m)
{
    sdbusplus::message::object_path objPath;
    try
    {
        m.read(objPath);
    }
    catch (const sdbusplus::exception::exception& e)
    {
        log<level::ERR>("Failed to read object path");
        return;
    }
    std::string p = objPath;
    auto entry = parseLoggingEntry(p);
    if (entry)
    {
        selCacheMap.insert_or_assign(entry->first, std::move(entry->second));
        saveTimeStamp(selAddTimestamp);
    }
}

void selRemovedCallback(sdbusplus::message::message& m)
{
    sdbusplus::message::object_path objPath;
    try
    {
        m.read(objPath);
    }
    catch (const sdbusplus::exception::exception& e)
    {
        log<level::ERR>("Failed to read object path");
    }
    try
    {
        uint16_t selRecordId = 0;
        std::string p = objPath;
        uint32_t loggingId = getLoggingId(p);
        // Looks up the SEL record ID associated with a given phosphor-logging
        // entry ID (loggingId) using the selLoggingIdMap. If the loggingId
        // is found in the map, remove the corresponding entries from the map.
        auto it = selLoggingIdMap.find(loggingId);
        if (it != selLoggingIdMap.end())
        {
            selRecordId = it->second;
            auto iter = selCacheMap.find(selRecordId);
            if (iter != selCacheMap.end())
            {
                uint32_t cachedLoggingId = iter->second.loggingId;
                if (cachedLoggingId != loggingId)
                {
                    log<level::INFO>(
                        "Ignore removing SEL entry in cache as logging ID does not match",
                        entry("LOGGING_ID=%u", loggingId),
                        entry("SEL_RECORD_ID=%u", selRecordId));
                    return;
                }
            }
        }
        selCacheMap.erase(selRecordId);
        selLoggingIdMap.erase(loggingId);
        saveTimeStamp(selEraseTimestamp);
    }
    catch (const std::invalid_argument& e)
    {
        log<level::ERR>("Invalid logging entry ID");
    }
}

void selUpdatedCallback(sdbusplus::message::message& m)
{
    std::string p = m.get_path();
    auto entry = parseLoggingEntry(p);
    if (entry)
    {
        selCacheMap.insert_or_assign(entry->first, std::move(entry->second));
    }
}

void registerSelCallbackHandler()
{
    using namespace sdbusplus::bus::match::rules;
    sdbusplus::bus::bus bus{ipmid_get_sd_bus_connection()};
    if (!selAddedMatch)
    {
        selAddedMatch = std::make_unique<sdbusplus::bus::match::match>(
            bus, interfacesAdded(logWatchPath),
            std::bind(selAddedCallback, std::placeholders::_1));
    }
    if (!selRemovedMatch)
    {
        selRemovedMatch = std::make_unique<sdbusplus::bus::match::match>(
            bus, interfacesRemoved(logWatchPath),
            std::bind(selRemovedCallback, std::placeholders::_1));
    }
    if (!selUpdatedMatch)
    {
        selUpdatedMatch = std::make_unique<sdbusplus::bus::match::match>(
            bus,
            type::signal() + member("PropertiesChanged"s) +
                interface("org.freedesktop.DBus.Properties"s) +
                argN(0, logEntryIntf),
            std::bind(selUpdatedCallback, std::placeholders::_1));
    }
}

// The function tries to get the SELs from memory.
// It returns "true" and makes selCacheMapInitialized true
// Only if the SEL entry count matches the SEL file count .
bool initSELCache()
{
    registerSelCallbackHandler();
    selRestoredEntryCount = 0;

    std::map<std::string, ipmi::sel::internal::entryDataMap> bulkData;
    const bool bulkOk = ipmi::sel::internal::readLoggingEntryDataBulk(bulkData);

    if (bulkOk)
    {
        log<level::INFO>("initSELCache: using GetManagedObjects bulk read",
                         entry("COUNT=%zu", bulkData.size()));

        for (const auto& [p, data] : bulkData)
        {
            auto entry = parseLoggingEntry(p, &data);
            if (entry)
            {
                selCacheMap.insert_or_assign(
                    entry->first, std::move(entry->second));
            }
        }
    }
    else
    {
        log<level::INFO>(
            "initSELCache: bulk read failed, falling back to per-entry GetAll");
        ipmi::sel::ObjectPaths paths;
        try
        {
            ipmi::sel::readLoggingObjectPaths(paths);
        }
        catch (const sdbusplus::exception::exception& e)
        {
            log<level::ERR>("Failed to get logging object paths");
            return false;
        }
        log<level::DEBUG>("initSELCache: loading logging object paths",
                          entry("COUNT=%zu", paths.size()));
        for (const auto& p : paths)
        {
            auto entry = parseLoggingEntry(p);
            if (entry)
            {
                selCacheMap.insert_or_assign(
                    entry->first, std::move(entry->second));
            }
        }
    }
    // Compare the number of SEL entries  to the number of SEL files .
    if (std::string(selPersistPath) != "NULL")
    {
        if (std::filesystem::exists(std::string(selPersistPath)))
        {
            std::size_t selPersistFileNum = std::distance(
                std::filesystem::directory_iterator{
                    std::string(selPersistPath)},
                std::filesystem::directory_iterator{});
            if (selRestoredEntryCount >= selPersistFileNum)
            {
                selCacheMapInitialized = true;
            }
            else
            {
                log<level::ERR>(
                    "Not all SELs are restored. Please wait few minutes and try again");
            }
            log<level::INFO>("initSELCache: Finished loading SEL cache",
                             entry("SELMAPCOUNT=%zu", selCacheMap.size()),
                             entry("RESTOREDCOUNT=%zu", selRestoredEntryCount),
                             entry("FILECOUNT=%zu", selPersistFileNum));
        }
        return true;
    } // if selPersistPath is not defined work the same as the old version.
    selCacheMapInitialized = true;
    log<level::INFO>("initSELCache: Finished loading SEL cache from D-Bus",
                     entry("SELMAPCOUNT=%zu", selCacheMap.size()),
                     entry("RESTOREDCOUNT=%zu", selRestoredEntryCount));
    return true;
}

/** @brief implements the delete SEL entry command
 * @request
 *   - reservationID; // reservation ID.
 *   - selRecordID;   // SEL record ID.
 *
 *  @returns ipmi completion code plus response data
 *   - Record ID of the deleted record
 */
ipmi::RspType<uint16_t // deleted record ID
              >
    deleteSELEntry(uint16_t reservationID, uint16_t selRecordID)
{
    namespace fs = std::filesystem;

    if (!checkSELReservation(reservationID))
    {
        return ipmi::responseInvalidReservationId();
    }

    // Per the IPMI spec, need to cancel the reservation when a SEL entry is
    // deleted
    cancelSELReservation();

    if (!selCacheMapInitialized)
    {
        // In case the initSELCache() fails, try it again
        if (!initSELCache())
            return ipmi::responseResponseError();
    }
    if (selCacheMap.empty())
    {
        return ipmi::responseSensorInvalid();
    }

    SELCacheMap::const_iterator iter;
    SELEntry selEntry;
    uint16_t delRecordID = 0;

    if (selRecordID == ipmi::sel::firstEntry)
    {
        selEntry = selCacheMap.begin()->second;
    }
    else if (selRecordID == ipmi::sel::lastEntry)
    {
        selEntry = selCacheMap.rbegin()->second;
    }
    else
    {
        iter = selCacheMap.find(selRecordID);
        if (iter == selCacheMap.end())
        {
            return ipmi::responseSensorInvalid();
        }
        selEntry = iter->second;
    }
    delRecordID = selEntry.loggingId;
    sdbusplus::bus::bus bus{ipmid_get_sd_bus_connection()};
    std::string service;
    // Use the already-extracted selEntry instead of iter->second — iter is
    // only assigned in the explicit selRecordID branch above, so deref'ing
    // it for firstEntry/lastEntry would be undefined.
    auto objPath = getLoggingObjPath(selEntry.loggingId);
    try
    {
        service = ipmi::getService(bus, ipmi::sel::logDeleteIntf, objPath);
    }
    catch (const std::runtime_error& e)
    {
        log<level::ERR>(e.what());
        return ipmi::responseUnspecifiedError();
    }

    auto methodCall = bus.new_method_call(
        service.c_str(), objPath.c_str(), ipmi::sel::logDeleteIntf, "Delete");
    auto reply = bus.call(methodCall);
    if (reply.is_method_error())
    {
        return ipmi::responseUnspecifiedError();
    }

    return ipmi::responseSuccess(delRecordID);
}

/** @brief implements the Clear SEL command
 * @request
 *   - reservationID   // Reservation ID.
 *   - clr             // char array { 'C'(0x43h), 'L'(0x4Ch), 'R'(0x52h) }
 *   - eraseOperation; // requested operation.
 *
 *  @returns ipmi completion code plus response data
 *   - erase status
 */

ipmi::RspType<uint8_t // erase status
              >
    clearSEL(uint16_t reservationID, const std::array<char, 3>& clr,
             uint8_t eraseOperation)
{
    static constexpr std::array<char, 3> clrOk = {'C', 'L', 'R'};
    if (clr != clrOk)
    {
        return ipmi::responseInvalidFieldRequest();
    }

    if (!checkSELReservation(reservationID))
    {
        return ipmi::responseInvalidReservationId();
    }

    /*
     * Erasure status cannot be fetched from DBUS, so always return erasure
     * status as `erase completed`.
     */
    if (eraseOperation == ipmi::sel::getEraseStatus)
    {
        return ipmi::responseSuccess(
            static_cast<uint8_t>(ipmi::sel::eraseComplete));
    }
    // Per the IPMI spec, need to cancel any reservation when the SEL is cleared
    cancelSELReservation();

    sdbusplus::bus::bus bus{ipmid_get_sd_bus_connection()};
    auto service = ipmi::getService(bus, ipmi::sel::logIntf, ipmi::sel::logObj);
    auto method = bus.new_method_call(
        service.c_str(), ipmi::sel::logObj, ipmi::sel::logIntf,
        ipmi::sel::logDeleteAllMethod);
    try
    {
        bus.call_noreply(method);
    }
    catch (const sdbusplus::exception::exception& e)
    {
        log<level::ERR>("Error eraseAll ", entry("ERROR=%s", e.what()));
        return ipmi::responseUnspecifiedError();
    }

    return ipmi::responseSuccess(
        static_cast<uint8_t>(ipmi::sel::eraseComplete));
}

template <typename TP>
std::time_t to_time_t(TP tp)
{
    using namespace std::chrono;
    auto sctp = time_point_cast<system_clock::duration>(
        tp - TP::clock::now() + system_clock::now());
    return system_clock::to_time_t(sctp);
}

static uint32_t getFileTimestamp(const std::filesystem::path& file)
{
    std::error_code ec;
    std::filesystem::file_time_type ftime =
        std::filesystem::last_write_time(file, ec);
    if (ec)
    {
        return ::ipmi::sel::invalidTimeStamp;
    }

    // IPMI SEL timestamps are wire-format uint32_t seconds-since-epoch.
    // The truncation is per-spec, not a bug — clamp before the cast so the
    // wire field saturates rather than wrapping after 2038.
    std::time_t tt = to_time_t(ftime);
    if (tt < 0)
    {
        return 0;
    }
    uint64_t ttU = static_cast<uint64_t>(tt);
    if (ttU > std::numeric_limits<uint32_t>::max())
    {
        return std::numeric_limits<uint32_t>::max();
    }
    // coverity[store_truncates_time_t]
    return static_cast<uint32_t>(ttU & 0xFFFFFFFFU);
}

/** @brief implements the get SEL Info command
 *  @returns IPMI completion code plus response data
 *   - selVersion - SEL revision
 *   - entries    - Number of log entries in SEL.
 *   - freeSpace  - Free Space in bytes.
 *   - addTimeStamp - Most recent addition timestamp
 *   - eraseTimeStamp - Most recent erase timestamp
 *   - operationSupport - Reserve & Delete SEL operations supported
 */
ipmi::RspType<uint8_t,  // SEL revision.
              uint16_t, // number of log entries in SEL.
              uint16_t, // free Space in bytes.
              uint32_t, // most recent addition timestamp
              uint32_t, // most recent erase timestamp.
              bool,     // SEL allocation info supported
              bool,     // reserve SEL supported
              bool,     // partial Add SEL Entry supported
              bool,     // delete SEL supported
              uint3_t,  // reserved
              bool      // overflow flag
              >
    ipmiStorageGetSelInfo()
{
    uint16_t entries = 0;
    // Most recent addition timestamp.
    uint32_t addTimeStamp = getFileTimestamp(selAddTimestamp);

    // Most recent delete timestamp
    uint32_t eraseTimeStamp = getFileTimestamp(selEraseTimestamp);

    if (!selCacheMapInitialized)
    {
        // In case the initSELCache() fails, try it again
        if (!initSELCache())
            return ipmi::responseResponseError();
    }
    if (!selCacheMap.empty())
    {
        entries = static_cast<uint16_t>(selCacheMap.size());
    }

    constexpr uint8_t selVersion = ipmi::sel::selVersion;
    constexpr uint16_t maxDefineEntries = MAX_SEL_ENTRIES;
    uint16_t numberOfFreeEntries = maxDefineEntries - entries;
    // numberOfFreeEntries should be unsigned to ensure the freespace value is
    // correct
    if (maxDefineEntries <= entries)
    {
        numberOfFreeEntries = 0;
    }
    uint16_t freeSpace = numberOfFreeEntries * ipmi::sel::selRecordSize;
    constexpr uint3_t reserved{0};

    return ipmi::responseSuccess(
        selVersion, entries, freeSpace, addTimeStamp, eraseTimeStamp,
        ipmi::sel::operationSupport::getSelAllocationInfo,
        ipmi::sel::operationSupport::reserveSel,
        ipmi::sel::operationSupport::partialAddSelEntry,
        ipmi::sel::operationSupport::deleteSel, reserved,
        ipmi::sel::operationSupport::overflow);
}

using systemEventType = std::tuple<
    uint32_t, // Timestamp
    uint16_t, // Generator ID
    uint8_t,  // EvM Rev
    uint8_t,  // Sensor Type
    uint8_t,  // Sensor Number
    uint7_t,  // Event Type
    bool,     // Event Direction
    std::array<uint8_t, dynamic_sensors::ipmi::sel::systemEventSize>>; // Event
                                                                       // Data

ipmi::RspType<uint16_t, // Next Record ID
              uint16_t, // Record ID
              uint8_t,  // Record Type
              std::variant<systemEventType>>
    ipmiGetSELEntry(uint16_t reservationID, uint16_t selRecordID,
                    [[maybe_unused]] uint8_t offset,
                    [[maybe_unused]] uint8_t readLength)
{
    if (reservationID != 0)
    {
        if (!checkSELReservation(reservationID))
        {
            return ipmi::responseInvalidReservationId();
        }
    }

    if (!selCacheMapInitialized)
    {
        // In case the initSELCache() fails, try it again
        if (!initSELCache())
            return ipmi::responseResponseError();
    }

    if (selCacheMap.empty())
    {
        return ipmi::responseSensorInvalid();
    }

    SELCacheMap::const_iterator iter;

    if (selRecordID == ipmi::sel::firstEntry)
    {
        iter = selCacheMap.begin();
    }
    else if (selRecordID == ipmi::sel::lastEntry)
    {
        if (selCacheMap.size() > 1)
        {
            iter = selCacheMap.end();
            --iter;
        }
        else
        {
            // Only one entry exists, return the first
            iter = selCacheMap.begin();
        }
    }
    else
    {
        iter = selCacheMap.find(selRecordID);
        if (iter == selCacheMap.end())
        {
            return ipmi::responseSensorInvalid();
        }
    }

    ipmi::sel::GetSELEntryResponse record{0, iter->second.record};
    const auto identity = getSelSensorIdentity(iter->second);
    record.event.eventRecord.sensorNum = identity.number;
    record.event.eventRecord.generatorID = identity.generator;

    // Identify the next SEL record ID
    ++iter;

    if (iter == selCacheMap.end())
    {
        record.nextRecordID = ipmi::sel::lastEntry;
    }
    else
    {
        record.nextRecordID = iter->first;
    }

    bool eventDir = record.event.eventRecord.eventType >> 7;
    uint7_t eventType = record.event.eventRecord.eventType;
    std::array<uint8_t, 3> eventData{record.event.eventRecord.eventData1,
                                     record.event.eventRecord.eventData2,
                                     record.event.eventRecord.eventData3};

    return ipmi::responseSuccess(
        static_cast<uint16_t>(record.nextRecordID),
        static_cast<uint16_t>(record.event.eventRecord.recordID),
        static_cast<uint8_t>(record.event.eventRecord.recordType),
        systemEventType{
            static_cast<uint32_t>(record.event.eventRecord.timeStamp),
            static_cast<uint16_t>(record.event.eventRecord.generatorID),
            static_cast<uint8_t>(record.event.eventRecord.eventMsgRevision),
            static_cast<uint8_t>(record.event.eventRecord.sensorType),
            static_cast<uint8_t>(record.event.eventRecord.sensorNum), eventType,
            eventDir, eventData});
}

ipmi::RspType<uint16_t // recordID of the Added SEL entry
              >
    ipmiStorageAddSEL(uint16_t recordID, uint8_t recordType,
                      [[maybe_unused]] uint32_t timeStamp, uint16_t generatorID,
                      [[maybe_unused]] uint8_t evmRev,
                      [[maybe_unused]] uint8_t sensorType, uint8_t sensorNumber,
                      uint8_t eventDir,
                      std::array<uint8_t, eventDataSize> eventData)
{
    static constexpr auto systemRecordType = 0x02;
    cancelSELReservation();
    auto selDataStr = ipmi::sel::toHexStr(eventData);
    if (!selCacheMapInitialized)
    {
        // In case the initSELCache() fails, try it again
        if (!initSELCache())
            return ipmi::responseResponseError();
    }
    if (recordType == systemRecordType)
    {
        std::string objpath("");
        try
        {
            objpath = getPathFromSensorNumber(
                getSensorNumberWithLun(generatorID, sensorNumber));
        }
        catch (...)
        {
            log<level::ERR>("Failed to get sensor object path");
        }

        bool assert = (eventDir & 0x80) ? false : true;
        std::string messageID =
            ipmi::getSelEventMessage(objpath, eventData, assert);
        ErrLvl sevLvl = ipmi::getSelEventSeverity(
            eventDir & 0x7f, eventData[0] & 0x0f, assert);

        sdbusplus::bus::bus bus(ipmid_get_sd_bus_connection());
        std::map<std::string, std::string> addData;
        addData["namespace"] = "SEL";
        addData["SENSOR_DATA"] = selDataStr.c_str();
        addData["SEL_MESSAGE_ID"] = messageID.c_str();
        addData["SENSOR_PATH"] = objpath.c_str();
        addData["EVENT_DIR"] = std::to_string(assert);
        addData["GENERATOR_ID"] = std::to_string(generatorID);
        addData["RECORD_TYPE"] = std::to_string(recordType);
        addData["SENSOR_TYPE"] = getSensorTypeStringPath(objpath).c_str();
        addData["SENSOR_NUMBER"] = std::to_string(sensorNumber);
        if (!objpath.empty())
        {
            addData["DEVICE_NAME"] =
                std::filesystem::path(objpath).filename().string();
        }

        sdbusplus::message::object_path entryPath;
        ipmi::sel::internal::entryDataMap entryData;
        try
        {
            auto service = ipmi::getService(bus, logInterface, logObjPath);
            auto method = bus.new_method_call(
                service.c_str(), logObjPath, logInterface, "Create");
            method.append(messageID, sevLvl, addData);
            bus.call(method).read(entryPath);

            // phosphor-logging returns "/" when the entry is dropped at
            // capacity.
            if (entryPath.str == "/")
            {
                return ipmi::responseOutOfSpace();
            }

            // The mapper may not know the new entry yet, so read it from the
            // service that created it.
            auto getAll = bus.new_method_call(
                service.c_str(), entryPath.str.c_str(), dbusProperty, "GetAll");
            getAll.append(logEntryIntf);
            bus.call(getAll).read(entryData);
        }
        catch (const std::exception& e)
        {
            std::cerr << "Failed to create D-Bus log entry for SEL, ERROR="
                      << e.what() << "\n";
            return ipmi::responseUnspecifiedError();
        }

        // phosphor-logging assigns the SEL record ID, so report the one that
        // was stored rather than predicting it from the cache.
        auto entry = parseLoggingEntry(entryPath.str, &entryData);
        if (!entry)
        {
            return ipmi::responseUnspecifiedError();
        }
        recordID = entry->first;
    }
    else
        return ipmi::responseUnspecifiedError();

    return ipmi::responseSuccess(recordID);
}

ipmi::RspType<uint32_t> ipmiStorageGetSELTime()
{
    struct timespec selTime = {};

    if (clock_gettime(CLOCK_REALTIME, &selTime) < 0)
    {
        return ipmi::responseUnspecifiedError();
    }

    return ipmi::responseSuccess(selTime.tv_sec);
}

ipmi::RspType<uint8_t> ipmiStorageSetErrorInfoCap(size_t capacity)
{
    cancelSELReservation();
    sdbusplus::bus::bus bus{ipmid_get_sd_bus_connection()};
    try
    {
        auto service = ipmi::getService(bus, capacityInterface, logObjPath);
        auto method = bus.new_method_call(
            service.c_str(), logObjPath, capacityInterface,
            "SetInfoLogCapacity");
        method.append(capacity);
        bus.call_noreply(method);
    }
    catch (const std::exception& e)
    {
        std::cerr << "Failed to set capacity for SEL error entry, ERROR="
                  << e.what() << "\n";
        return ipmi::responseUnspecifiedError();
    }

    return ipmi::responseSuccess(
        static_cast<uint8_t>(ipmi::sel::eraseComplete));
}

ipmi::RspType<size_t> ipmiStorageGetErrorInfoCap()
{
    std::variant<size_t> capacity;
    sdbusplus::bus::bus bus{ipmid_get_sd_bus_connection()};
    sdbusplus::message::message response;
    try
    {
        auto service = ipmi::getService(bus, capacityInterface, logObjPath);
        auto method = bus.new_method_call(
            service.c_str(), logObjPath, dbusProperty, "Get");
        method.append(capacityInterface, "InfoLogCapacity");
        response = bus.call(method);
        response.read(capacity);
    }
    catch (const std::exception& e)
    {
        std::cerr << "Failed to get capacity for SEL error entry, ERROR="
                  << e.what() << "\n";
        return ipmi::responseUnspecifiedError();
    }

    return ipmi::responseSuccess(
        static_cast<size_t>(std::get<size_t>(capacity)));
}

void registerStorageFunctions()
{
    selCacheMapInitialized = false;

    // <Add SEL Entry>
    ipmi::registerHandler(ipmi::prioOpenBmcBase, ipmi::netFnStorage,
                          ipmi::storage::cmdAddSelEntry,
                          ipmi::Privilege::Operator, ipmiStorageAddSEL);

    // <Get SEL Entry>
    ipmi::registerHandler(
        ipmi::prioOpenBmcBase, ipmi::netFnStorage,
        ipmi::storage::cmdGetSelEntry, ipmi::Privilege::User, ipmiGetSELEntry);

    // <Get SEL Info>
    ipmi::registerHandler(
        ipmi::prioOpenBmcBase, ipmi::netFnStorage, ipmi::storage::cmdGetSelInfo,
        ipmi::Privilege::User, ipmiStorageGetSelInfo);

    // <Delete SEL Entry>
    ipmi::registerHandler(ipmi::prioOpenBmcBase, ipmi::netFnStorage,
                          ipmi::storage::cmdDeleteSelEntry,
                          ipmi::Privilege::Operator, deleteSELEntry);

    // <Clear SEL>
    ipmi::registerHandler(
        ipmi::prioOpenBmcBase, ipmi::netFnStorage, ipmi::storage::cmdClearSel,
        ipmi::Privilege::Operator, clearSEL);

    // <Get SEL Time>
    ipmi::registerHandler(
        ipmi::prioOpenBmcBase, ipmi::netFnStorage, ipmi::storage::cmdGetSelTime,
        ipmi::Privilege::User, ipmiStorageGetSELTime);

    // <Set SEL Error Info Entry Capacity>
    ipmi::registerHandler(
        ipmi::prioOpenBmcBase, ipmi::netFnStorage,
        ipmi::storage::cmdSetErrorInfoCap, ipmi::Privilege::Operator,
        ipmiStorageSetErrorInfoCap);

    // <Get SEL Error Info Entry Capacity>
    ipmi::registerHandler(
        ipmi::prioOpenBmcBase, ipmi::netFnStorage,
        ipmi::storage::cmdGetErrorInfoCap, ipmi::Privilege::Operator,
        ipmiStorageGetErrorInfoCap);

    /*Note:
     * <Set SEL Time> and  <Reserve SEl>
     * These are the common handlers and the implementation of these are
     * available in storagehandler.cpp file
     */
}
