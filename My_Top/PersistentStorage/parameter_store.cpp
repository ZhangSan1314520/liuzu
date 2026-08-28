#include "parameter_store.hpp"

#include <cstddef>
#include <cstring>

namespace persistent_storage {
namespace {

constexpr uint32_t kRecordMagic = 0x5041524DU;                // ASCII: PARM
constexpr uint16_t kRecordFormatVersion = 1U;                 // 修改记录头格式时递增

// 记录头正好占一个 H750 Flash Word；先写它可让扫描器预留整条记录空间。
struct RecordHeader {
    uint32_t magic;                                           // 固定记录标记
    uint16_t format_version;                                  // 存储格式版本
    uint16_t header_size;                                     // 记录头字节数
    uint32_t key;                                             // 参数组编号
    uint32_t schema_version;                                  // 参数结构版本
    uint32_t sequence;                                        // 同组记录递增序号
    uint32_t payload_size;                                    // 实际参数长度
    uint32_t payload_crc32;                                   // 参数内容校验
    uint32_t header_crc32;                                    // 记录头校验
};

static_assert(sizeof(RecordHeader) == InternalFlash::kProgramUnitBytes,
              "参数记录头必须正好等于一个 Flash Word");

// 扫描结果，只保存目标参数组的最新有效记录。
struct LatestRecord {
    bool key_found = false;                                   // 找到过相同 key
    bool schema_found = false;                                // 找到 key 和版本均匹配的记录
    bool matching_record_corrupt = false;                     // 匹配记录存在 CRC 错误
    uint32_t header_address = 0U;                             // 最新记录头地址
    uint32_t sequence = 0U;                                  // 最新记录序号
    uint32_t payload_size = 0U;                              // 最新参数长度
};

// 将参数数据长度补齐到 Flash Word 边界。
uint32_t alignUp(uint32_t value, uint32_t alignment)
{
    const uint32_t remainder = value % alignment;
    return (remainder == 0U) ? value : value + alignment - remainder;
}

// 计算记录使用的标准 CRC32。
uint32_t crc32(const void* data, uint32_t size_bytes)
{
    const uint8_t* bytes = static_cast<const uint8_t*>(data);
    uint32_t crc = 0xFFFFFFFFU;
    for (uint32_t i = 0U; i < size_bytes; ++i) {
        crc ^= bytes[i];
        for (uint8_t bit = 0U; bit < 8U; ++bit) {
            crc = (crc >> 1U) ^ ((crc & 1U) ? 0xEDB88320U : 0U);
        }
    }
    return crc ^ 0xFFFFFFFFU;
}

// 判断一段内存是否全部为 Flash 擦除值。
bool isAllErased(const void* data, uint32_t size_bytes)
{
    const uint8_t* bytes = static_cast<const uint8_t*>(data);
    for (uint32_t i = 0U; i < size_bytes; ++i) {
        if (bytes[i] != 0xFFU) return false;
    }
    return true;
}

// 校验记录标记、格式、长度和记录头 CRC。
bool headerIsValid(const RecordHeader& header)
{
    if (header.magic != kRecordMagic ||
        header.format_version != kRecordFormatVersion ||
        header.header_size != sizeof(RecordHeader) ||
        header.payload_size == 0U) {
        return false;
    }
    return crc32(&header, offsetof(RecordHeader, header_crc32)) == header.header_crc32;
}

// 比较可能发生回绕的 32 位记录序号。
bool sequenceIsNewer(uint32_t candidate, uint32_t current)
{
    // 有符号差值可在序号回绕时继续比较，只要两条记录相差不超过 2^31。
    return static_cast<int32_t>(candidate - current) > 0;
}

// 分块读取参数并核对 CRC，避免按参数大小占用栈空间。
StorageStatus payloadCrcMatches(const InternalFlash& flash, uint32_t payload_address,
                                uint32_t payload_size, uint32_t expected_crc, bool& matches)
{
    matches = false;
    uint32_t crc = 0xFFFFFFFFU;
    uint8_t buffer[InternalFlash::kProgramUnitBytes];
    uint32_t processed = 0U;

    while (processed < payload_size) {
        const uint32_t remaining = payload_size - processed;
        const uint32_t part_size = (remaining > sizeof(buffer)) ? sizeof(buffer) : remaining;
        const StorageStatus read_status = flash.read(payload_address + processed, buffer, part_size);
        if (read_status != StorageStatus::Ok) return read_status;

        for (uint32_t i = 0U; i < part_size; ++i) {
            crc ^= buffer[i];
            for (uint8_t bit = 0U; bit < 8U; ++bit) {
                crc = (crc >> 1U) ^ ((crc & 1U) ? 0xEDB88320U : 0U);
            }
        }
        processed += part_size;
    }

    matches = (crc ^ 0xFFFFFFFFU) == expected_crc;
    return StorageStatus::Ok;
}

// 扫描整个日志，查找最新记录并计算下一次追加地址。
StorageStatus scanLatest(const InternalFlash& flash, uint32_t key, uint32_t schema_version,
                         LatestRecord& latest, ParameterStoreInfo* info,
                         uint32_t* append_address)
{
    const FlashRegion& region = flash.region();
    const uint32_t region_end = region.start_address + region.size_bytes;
    uint32_t address = region.start_address;
    uint32_t occupied_end = region.start_address;             // 已占用或预留到的最远地址

    if (info != nullptr) {
        *info = {};
        info->region_size_bytes = region.size_bytes;
    }

    while (address + sizeof(RecordHeader) <= region_end) {
        RecordHeader header = {};
        const StorageStatus read_status = flash.read(address, &header, sizeof(header));
        if (read_status != StorageStatus::Ok) return read_status;

        if (isAllErased(&header, sizeof(header))) {
            // 继续扫描，避免中间空洞遮住后面的有效记录。
            address += sizeof(RecordHeader);
            continue;
        }

        // 非空白头至少占用一个 Flash Word；头写失败时负载还没有开始写。
        if (address + sizeof(RecordHeader) > occupied_end) {
            occupied_end = address + sizeof(RecordHeader);
        }
        if (!headerIsValid(header)) {
            if (info != nullptr) info->corrupt_record_count++;
            address += sizeof(RecordHeader);                  // 每 32 字节重新寻找下一条记录头
            continue;
        }

        // 先限制负载长度，避免后续对齐和地址计算越界。
        const uint32_t bytes_after_header = region_end - address - sizeof(RecordHeader);
        if (header.payload_size > bytes_after_header) {
            if (info != nullptr) info->corrupt_record_count++;
            address += sizeof(RecordHeader);
            continue;
        }
        const uint32_t padded_payload = alignUp(header.payload_size, InternalFlash::kProgramUnitBytes);
        const uint32_t record_end = address + sizeof(RecordHeader) + padded_payload;
        if (record_end > occupied_end) occupied_end = record_end;

        bool payload_ok = false;
        const StorageStatus crc_status = payloadCrcMatches(
            flash, address + sizeof(RecordHeader), header.payload_size, header.payload_crc32, payload_ok);
        if (crc_status != StorageStatus::Ok) return crc_status;

        if (payload_ok) {
            if (info != nullptr) info->valid_record_count++;
            if (header.key == key) {
                latest.key_found = true;
                if (header.schema_version == schema_version &&
                    (!latest.schema_found || sequenceIsNewer(header.sequence, latest.sequence))) {
                    latest.schema_found = true;
                    latest.header_address = address;
                    latest.sequence = header.sequence;
                    latest.payload_size = header.payload_size;
                }
            }
        } else {
            if (info != nullptr) info->corrupt_record_count++;
            if (header.key == key && header.schema_version == schema_version) {
                latest.matching_record_corrupt = true;
            }
        }

        // 有效记录头给出了可信长度，可以直接跳过它的负载区。
        address += sizeof(RecordHeader) + padded_payload;
    }

    if (append_address != nullptr) *append_address = occupied_end;
    if (info != nullptr) {
        info->free_bytes = region_end - occupied_end;
        info->largest_free_block_bytes = info->free_bytes;
    }
    return StorageStatus::Ok;
}

} // namespace

// 保存底层 Flash 引用，所有读写都限定在它的授权区域内。
ParameterStore::ParameterStore(InternalFlash& flash) : flash_(flash)
{
}

// 先完成底层安全检查，再开放参数接口。
StorageStatus ParameterStore::init()
{
    initialized_ = false;
    const StorageStatus flash_status = flash_.init();
    if (flash_status != StorageStatus::Ok) return flash_status;
    initialized_ = true;
    return StorageStatus::Ok;
}

// 追加保存一条带版本、序号和 CRC 的参数记录。
StorageStatus ParameterStore::save(uint32_t key, uint32_t schema_version,
                                   const void* data, uint32_t size_bytes)
{
    if (!initialized_) return StorageStatus::NotInitialized;
    if (key == 0U || schema_version == 0U || data == nullptr || size_bytes == 0U) {
        return StorageStatus::InvalidArgument;
    }
    if (size_bytes > flash_.region().size_bytes - sizeof(RecordHeader)) {
        return StorageStatus::NoSpace;
    }

    // 记录总长度由一个记录头和对齐后的参数数据组成。
    const uint32_t padded_payload = alignUp(size_bytes, InternalFlash::kProgramUnitBytes);
    const uint64_t record_size_64 = static_cast<uint64_t>(sizeof(RecordHeader)) + padded_payload;
    if (record_size_64 > flash_.region().size_bytes) return StorageStatus::NoSpace;
    const uint32_t record_size = static_cast<uint32_t>(record_size_64);

    // 扫描最新值，同时取得只增不减的日志尾部。
    LatestRecord latest = {};
    uint32_t record_address = 0U;
    const StorageStatus scan_status =
        scanLatest(flash_, key, schema_version, latest, nullptr, &record_address);
    if (scan_status != StorageStatus::Ok) return scan_status;

    // 数据没有变化时直接返回，避免白白消耗一条不可擦除记录。
    if (latest.schema_found && latest.payload_size == size_bytes) {
        const void* stored_data = reinterpret_cast<const void*>(latest.header_address + sizeof(RecordHeader));
        if (std::memcmp(stored_data, data, size_bytes) == 0) return StorageStatus::Ok;
    }

    const uint32_t region_end = flash_.region().start_address + flash_.region().size_bytes;
    if (record_address > region_end || record_size > region_end - record_address) {
        return StorageStatus::NoSpace;
    }

    bool target_erased = false;
    const StorageStatus erased_status =
        flash_.isErased(record_address, record_size, target_erased);
    if (erased_status != StorageStatus::Ok) return erased_status;
    if (!target_erased) return StorageStatus::NoSpace;

    // 记录头包含恢复扫描所需的全部信息。
    RecordHeader header = {};
    header.magic = kRecordMagic;
    header.format_version = kRecordFormatVersion;
    header.header_size = sizeof(RecordHeader);
    header.key = key;
    header.schema_version = schema_version;
    header.sequence = latest.schema_found ? latest.sequence + 1U : 1U;
    header.payload_size = size_bytes;
    header.payload_crc32 = crc32(data, size_bytes);
    header.header_crc32 = crc32(&header, offsetof(RecordHeader, header_crc32));

    // 先写记录头以保留整段空间，再写负载。掉电后 CRC 失败的记录会被跳过。
    StorageStatus status = flash_.program(record_address, &header, sizeof(header));
    if (status != StorageStatus::Ok) return status;
    status = flash_.program(record_address + sizeof(RecordHeader), data, size_bytes);
    if (status != StorageStatus::Ok) return status;

    // 写入后重新扫描，确认新记录可以被正常发现。
    LatestRecord verify = {};
    status = scanLatest(flash_, key, schema_version, verify, nullptr, nullptr);
    if (status != StorageStatus::Ok) return status;
    if (!verify.schema_found || verify.header_address != record_address || verify.sequence != header.sequence) {
        return StorageStatus::VerifyError;
    }
    return StorageStatus::Ok;
}

// 读取指定 key 和结构版本的最新有效参数。
StorageStatus ParameterStore::load(uint32_t key, uint32_t schema_version,
                                   void* output, uint32_t expected_size_bytes) const
{
    if (!initialized_) return StorageStatus::NotInitialized;
    if (key == 0U || schema_version == 0U || output == nullptr || expected_size_bytes == 0U) {
        return StorageStatus::InvalidArgument;
    }

    LatestRecord latest = {};
    const StorageStatus status = scanLatest(flash_, key, schema_version, latest, nullptr, nullptr);
    if (status != StorageStatus::Ok) return status;
    // 区分损坏、版本不匹配和从未保存，方便上层选择默认值。
    if (!latest.schema_found) {
        if (latest.matching_record_corrupt) return StorageStatus::CorruptData;
        return latest.key_found ? StorageStatus::SchemaMismatch : StorageStatus::NotFound;
    }
    if (latest.payload_size != expected_size_bytes) return StorageStatus::DataSizeMismatch;

    return flash_.read(latest.header_address + sizeof(RecordHeader), output, expected_size_bytes);
}

// 扫描日志并返回容量及有效、损坏记录数量。
StorageStatus ParameterStore::getInfo(ParameterStoreInfo& info) const
{
    if (!initialized_) return StorageStatus::NotInitialized;
    LatestRecord unused = {};
    // key和版本传0，仅统计全区记录，不匹配业务参数。
    return scanLatest(flash_, 0U, 0U, unused, &info, nullptr);
}

// 把清空请求交给底层；默认配置会安全拒绝擦除。
StorageStatus ParameterStore::format()
{
    if (!initialized_) return StorageStatus::NotInitialized;
    return flash_.eraseRegion();
}

// 返回参数层是否已经完成初始化。
bool ParameterStore::initialized() const
{
    return initialized_;
}

} // namespace persistent_storage
