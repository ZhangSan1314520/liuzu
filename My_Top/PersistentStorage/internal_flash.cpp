#include "internal_flash.hpp"

#include "stm32h7xx_hal.h"

#include <cstring>

extern "C" {
extern uint8_t _sidata;                                      // .data 在 Flash 中的加载地址
extern uint8_t _sdata;                                       // .data 在 RAM 中的起始地址
extern uint8_t _edata;                                       // .data 在 RAM 中的结束地址
}

namespace persistent_storage {

// 保存允许访问的 Flash 范围，不在构造阶段操作硬件。
InternalFlash::InternalFlash(const FlashRegion& region, bool erase_allowed)
    : region_(region), erase_allowed_(erase_allowed)
{
}

// 将长度向上补齐到指定对齐值。
uint32_t InternalFlash::alignUp(uint32_t value, uint32_t alignment)
{
    if (alignment == 0U) return value;
    const uint32_t remainder = value % alignment;
    return (remainder == 0U) ? value : value + alignment - remainder;
}

// 根据链接符号计算当前固件在 Flash 中的真实末端。
uint32_t InternalFlash::applicationEndAddress()
{
    // 链接脚本把 .data 的初值放在所有只读段之后，因此它的加载末端就是镜像末端。
    const uintptr_t load_start = reinterpret_cast<uintptr_t>(&_sidata);
    const uintptr_t ram_start = reinterpret_cast<uintptr_t>(&_sdata);
    const uintptr_t ram_end = reinterpret_cast<uintptr_t>(&_edata);
    return static_cast<uint32_t>(load_start + (ram_end - ram_start));
}

// 校验参数区地址、写入对齐和固件重叠情况。
StorageStatus InternalFlash::init()
{
    initialized_ = false;

    if (region_.size_bytes == 0U) return StorageStatus::InvalidArgument;
    if ((region_.start_address % kProgramUnitBytes) != 0U ||
        (region_.size_bytes % kProgramUnitBytes) != 0U) {
        return StorageStatus::AlignmentError;
    }

    // 使用64位计算末地址，防止加法溢出绕过边界检查。
    const uint64_t region_end = static_cast<uint64_t>(region_.start_address) + region_.size_bytes;
    const uint64_t flash_end = static_cast<uint64_t>(FLASH_END) + 1U;
    if (region_.start_address < FLASH_BASE || region_end > flash_end) {
        return StorageStatus::OutOfRange;
    }

    // 链接脚本目前没有预留参数区，运行时检查可防止固件变大后覆盖自身。
    if (region_.start_address < applicationEndAddress()) {
        return StorageStatus::RegionOverlapsApplication;
    }

    initialized_ = true;
    return StorageStatus::Ok;
}

// 拒绝未初始化、零长度和越界访问。
StorageStatus InternalFlash::validateRange(uint32_t address, uint32_t size_bytes) const
{
    if (!initialized_) return StorageStatus::NotInitialized;
    if (size_bytes == 0U) return StorageStatus::InvalidArgument;

    // 使用64位计算，避免非法大地址在32位加法中回绕。
    const uint64_t request_end = static_cast<uint64_t>(address) + size_bytes;
    const uint64_t region_end = static_cast<uint64_t>(region_.start_address) + region_.size_bytes;
    if (address < region_.start_address || request_end > region_end) {
        return StorageStatus::OutOfRange;
    }
    return StorageStatus::Ok;
}

// 内部 Flash 可直接寻址，范围检查后复制即可。
StorageStatus InternalFlash::read(uint32_t address, void* output, uint32_t size_bytes) const
{
    if (output == nullptr) return StorageStatus::InvalidArgument;
    const StorageStatus range_status = validateRange(address, size_bytes);
    if (range_status != StorageStatus::Ok) return range_status;

    std::memcpy(output, reinterpret_cast<const void*>(address), size_bytes);
    return StorageStatus::Ok;
}

// 检查目标字节是否全部保持擦除态。
StorageStatus InternalFlash::isErased(uint32_t address, uint32_t size_bytes, bool& erased) const
{
    const StorageStatus range_status = validateRange(address, size_bytes);
    if (range_status != StorageStatus::Ok) return range_status;

    erased = true;
    const volatile uint8_t* bytes = reinterpret_cast<const volatile uint8_t*>(address);
    for (uint32_t i = 0U; i < size_bytes; ++i) {
        if (bytes[i] != 0xFFU) {
            erased = false;
            break;
        }
    }
    return StorageStatus::Ok;
}

// 按 32 字节 Flash Word 写入，并在结束后读回校验。
StorageStatus InternalFlash::program(uint32_t address, const void* data, uint32_t size_bytes)
{
    if (data == nullptr || size_bytes == 0U) return StorageStatus::InvalidArgument;
    if ((address % kProgramUnitBytes) != 0U) return StorageStatus::AlignmentError;
    if (size_bytes > region_.size_bytes) return StorageStatus::OutOfRange;

    const uint32_t programmed_size = alignUp(size_bytes, kProgramUnitBytes);
    const StorageStatus range_status = validateRange(address, programmed_size);
    if (range_status != StorageStatus::Ok) return range_status;

    bool erased = false;
    const StorageStatus erased_status = isErased(address, programmed_size, erased);
    if (erased_status != StorageStatus::Ok) return erased_status;
    if (!erased) return StorageStatus::NotErased;

    if (HAL_FLASH_Unlock() != HAL_OK) return StorageStatus::UnlockError;
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS_BANK1);

    StorageStatus result = StorageStatus::Ok;
    const uint8_t* source = static_cast<const uint8_t*>(data);
    uint32_t copied = 0U;

    // HAL 要求源地址至少 32 bit 对齐；局部 Flash Word 也避免读取 data 末尾之外的字节。
    alignas(kProgramUnitBytes) uint8_t flash_word[kProgramUnitBytes];
    while (copied < programmed_size) {
        std::memset(flash_word, 0xFF, sizeof(flash_word));
        const uint32_t remaining = (copied < size_bytes) ? size_bytes - copied : 0U;
        const uint32_t copy_size = (remaining > kProgramUnitBytes) ? kProgramUnitBytes : remaining;
        if (copy_size > 0U) std::memcpy(flash_word, source + copied, copy_size);

        bool all_erased_value = true;
        for (uint32_t i = 0U; i < kProgramUnitBytes; ++i) {
            if (flash_word[i] != 0xFFU) {
                all_erased_value = false;
                break;
            }
        }

        // 全 0xFF 无需编程；跳过可避免只改变隐藏 ECC、数据却仍读作 0xFF。
        if (!all_erased_value) {
            const HAL_StatusTypeDef hal_status = HAL_FLASH_Program(
                FLASH_TYPEPROGRAM_FLASHWORD,
                address + copied,
                static_cast<uint32_t>(reinterpret_cast<uintptr_t>(flash_word)));
            if (hal_status != HAL_OK) {
                result = StorageStatus::ProgramError;
                break;
            }
        }
        copied += kProgramUnitBytes;
    }

    // 无论中途是否写入失败，都重新锁定Flash。
    HAL_FLASH_Lock();

    // Flash 位于可缓存地址空间，先失效对应 D-Cache 行再做读回校验。
    SCB_InvalidateDCache_by_Addr(reinterpret_cast<uint32_t*>(address), static_cast<int32_t>(programmed_size));
    __DSB();
    __ISB();

    if (result == StorageStatus::Ok) {
        const uint8_t* programmed = reinterpret_cast<const uint8_t*>(address);
        if (std::memcmp(programmed, data, size_bytes) != 0) result = StorageStatus::VerifyError;
        for (uint32_t i = size_bytes; result == StorageStatus::Ok && i < programmed_size; ++i) {
            if (programmed[i] != 0xFFU) result = StorageStatus::VerifyError;
        }
    }
    return result;
}

// 仅在显式允许且区域覆盖完整扇区时执行擦除。
StorageStatus InternalFlash::eraseRegion()
{
    if (!initialized_) return StorageStatus::NotInitialized;
    if (!erase_allowed_) return StorageStatus::EraseNotAllowed;

    // 擦除只能按完整扇区进行，拒绝把小参数区扩大成整扇区后偷偷擦除。
    if ((region_.start_address - FLASH_BASE) % FLASH_SECTOR_SIZE != 0U ||
        region_.size_bytes % FLASH_SECTOR_SIZE != 0U) {
        return StorageStatus::AlignmentError;
    }
    if (region_.start_address < applicationEndAddress()) {
        return StorageStatus::RegionOverlapsApplication;
    }

    FLASH_EraseInitTypeDef erase = {};
    erase.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase.Banks = FLASH_BANK_1;
    erase.Sector = (region_.start_address - FLASH_BASE) / FLASH_SECTOR_SIZE;
    erase.NbSectors = region_.size_bytes / FLASH_SECTOR_SIZE;
    erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;

    if (erase.Sector + erase.NbSectors > FLASH_SECTOR_TOTAL) return StorageStatus::OutOfRange;
    if (HAL_FLASH_Unlock() != HAL_OK) return StorageStatus::UnlockError;
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS_BANK1);

    uint32_t sector_error = 0xFFFFFFFFU;
    const HAL_StatusTypeDef hal_status = HAL_FLASHEx_Erase(&erase, &sector_error);
    HAL_FLASH_Lock();
    if (hal_status != HAL_OK || sector_error != 0xFFFFFFFFU) return StorageStatus::EraseError;

    // 清除缓存中的旧值，确保读回的是实际擦除结果。
    SCB_InvalidateDCache_by_Addr(reinterpret_cast<uint32_t*>(region_.start_address),
                                static_cast<int32_t>(region_.size_bytes));
    bool erased = false;
    const StorageStatus check_status = isErased(region_.start_address, region_.size_bytes, erased);
    if (check_status != StorageStatus::Ok) return check_status;
    return erased ? StorageStatus::Ok : StorageStatus::VerifyError;
}

// 返回只读区域配置。
const FlashRegion& InternalFlash::region() const
{
    return region_;
}

// 返回底层区域是否可安全使用。
bool InternalFlash::initialized() const
{
    return initialized_;
}

} // namespace persistent_storage
