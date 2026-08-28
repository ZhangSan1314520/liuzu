#pragma once

#include "storage_types.hpp"

#include <cstdint>

namespace persistent_storage {

// STM32H7 内部 Flash 的最小封装，只负责地址保护、读、写、擦除和校验。
class InternalFlash {
public:
    static constexpr uint32_t kProgramUnitBytes = 32U;        // H750 每次必须写一个 256 bit Flash Word

    // 指定本实例可访问的区域，并决定是否允许整区擦除。
    InternalFlash(const FlashRegion& region, bool erase_allowed);

    // 检查芯片地址、对齐以及参数区是否与当前固件重叠。
    StorageStatus init();

    // 从参数区读取任意长度数据。
    StorageStatus read(uint32_t address, void* output, uint32_t size_bytes) const;

    // 从对齐地址开始写数据，末尾不足 32 字节时自动用 0xFF 补齐。
    StorageStatus program(uint32_t address, const void* data, uint32_t size_bytes);

    // 擦除整个配置区域；只有独占完整扇区且显式允许时才会执行。
    StorageStatus eraseRegion();

    // 检查指定范围是否全部为擦除态 0xFF。
    StorageStatus isErased(uint32_t address, uint32_t size_bytes, bool& erased) const;

    // 返回当前实例管理的 Flash 区域。
    const FlashRegion& region() const;

    // 返回区域检查是否已经通过。
    bool initialized() const;

    // 返回链接后固件在 Flash 中的实际结束地址。
    static uint32_t applicationEndAddress();

private:
    // 检查操作范围是否完全落在授权区域内。
    StorageStatus validateRange(uint32_t address, uint32_t size_bytes) const;

    // 将长度向上对齐到 Flash 编程单位。
    static uint32_t alignUp(uint32_t value, uint32_t alignment);

    FlashRegion region_;                                     // 本实例允许访问的区域
    bool erase_allowed_ = false;                             // 是否允许执行危险擦除
    bool initialized_ = false;                               // 区域检查是否已经通过
};

} // namespace persistent_storage
