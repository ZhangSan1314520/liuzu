#pragma once

#include "internal_flash.hpp"

#include <cstdint>

namespace persistent_storage {

// 在 InternalFlash 之上保存带版本和 CRC 的追加式参数记录。
class ParameterStore {
public:
    // 绑定一个已经配置好访问范围的 Flash 驱动。
    explicit ParameterStore(InternalFlash& flash);

    // 初始化并检查底层 Flash 区域。
    StorageStatus init();

    // key 用来区分参数组，schema_version 在结构体布局变化时递增。
    StorageStatus save(uint32_t key, uint32_t schema_version,
                       const void* data, uint32_t size_bytes);

    // 读取最新一条 key 和 schema_version 都匹配且 CRC 正确的记录。
    StorageStatus load(uint32_t key, uint32_t schema_version,
                       void* output, uint32_t expected_size_bytes) const;

    // 返回参数区容量、有效记录数量和最大连续空白区。
    StorageStatus getInfo(ParameterStoreInfo& info) const;

    // 尝试清空参数区；本项目默认会返回 EraseNotAllowed。
    StorageStatus format();

    // 返回参数存储是否已经成功初始化。
    bool initialized() const;

private:
    InternalFlash& flash_;                                   // 只依赖抽象后的 Flash 操作
    bool initialized_ = false;                               // 初始化状态
};

} // namespace persistent_storage
