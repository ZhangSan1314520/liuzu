#pragma once

#include "parameter_store.hpp"

#include <cstdint>

namespace persistent_storage {

// 本工程尾部参数区。当前链接脚本未预留，init() 会用镜像末端做运行时保护。
constexpr uint32_t kDefaultParameterRegionStart = 0x08018000U;
constexpr uint32_t kDefaultParameterRegionSize = 0x00008000U;

// 面向应用层的简单入口，隐藏 InternalFlash 和 ParameterStore 的组装过程。
class ParameterManager {
public:
    // 使用本工程默认的 32 KB 参数区，并禁止擦除。
    ParameterManager();

    // 移植时可传入其他区域和擦除策略。
    ParameterManager(const FlashRegion& region, bool erase_allowed);

    // 初始化底层 Flash 和参数记录层。
    StorageStatus init();

    // 保存指定参数组；结构变化时必须递增 schema_version。
    StorageStatus write(uint32_t key, uint32_t schema_version,
                        const void* data, uint32_t size_bytes);

    // 读取指定参数组的最新有效记录。
    StorageStatus read(uint32_t key, uint32_t schema_version,
                       void* output, uint32_t expected_size_bytes) const;

    // 获取参数区容量和记录统计。
    StorageStatus getInfo(ParameterStoreInfo& info) const;

    // 请求清空参数区；默认实例会拒绝执行。
    StorageStatus format();

    // 返回参数管理器是否可以使用。
    bool initialized() const;

private:
    InternalFlash flash_;                                    // 硬件访问层
    ParameterStore store_;                                   // 可靠记录层
};

extern ParameterManager g_parameter_manager;                 // 项目默认参数管理器

} // namespace persistent_storage
