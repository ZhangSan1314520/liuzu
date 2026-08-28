#include "parameter_manager.hpp"

namespace persistent_storage {

// 项目默认实例，构造阶段不会访问 Flash。
ParameterManager g_parameter_manager;

// 使用固件尾部预设参数区，默认关闭危险擦除。
ParameterManager::ParameterManager()
    : flash_({kDefaultParameterRegionStart, kDefaultParameterRegionSize}, false),
      store_(flash_)
{
}

// 自定义构造用于移植到其他 Flash 区域。
ParameterManager::ParameterManager(const FlashRegion& region, bool erase_allowed)
    : flash_(region, erase_allowed), store_(flash_)
{
}

// 初始化由参数记录层统一完成。
StorageStatus ParameterManager::init()
{
    return store_.init();
}

// 把应用参数写入追加式记录。
StorageStatus ParameterManager::write(uint32_t key, uint32_t schema_version,
                                      const void* data, uint32_t size_bytes)
{
    return store_.save(key, schema_version, data, size_bytes);
}

// 读取最新且版本匹配的应用参数。
StorageStatus ParameterManager::read(uint32_t key, uint32_t schema_version,
                                     void* output, uint32_t expected_size_bytes) const
{
    return store_.load(key, schema_version, output, expected_size_bytes);
}

// 返回参数区使用情况。
StorageStatus ParameterManager::getInfo(ParameterStoreInfo& info) const
{
    return store_.getInfo(info);
}

// 请求底层清空参数区。
StorageStatus ParameterManager::format()
{
    return store_.format();
}

// 返回记录层初始化状态。
bool ParameterManager::initialized() const
{
    return store_.initialized();
}

} // namespace persistent_storage
