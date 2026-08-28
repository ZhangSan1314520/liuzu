#pragma once

#include <cstdint>

namespace persistent_storage {

// Flash 中允许参数模块访问的连续地址范围。
struct FlashRegion {
    uint32_t start_address = 0U;                              // 区域首地址
    uint32_t size_bytes = 0U;                                // 区域长度
};

// 存储模块统一返回值，上层不需要直接判断 HAL 状态码。
enum class StorageStatus : uint8_t {
    Ok = 0U,                                                  // 操作成功
    NotInitialized,                                          // 尚未成功初始化
    InvalidArgument,                                         // 空指针、长度为零或参数组合错误
    OutOfRange,                                              // 地址超出所配置的 Flash 区域
    RegionOverlapsApplication,                               // 参数区已经与当前固件重叠
    AlignmentError,                                          // 地址不满足 Flash 编程或擦除对齐
    NotErased,                                               // 目标位置不是全 0xFF，不能直接写入
    UnlockError,                                             // HAL 解锁 Flash 失败
    ProgramError,                                            // HAL 写入 Flash 失败
    VerifyError,                                             // 写入或擦除后的读回校验失败
    EraseNotAllowed,                                         // 当前配置禁止擦除
    EraseError,                                              // HAL 擦除 Flash 失败
    NotFound,                                                // 没有找到指定参数
    SchemaMismatch,                                          // 找到了参数键，但数据版本不匹配
    DataSizeMismatch,                                        // 保存的数据长度与读取缓冲区不一致
    CorruptData,                                             // 记录头或数据 CRC 校验失败
    NoSpace,                                                 // 没有足够的连续空白区域保存新记录
};

// 参数区当前使用情况，便于调试剩余空间和异常记录。
struct ParameterStoreInfo {
    uint32_t region_size_bytes = 0U;                          // 参数区总长度
    uint32_t free_bytes = 0U;                                // 日志尾部仍可追加的字节数
    uint32_t largest_free_block_bytes = 0U;                  // 最大连续空白长度
    uint32_t valid_record_count = 0U;                        // CRC 正确的记录数
    uint32_t corrupt_record_count = 0U;                      // 检测到的损坏记录数
};

} // namespace persistent_storage
