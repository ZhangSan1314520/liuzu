# 内部 Flash 参数存储

## 1. 这个目录做什么

这个目录把参数保存分成三层：

~~~text
应用参数
   ↓
ParameterManager        最简单的 read()/write() 入口
   ↓
ParameterStore          版本、序号、CRC32、追加记录、掉电保护
   ↓
InternalFlash           地址保护、32字节写入、擦除保护、读回校验
   ↓
STM32H7 HAL Flash
~~~

代码不使用动态内存，不在头文件中放函数实现。参数保存必须在任务中调用，
不能在中断中调用。多个任务需要共用时，由应用层用同一个互斥锁串行化
read()/write()/getInfo()，不要并发访问内部 Flash。

当前只提供存储模块，没有自动改现有启动任务，也不会在上电时自行写 Flash。

## 2. 建议阅读顺序

从底层往上看：

1. **storage_types.hpp**
   - 公共状态码、Flash 区域和空间统计。
2. **internal_flash.hpp/.cpp**
   - STM32H750 的实际读写和安全检查。
3. **parameter_store.hpp/.cpp**
   - 参数记录格式、CRC、查找最新记录和掉电保护。
4. **parameter_manager.hpp/.cpp**
   - 项目应用层直接使用的全局入口。

## 3. H750 必须知道的限制

当前 CubeMX 工程实际型号是 **STM32H750VBT6**：

- 内部 Flash：128 KB。
- 地址：0x08000000～0x0801FFFF。
- 只有一个 128 KB 擦除扇区。
- 最小写入单位：32 字节。

程序和参数位于同一个擦除扇区。因此不能擦除参数区，否则程序也会被
一起擦除。

本项目默认参数区为：

~~~text
0x08018000～0x0801FFFF，共 32 KB
~~~

采用“只追加、不擦除”方式：

- 新参数写到下一段空白位置。
- 相同数据重复保存不会再写一份。
- 空间用完返回 StorageStatus::NoSpace。
- format() 返回 StorageStatus::EraseNotAllowed，不会执行危险擦除。
- 重新烧录程序通常会擦除整个 128 KB 扇区，原参数会丢失。

链接脚本没有预留这 32 KB。每次 init() 都会计算当前固件末端；如果
程序已经增长到 0x08018000，初始化返回
StorageStatus::RegionOverlapsApplication，不会继续写 Flash。

## 4. 参数记录怎么保证可靠

每条记录包含：

~~~text
记录头32字节：标记、格式版本、参数键、结构版本、序号、长度、CRC32
参数数据：按32字节向上对齐
~~~

保存顺序是：

1. 找到足够大的连续空白区。
2. 先写 32 字节记录头，提前保留整条记录占用的范围。
3. 再写参数数据并读回校验。
4. 再扫描一次，确认新记录可读取。

如果第 3 步中途掉电，新记录的参数 CRC 会失败。扫描器仍能根据记录头
跳过整段不完整记录，上一条有效记录继续保留，后续记录只向尾部追加。

## 5. 最小调用方法

下面用一个普通结构体演示。结构体中不要放指针、动态数组或 C++ 容器。

~~~cpp
#include "parameter_manager.hpp"

struct MyParameters {
    float speed_limit;
    float step_height_mm;
    uint32_t control_timeout_ms;
};

constexpr uint32_t kMyParameterKey = 0x524F4231U;     // 自己分配且保持不变
constexpr uint32_t kMySchemaVersion = 1U;             // 结构体布局变化时加1

MyParameters parameters = {
    .speed_limit = 0.30F,
    .step_height_mm = 18.0F,
    .control_timeout_ms = 300U,
};

void loadParameters()
{
    using namespace persistent_storage;

    StorageStatus status = g_parameter_manager.init();
    if (status != StorageStatus::Ok) {
        // 初始化失败，继续使用上面的默认值。
        return;
    }

    MyParameters loaded = {};
    status = g_parameter_manager.read(
        kMyParameterKey, kMySchemaVersion, &loaded, sizeof(loaded));

    if (status == StorageStatus::Ok) {
        parameters = loaded;
    }
    // NotFound、SchemaMismatch或CorruptData时保留默认值。
}
~~~

保存参数：

~~~cpp
persistent_storage::StorageStatus status =
    persistent_storage::g_parameter_manager.write(
        kMyParameterKey, kMySchemaVersion,
        &parameters, sizeof(parameters));
~~~

Flash 编程期间 CPU 访问同一 Bank 会短暂停顿。保存前应让机器人停止，
不要在 20 ms 步态循环中反复保存。

STM32-for-VSCode.config.yaml 已配置 My_Top/** 自动收集。新增目录会在
下次“更新工程”时进入生成结果；本次没有手工修改 STM32Make.make。

## 6. 保存 HexapodConfig

HexapodConfig 当前只包含固定长度数值和数组，可以直接作为一个参数组：

~~~cpp
#include "hexapod_controller.hpp"
#include "parameter_manager.hpp"

constexpr uint32_t kHexapodKey = 0x48455831U;
constexpr uint32_t kHexapodSchema = 1U;

hexapod::HexapodConfig config = hexapod::makeDefaultConfig();

auto status = persistent_storage::g_parameter_manager.read(
    kHexapodKey, kHexapodSchema, &config, sizeof(config));

if (status != persistent_storage::StorageStatus::Ok) {
    config = hexapod::makeDefaultConfig();
}

if (hexapod::g_hexapod_controller.setConfig(config)) {
    hexapod::g_hexapod_controller.init();
}
~~~

当 HexapodConfig 增删字段或改变字段含义时，必须把
kHexapodSchema 加 1。旧结构不会被误读成新结构。

## 7. 查看剩余空间

~~~cpp
persistent_storage::ParameterStoreInfo info;
auto status = persistent_storage::g_parameter_manager.getInfo(info);

// info.free_bytes                   日志尾部仍可追加的字节数
// info.largest_free_block_bytes     下一条大记录可用的最大连续空间
// info.valid_record_count           有效记录数量
// info.corrupt_record_count         损坏或掉电中断的记录块数量
~~~

当前采用单向日志，free_bytes 和 largest_free_block_bytes 都表示尾部
连续可追加空间；中间即使读作 0xFF 也不会被重新利用。

## 8. 常见返回值

| 状态 | 含义 |
|---|---|
| Ok | 读取、保存或校验成功 |
| NotFound | 第一次启动，还没有该参数 |
| SchemaMismatch | 参数键存在，但结构版本不同 |
| DataSizeMismatch | 调用方结构体长度与记录长度不同 |
| CorruptData | 找到匹配记录，但 CRC 错误 |
| NoSpace | 追加区域已经没有足够连续空间 |
| RegionOverlapsApplication | 固件已经进入参数地址范围 |
| EraseNotAllowed | 当前 H750 单扇区工程禁止擦除 |

## 9. 移植到其他项目

通用层是 ParameterStore 的记录格式和调用方式。移植时：

1. 根据目标 MCU 修改或替换 InternalFlash。
2. 给参数区预留完整擦除扇区。
3. 确认最小写入单位并修改 kProgramUnitBytes。
4. 在拥有独立参数扇区时，才把 erase_allowed 设置为 true。
5. 每个参数组固定一个 key；结构变化递增 schema version。

如果需要频繁保存，H750 当前内部 Flash 方案不合适，应改用 I2C FRAM、
EEPROM，或者把配置保存到 ESP32-C3 的 NVS。
