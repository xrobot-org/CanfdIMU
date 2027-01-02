#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: CAN FD 与 UART IMU 数据转发模块 / Module that forwards IMU data over CAN FD and UART
depends: []
=== END MANIFEST === */
// clang-format on

#include <atomic>
#include <cerrno>
#include <chrono>
#include <climits>
#include <cstdlib>
#include <cstring>
#include <memory>

#include "can.hpp"
#include "crc.hpp"
#include "database.hpp"
#include "float_encoder.hpp"
#include "latest_snapshot.hpp"
#include "logger.hpp"
#include "make_sync.hpp"
#include "message.hpp"
#include "mutex.hpp"
#include "ramfs.hpp"
#include "thread.hpp"
#include "timebase.hpp"
#include "transform.hpp"
#include "uart.hpp"

/**
 * @brief IMU 数据转发模块，订阅 IMU Topic 并通过 CAN FD（或经典 CAN）与 UART 周期发送。
 *        Module that forwards IMU data: it subscribes to the IMU Topics and sends them
 *        periodically over CAN FD (or classic CAN) and UART.
 */
class CanfdIMU
{
 public:
  /**
   * @brief CanfdIMU 配置参数。
   *        CanfdIMU configuration parameters.
   */
  struct Param
  {
    const char* accl_topic;  ///< 订阅的加速度 Topic 名称
    ///< Name of the subscribed acceleration Topic
    const char* gyro_topic;  ///< 订阅的角速度 Topic 名称
    ///< Name of the subscribed angular-velocity Topic
    const char* quat_topic;  ///< 订阅的四元数 Topic 名称
    ///< Name of the subscribed quaternion Topic
    const char* eulr_topic;  ///< 订阅的欧拉角 Topic 名称
    ///< Name of the subscribed Euler-angle Topic
    uint32_t task_stack_depth_uart;  ///< UART 发送线程栈深
    ///< Stack depth of the UART thread
    uint32_t task_stack_depth_can;  ///< CAN 发送线程栈深
    ///< Stack depth of the CAN thread
  };

  /**
   * @brief 构造 CanfdIMU：初始化配置快照、注册 Topic 回调与 RamFS 命令，创建 UART 与 CAN
   *        发送线程。
   *        Construct CanfdIMU: sanitize the config snapshot, register Topic callbacks
   *        and the RamFS command, and create the UART and CAN sending threads.
   *
   * @param can_bus 发送 IMU 数据的 FDCAN。
   *                FDCAN that sends the IMU data.
   * @param uart 发送 IMU 数据的 UART。
   *             UART that sends the IMU data.
   * @param database 保存输出配置的 Database。
   *                 Database that stores the output configuration.
   * @param ramfs 接收 `set_imu` 命令的 RamFS。
   *              RamFS that receives the `set_imu` command.
   * @param param 配置参数。
   *              Configuration parameters.
   */
  explicit CanfdIMU(LibXR::FDCAN& can_bus, LibXR::UART& uart, LibXR::Database& database,
                    LibXR::RamFS& ramfs,
                    const Param& param = {.accl_topic = "imu_accl",
                                          .gyro_topic = "imu_gyro",
                                          .quat_topic = "imu_quat",
                                          .eulr_topic = "imu_eulr",
                                          .task_stack_depth_uart = 384,
                                          .task_stack_depth_can = 384})
      : accl_topic_name_(param.accl_topic),
        gyro_topic_name_(param.gyro_topic),
        quat_topic_name_(param.quat_topic),
        eulr_topic_name_(param.eulr_topic),
        can_(std::addressof(can_bus)),
        uart_(std::addressof(uart)),
        config_(database, "canfd_imu",
                Configuration{.id = 0x30,
                              .fb_cycle = 1,
                              .canfd_enabled = false,
                              .can_enabled = true,
                              .uart_enabled = true,
                              .eulr_enabled = true,
                              .quat_enabled = false,
                              .accl_enabled = false,
                              .gyro_enabled = true}),
        cmd_file_(LibXR::RamFS::CreateFile("set_imu", CommandFunc, this)),
        sync_write_(LibXR::MakeSync(uart_->Write,
                                    std::chrono::milliseconds{UART_WRITE_TIMEOUT_MS}))
  {
    Configuration init_cfg = config_.data_;
    SanitizeConfig(init_cfg);
    config_.data_ = init_cfg;
    runtime_cfg_.store(PackConfig(init_cfg), std::memory_order_relaxed);

    RegisterTopicCallbacks();
    ramfs.Add(cmd_file_);

    thread_uart_.Create(this, ThreadUart, "canfd_imu_uart", param.task_stack_depth_uart,
                        LibXR::Thread::Priority::MEDIUM);
    thread_can_.Create(this, ThreadCan, "canfd_imu_can", param.task_stack_depth_can,
                       LibXR::Thread::Priority::MEDIUM);
  }

  /**
   * @brief RamFS 命令 `set_imu`：查看状态，设置周期与 ID，开关单项输出，并写入 Database。
   *        RamFS command `set_imu`: show the state, set the period and ID, switch single
   *        outputs, and write the Database.
   *
   * @param imu CanfdIMU 实例。
   *            CanfdIMU instance.
   * @param argc 参数个数。
   *             Argument count.
   * @param argv 参数列表。
   *             Argument list.
   * @return 0 表示命令已处理；开关名无效时返回 -1。
   *         0 when the command is handled; -1 when the switch name is invalid.
   */
  static int CommandFunc(CanfdIMU* imu, int argc, char** argv)
  {
    if (argc == 1)
    {
      const Configuration cfg = imu->GetConfigSnapshot();
      if (cfg.canfd_enabled)
      {
        LibXR::STDIO::Printf<"canfd mode\r\n">();
      }
      else if (cfg.can_enabled)
      {
        LibXR::STDIO::Printf<"can mode\r\ndata:">();
        if (cfg.accl_enabled)
        {
          LibXR::STDIO::Printf<"accl,">();
        }
        if (cfg.gyro_enabled)
        {
          LibXR::STDIO::Printf<"gyro,">();
        }
        if (cfg.quat_enabled)
        {
          LibXR::STDIO::Printf<"quat,">();
        }
        if (cfg.eulr_enabled)
        {
          LibXR::STDIO::Printf<"eulr,">();
        }
        LibXR::STDIO::Printf<"\r\n">();
      }
      else
      {
        LibXR::STDIO::Printf<"can/canfd output disabled.\r\n">();
      }

      if (cfg.uart_enabled)
      {
        LibXR::STDIO::Printf<"uart output enabled.\r\n">();
      }
      else
      {
        LibXR::STDIO::Printf<"uart output disabled.\r\n">();
      }

      LibXR::STDIO::Printf<"feedback delay:%u\r\n">(static_cast<unsigned>(cfg.fb_cycle));
      LibXR::STDIO::Printf<"id:%u\r\n\r\nUsage:\r\n">(static_cast<unsigned>(cfg.id));
      LibXR::STDIO::Printf<"\tset_delay  [time]  设置发送延时ms\r\n">();
      LibXR::STDIO::Printf<"\tset_can_id [id]    设置can id\r\n">();
      LibXR::STDIO::Printf<
          "\tenable/disable     "
          "[accl/gyro/quat/eulr/canfd/can/uart]\r\n">();
    }
    else if (argc == 3 && strcmp(argv[1], "set_delay") == 0)
    {
      int delay = 0;
      if (!ParseInt(argv[2], delay))
      {
        LibXR::STDIO::Printf<"命令错误\r\n">();
        return -1;
      }

      if (delay > 1000)
      {
        delay = 1000;
      }

      if (delay < 1)
      {
        delay = 1;
      }

      imu->CommitConfig(
          [&](Configuration& c)
          {
            c.fb_cycle = static_cast<uint32_t>(delay);
            return true;
          });
      LibXR::STDIO::Printf<"delay:%d\r\n">(delay);
    }
    else if (argc == 3 &&
             (strcmp(argv[1], "enable") == 0 || strcmp(argv[1], "disable") == 0))
    {
      const bool en = (strcmp(argv[1], "enable") == 0);
      if (!imu->CommitConfig(
              [&](Configuration& c)
              {
                if (strcmp(argv[2], "accl") == 0)
                  c.accl_enabled = en;
                else if (strcmp(argv[2], "gyro") == 0)
                  c.gyro_enabled = en;
                else if (strcmp(argv[2], "quat") == 0)
                  c.quat_enabled = en;
                else if (strcmp(argv[2], "eulr") == 0)
                  c.eulr_enabled = en;
                else if (strcmp(argv[2], "canfd") == 0)
                {
                  c.canfd_enabled = en;
                  if (en) c.can_enabled = true;
                }
                else if (strcmp(argv[2], "can") == 0)
                {
                  c.can_enabled = en;
                  if (en) c.canfd_enabled = false;
                }
                else if (strcmp(argv[2], "uart") == 0)
                  c.uart_enabled = en;
                else
                  return false;
                return true;
              }))
      {
        LibXR::STDIO::Printf<"命令错误\r\n">();
        return -1;
      }
    }
    else if (argc == 3 && strcmp(argv[1], "set_can_id") == 0)
    {
      int id = 0;
      if (!ParseInt(argv[2], id))
      {
        LibXR::STDIO::Printf<"命令错误\r\n">();
        return -1;
      }

      if (id < 0 || id > 0xFF)
      {
        LibXR::STDIO::Printf<"can_id 超出范围 (0-255)\r\n">();
        return -1;
      }

      imu->CommitConfig(
          [&](Configuration& c)
          {
            c.id = static_cast<uint32_t>(id);
            return true;
          });
      LibXR::STDIO::Printf<"can_id:%d\r\n">(id);
    }
    else
    {
      LibXR::STDIO::Printf<"命令错误\r\n">();
    }

    return 0;
  }

 private:
  /**
   * @brief 解析十进制整数；整个字符串必须是合法数字且不溢出 int。
   *        Parse a decimal integer; the whole string must be a valid number that fits in
   *        int.
   *
   * @param text 输入字符串。
   *             Input string.
   * @param value 解析结果。
   *              Parsed value.
   * @return 解析成功返回 true。
   *         True if parsing succeeded.
   */
  static bool ParseInt(const char* text, int& value)
  {
    if (text == nullptr || text[0] == '\0')
    {
      return false;
    }
    char* end = nullptr;
    errno = 0;
    const long parsed = std::strtol(text, &end, 10);
    if (errno == ERANGE || end == text || *end != '\0' || parsed < INT_MIN ||
        parsed > INT_MAX)
    {
      return false;
    }
    value = static_cast<int>(parsed);
    return true;
  }

  const char* accl_topic_name_;
  const char* gyro_topic_name_;
  const char* quat_topic_name_;
  const char* eulr_topic_name_;

  struct __attribute__((packed)) Configuration
  {
    uint32_t id;
    uint32_t fb_cycle;
    bool canfd_enabled;
    bool can_enabled;
    bool uart_enabled;
    bool eulr_enabled;
    bool quat_enabled;
    bool accl_enabled;
    bool gyro_enabled;
  };

  struct __attribute__((packed)) Data
  {
    uint8_t prefix = 0xA5;
    uint8_t id = 0x30;  // Default ID
    uint32_t time = 0;
    float quat[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    float gyro[3] = {0.0f};
    float accl[3] = {0.0f};
    float eulr[3] = {0.0f};
    uint8_t crc8 = 0;
  };

  struct __attribute__((packed)) DataCanfd
  {
    uint32_t time = 0;
    float quat[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    float gyro[3] = {0.0f};
    float accl[3] = {0.0f};
    float eulr[3] = {0.0f};
  };

  union CanData3
  {
    struct __attribute__((packed))
    {
      int32_t data1 : 21;
      int32_t data2 : 21;
      int32_t data3 : 21;
      int32_t res : 1;
    };

    struct __attribute__((packed))
    {
      uint32_t data1_unsigned : 21;
      uint32_t data2_unsigned : 21;
      uint32_t data3_unsigned : 21;
      uint32_t res_unsigned : 1;
    };
  };

  struct __attribute__((packed)) CanData4
  {
    union
    {
      int16_t data[4];
      uint16_t data_unsigned[4];
    };
  };

  enum class CanPackID : uint32_t
  {
    ACCL = 0,
    GYRO = 1,
    EULR = 3,
    QUAT = 4
  };

  LibXR::FDCAN* can_;
  LibXR::UART* uart_;
  LibXR::Database::Key<Configuration> config_;
  std::atomic<uint32_t> runtime_cfg_{0U};

  LibXR::RamFS::File cmd_file_;

  static constexpr uint32_t DEFAULT_CAN_ID = 0x30U;
  static constexpr uint32_t MIN_FB_CYCLE_MS = 1U;
  static constexpr uint32_t MAX_FB_CYCLE_MS = 1000U;
  static constexpr uint32_t UART_WRITE_TIMEOUT_MS = 5U;
  static constexpr uint32_t CAN_WARN_INTERVAL_MS = 1000U;
  static constexpr float PI_F = 3.14159265358979323846f;

  static constexpr uint32_t CFG_ID_MASK = 0xFFU;
  static constexpr uint32_t CFG_FB_SHIFT = 8U;
  static constexpr uint32_t CFG_FB_MASK = 0xFFFFU;
  static constexpr uint32_t CFG_CAN_BIT = 1U << 24U;
  static constexpr uint32_t CFG_UART_BIT = 1U << 25U;
  static constexpr uint32_t CFG_EULR_BIT = 1U << 26U;
  static constexpr uint32_t CFG_QUAT_BIT = 1U << 27U;
  static constexpr uint32_t CFG_ACCL_BIT = 1U << 28U;
  static constexpr uint32_t CFG_GYRO_BIT = 1U << 29U;
  static constexpr uint32_t CFG_CANFD_BIT = 1U << 30U;

  LibXR::Thread thread_uart_;
  LibXR::Thread thread_can_;
  LibXR::SyncTimed<&LibXR::UART::Write> sync_write_;
  LibXR::Mutex cfg_mutex_;
  uint32_t can_tx_fail_count_ = 0U;
  uint32_t last_can_warn_ms_ = 0U;

  struct Vector3Sample
  {
    float data[3];
  };

  struct QuaternionSample
  {
    float data[4];
  };

  /// 每个消费线程独占一份 SPSC 最新值邮箱，彻底解耦 UART 与 CAN 发送线程
  /// One SPSC latest-value mailbox per consumer thread to decouple UART and CAN threads
  struct ImuMailbox
  {
    LibXR::LatestSnapshot<Vector3Sample> accl{{0.0f, 0.0f, 0.0f}};
    LibXR::LatestSnapshot<Vector3Sample> gyro{{0.0f, 0.0f, 0.0f}};
    LibXR::LatestSnapshot<QuaternionSample> quat{{1.0f, 0.0f, 0.0f, 0.0f}};
    LibXR::LatestSnapshot<Vector3Sample> eulr{{0.0f, 0.0f, 0.0f}};

    void Load(Eigen::Matrix<float, 3, 1>& accl_out, Eigen::Matrix<float, 3, 1>& gyro_out,
              LibXR::Quaternion<float>& quat_out, LibXR::EulerAngle<float>& eulr_out)
    {
      Vector3Sample v{};
      QuaternionSample q{};
      (void)accl.LoadLatest(v);
      accl_out = {v.data[0], v.data[1], v.data[2]};
      (void)gyro.LoadLatest(v);
      gyro_out = {v.data[0], v.data[1], v.data[2]};
      (void)quat.LoadLatest(q);
      quat_out = LibXR::Quaternion<float>(q.data);
      (void)eulr.LoadLatest(v);
      eulr_out = LibXR::EulerAngle<float>(v.data);
    }
  };

  ImuMailbox uart_mailbox_;
  ImuMailbox can_mailbox_;

  LibXR::Topic::Callback accl_callback_;
  LibXR::Topic::Callback gyro_callback_;
  LibXR::Topic::Callback quat_callback_;
  LibXR::Topic::Callback eulr_callback_;

  static constexpr void SanitizeConfig(Configuration& c)
  {
    if (c.fb_cycle < MIN_FB_CYCLE_MS)
    {
      c.fb_cycle = MIN_FB_CYCLE_MS;
    }
    else if (c.fb_cycle > MAX_FB_CYCLE_MS)
    {
      c.fb_cycle = MAX_FB_CYCLE_MS;
    }
    if (c.id > CFG_ID_MASK)
    {
      c.id = DEFAULT_CAN_ID;
    }
  }

  static constexpr uint32_t PackConfig(const Configuration& c)
  {
    return (c.id & CFG_ID_MASK) | ((c.fb_cycle & CFG_FB_MASK) << CFG_FB_SHIFT) |
           (c.can_enabled ? CFG_CAN_BIT : 0U) | (c.uart_enabled ? CFG_UART_BIT : 0U) |
           (c.eulr_enabled ? CFG_EULR_BIT : 0U) | (c.quat_enabled ? CFG_QUAT_BIT : 0U) |
           (c.accl_enabled ? CFG_ACCL_BIT : 0U) | (c.gyro_enabled ? CFG_GYRO_BIT : 0U) |
           (c.canfd_enabled ? CFG_CANFD_BIT : 0U);
  }

  static constexpr Configuration UnpackConfig(uint32_t raw)
  {
    return Configuration{.id = raw & CFG_ID_MASK,
                         .fb_cycle = (raw >> CFG_FB_SHIFT) & CFG_FB_MASK,
                         .canfd_enabled = (raw & CFG_CANFD_BIT) != 0U,
                         .can_enabled = (raw & CFG_CAN_BIT) != 0U,
                         .uart_enabled = (raw & CFG_UART_BIT) != 0U,
                         .eulr_enabled = (raw & CFG_EULR_BIT) != 0U,
                         .quat_enabled = (raw & CFG_QUAT_BIT) != 0U,
                         .accl_enabled = (raw & CFG_ACCL_BIT) != 0U,
                         .gyro_enabled = (raw & CFG_GYRO_BIT) != 0U};
  }

  Configuration GetConfigSnapshot() const
  {
    return UnpackConfig(runtime_cfg_.load(std::memory_order_relaxed));
  }

  template <typename Fn>
  bool CommitConfig(Fn&& fn)
  {
    LibXR::Mutex::LockGuard lock(cfg_mutex_);
    Configuration cfg = UnpackConfig(runtime_cfg_.load(std::memory_order_relaxed));
    if (!fn(cfg)) return false;
    SanitizeConfig(cfg);
    runtime_cfg_.store(PackConfig(cfg), std::memory_order_relaxed);
    const auto ec = config_.Set(cfg);
    if (ec != LibXR::ErrorCode::OK)
    {
      XR_LOG_WARN("CanfdIMU: config save failed (ec=%d).", static_cast<int>(ec));
    }
    return true;
  }

  void RegisterTopicCallbacks()
  {
    auto accl_topic =
        LibXR::Topic::CreateTopic<Eigen::Matrix<float, 3, 1>>(accl_topic_name_);
    auto gyro_topic =
        LibXR::Topic::CreateTopic<Eigen::Matrix<float, 3, 1>>(gyro_topic_name_);
    auto quat_topic =
        LibXR::Topic::CreateTopic<LibXR::Quaternion<float>>(quat_topic_name_);
    auto eulr_topic =
        LibXR::Topic::CreateTopic<LibXR::EulerAngle<float>>(eulr_topic_name_);

    accl_callback_ = LibXR::Topic::Callback::Create(OnAcclTopic, this);
    gyro_callback_ = LibXR::Topic::Callback::Create(OnGyroTopic, this);
    quat_callback_ = LibXR::Topic::Callback::Create(OnQuatTopic, this);
    eulr_callback_ = LibXR::Topic::Callback::Create(OnEulrTopic, this);

    accl_topic.RegisterCallback(accl_callback_);
    gyro_topic.RegisterCallback(gyro_callback_);
    quat_topic.RegisterCallback(quat_callback_);
    eulr_topic.RegisterCallback(eulr_callback_);
  }

  static void OnAcclTopic(bool, CanfdIMU* self, const Eigen::Matrix<float, 3, 1>& data)
  {
    const Vector3Sample sample{{data.x(), data.y(), data.z()}};
    self->uart_mailbox_.accl.Store(sample);
    self->can_mailbox_.accl.Store(sample);
  }

  static void OnGyroTopic(bool, CanfdIMU* self, const Eigen::Matrix<float, 3, 1>& data)
  {
    const Vector3Sample sample{{data.x(), data.y(), data.z()}};
    self->uart_mailbox_.gyro.Store(sample);
    self->can_mailbox_.gyro.Store(sample);
  }

  static void OnQuatTopic(bool, CanfdIMU* self, const LibXR::Quaternion<float>& data)
  {
    const QuaternionSample sample{{data.w(), data.x(), data.y(), data.z()}};
    self->uart_mailbox_.quat.Store(sample);
    self->can_mailbox_.quat.Store(sample);
  }

  static void OnEulrTopic(bool, CanfdIMU* self, const LibXR::EulerAngle<float>& data)
  {
    const Vector3Sample sample{{data.Roll(), data.Pitch(), data.Yaw()}};
    self->uart_mailbox_.eulr.Store(sample);
    self->can_mailbox_.eulr.Store(sample);
  }

  template <typename Pack>
  void SendCanPack(const Pack& pack)
  {
    const auto ec = can_->AddMessage(pack);
    if (ec == LibXR::ErrorCode::OK) return;
    ++can_tx_fail_count_;
    const uint32_t now_ms = static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds());
    if (last_can_warn_ms_ == 0U ||
        ((now_ms | 1U) - last_can_warn_ms_) >= CAN_WARN_INTERVAL_MS)
    {
      last_can_warn_ms_ = now_ms | 1U;
      XR_LOG_WARN("CanfdIMU: CAN AddMessage failed (ec=%d, count=%u).",
                  static_cast<int>(ec), static_cast<unsigned>(can_tx_fail_count_));
    }
  }

  static void ThreadUart(CanfdIMU* self)
  {
    self->uart_->SetConfig({.baudrate = 1000000,
                            .parity = LibXR::UART::Parity::NO_PARITY,
                            .data_bits = 8,
                            .stop_bits = 1});

    LibXR::Quaternion<float> quat = {1.0f, 0.0f, 0.0f, 0.0f};
    LibXR::EulerAngle<float> eulr = {0.0f, 0.0f, 0.0f};
    Eigen::Matrix<float, 3, 1> gyro = {0.0f, 0.0f, 0.0f};
    Eigen::Matrix<float, 3, 1> accl = {0.0f, 0.0f, 0.0f};
    Data send_buffer = {};
    bool uart_write_failed = false;

    auto last_waskup_time = LibXR::Timebase::GetMilliseconds();

    while (true)
    {
      const Configuration cfg = self->GetConfigSnapshot();
      if (cfg.uart_enabled)
      {
        self->uart_mailbox_.Load(accl, gyro, quat, eulr);

        send_buffer.prefix = 0xA5;
        send_buffer.id = static_cast<uint8_t>(cfg.id);
        send_buffer.time = LibXR::Timebase::GetMilliseconds();
        send_buffer.quat[0] = quat.w();
        send_buffer.quat[1] = quat.x();
        send_buffer.quat[2] = quat.y();
        send_buffer.quat[3] = quat.z();
        memcpy(send_buffer.gyro, gyro.data(), sizeof(send_buffer.gyro));
        memcpy(send_buffer.accl, accl.data(), sizeof(send_buffer.accl));
        memcpy(send_buffer.eulr, eulr.data_, sizeof(send_buffer.eulr));
        send_buffer.crc8 =
            LibXR::CRC8::Calculate(reinterpret_cast<const uint8_t*>(&send_buffer),
                                   sizeof(Data) - sizeof(uint8_t));

        if (self->sync_write_(LibXR::ConstRawData{&send_buffer, sizeof(send_buffer)}) ==
            LibXR::ErrorCode::OK)
        {
          uart_write_failed = false;
        }
        else if (!uart_write_failed)
        {
          uart_write_failed = true;
          XR_LOG_WARN("CanfdIMU: UART write failed.");
        }
      }

      LibXR::Thread::SleepUntil(last_waskup_time, cfg.fb_cycle);
    }
  }

  static void ThreadCan(CanfdIMU* self)
  {
    auto last_waskup_time = LibXR::Timebase::GetMilliseconds();

    LibXR::FDCAN::FDPack pack = {};

    LibXR::CAN::ClassicPack classic_pack = {};
    classic_pack.dlc = 8;

    CanData3* can_data3 = reinterpret_cast<CanData3*>(classic_pack.data);
    CanData4* can_data4 = reinterpret_cast<CanData4*>(classic_pack.data);

    DataCanfd send_buffer = {};

    LibXR::Quaternion<float> quat = {1.0f, 0.0f, 0.0f, 0.0f};
    LibXR::EulerAngle<float> eulr = {0.0f, 0.0f, 0.0f};
    Eigen::Matrix<float, 3, 1> gyro = {0.0f, 0.0f, 0.0f};
    Eigen::Matrix<float, 3, 1> accl = {0.0f, 0.0f, 0.0f};

    while (true)
    {
      const Configuration cfg = self->GetConfigSnapshot();
      if (cfg.canfd_enabled || cfg.can_enabled)
      {
        self->can_mailbox_.Load(accl, gyro, quat, eulr);

        if (cfg.canfd_enabled)
        {
          send_buffer.time = LibXR::Timebase::GetMilliseconds();
          send_buffer.quat[0] = quat.w();
          send_buffer.quat[1] = quat.x();
          send_buffer.quat[2] = quat.y();
          send_buffer.quat[3] = quat.z();
          memcpy(send_buffer.gyro, gyro.data(), sizeof(send_buffer.gyro));
          memcpy(send_buffer.accl, accl.data(), sizeof(send_buffer.accl));
          memcpy(send_buffer.eulr, eulr.data_, sizeof(send_buffer.eulr));

          memcpy(pack.data, &send_buffer, sizeof(send_buffer));
          pack.type = LibXR::CAN::Type::STANDARD;
          pack.id = cfg.id;
          pack.len = sizeof(send_buffer);

          self->SendCanPack(pack);
        }
        else if (cfg.can_enabled)
        {
          classic_pack.type = LibXR::CAN::Type::STANDARD;

          using Encoder21 = LibXR::FloatEncoder<21>;

          if (cfg.gyro_enabled)
          {
            classic_pack.id = cfg.id + static_cast<uint32_t>(CanPackID::GYRO);
            Encoder21 encoder(-2000.0f * PI_F / 180.0f,
                              2000.0f * PI_F / 180.0f);  // rad/s
            can_data3->data1 = encoder.Encode(gyro.x());
            can_data3->data2 = encoder.Encode(gyro.y());
            can_data3->data3 = encoder.Encode(gyro.z());

            self->SendCanPack(classic_pack);
          }

          if (cfg.accl_enabled)
          {
            classic_pack.id = cfg.id + static_cast<uint32_t>(CanPackID::ACCL);
            Encoder21 encoder(-24.0f, 24.0f);  // ±24g
            can_data3->data1 = encoder.Encode(accl.x());
            can_data3->data2 = encoder.Encode(accl.y());
            can_data3->data3 = encoder.Encode(accl.z());

            self->SendCanPack(classic_pack);
          }

          if (cfg.eulr_enabled)
          {
            classic_pack.id = cfg.id + static_cast<uint32_t>(CanPackID::EULR);
            Encoder21 encoder(-PI_F, PI_F);  // Euler angles in rad
            can_data3->data1 = encoder.Encode(eulr.Pitch());
            can_data3->data2 = encoder.Encode(eulr.Roll());
            can_data3->data3 = encoder.Encode(eulr.Yaw());
            self->SendCanPack(classic_pack);
          }

          if (cfg.quat_enabled)
          {
            classic_pack.id = cfg.id + static_cast<uint32_t>(CanPackID::QUAT);
            constexpr float SCALE = static_cast<float>(INT16_MAX);  // int16_t scaling
            can_data4->data[0] = static_cast<int16_t>(quat.w() * SCALE);
            can_data4->data[1] = static_cast<int16_t>(quat.x() * SCALE);
            can_data4->data[2] = static_cast<int16_t>(quat.y() * SCALE);
            can_data4->data[3] = static_cast<int16_t>(quat.z() * SCALE);
            self->SendCanPack(classic_pack);
          }
        }
      }

      LibXR::Thread::SleepUntil(last_waskup_time, cfg.fb_cycle);
    }
  }
};
