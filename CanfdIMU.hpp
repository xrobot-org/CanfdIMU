#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: CAN FD 与 UART IMU 数据转发模块 / Module that forwards IMU data over CAN FD and UART
depends: []
=== END MANIFEST === */
// clang-format on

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
   * @brief 构造 CanfdIMU：注册 RamFS 命令，创建 UART 与 CAN 发送线程。
   *        Construct CanfdIMU: register the RamFS command and create the UART and CAN
   *        sending threads.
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
                                    std::chrono::milliseconds{kUartWriteTimeoutMs}))
  {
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
      if (imu->config_.data_.canfd_enabled)
      {
        LibXR::STDIO::Printf<"canfd mode\r\n">();
      }
      else if (imu->config_.data_.can_enabled)
      {
        LibXR::STDIO::Printf<"can mode\r\ndata:">();
        if (imu->config_.data_.accl_enabled)
        {
          LibXR::STDIO::Printf<"accl,">();
        }
        if (imu->config_.data_.gyro_enabled)
        {
          LibXR::STDIO::Printf<"gyro,">();
        }
        if (imu->config_.data_.quat_enabled)
        {
          LibXR::STDIO::Printf<"quat,">();
        }
        if (imu->config_.data_.eulr_enabled)
        {
          LibXR::STDIO::Printf<"eulr,">();
        }
        LibXR::STDIO::Printf<"\r\n">();
      }
      else
      {
        LibXR::STDIO::Printf<"can/canfd output disabled.\r\n">();
      }

      if (imu->config_.data_.uart_enabled)
      {
        LibXR::STDIO::Printf<"uart output enabled.\r\n">();
      }
      else
      {
        LibXR::STDIO::Printf<"uart output disabled.\r\n">();
      }

      LibXR::STDIO::Printf<"feedback delay:%u\r\n">(
          static_cast<unsigned>(imu->config_.data_.fb_cycle));
      LibXR::STDIO::Printf<"id:%u\r\n\r\nUsage:\r\n">(
          static_cast<unsigned>(imu->config_.data_.id));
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

      imu->config_.data_.fb_cycle = delay;

      LibXR::STDIO::Printf<"delay:%d\r\n">(delay);

      imu->config_.Set(imu->config_.data_);
    }
    else if (argc == 3 && strcmp(argv[1], "enable") == 0)
    {
      if (strcmp(argv[2], "accl") == 0)
      {
        imu->config_.data_.accl_enabled = true;
      }
      else if (strcmp(argv[2], "gyro") == 0)
      {
        imu->config_.data_.gyro_enabled = true;
      }
      else if (strcmp(argv[2], "quat") == 0)
      {
        imu->config_.data_.quat_enabled = true;
      }
      else if (strcmp(argv[2], "eulr") == 0)
      {
        imu->config_.data_.eulr_enabled = true;
      }
      else if (strcmp(argv[2], "canfd") == 0)
      {
        imu->config_.data_.canfd_enabled = true;
        if (!imu->config_.data_.can_enabled)
        {
          imu->config_.data_.can_enabled = true;
        }
      }
      else if (strcmp(argv[2], "can") == 0)
      {
        imu->config_.data_.can_enabled = true;
        if (imu->config_.data_.canfd_enabled)
        {
          imu->config_.data_.canfd_enabled = false;
        }
      }
      else if (strcmp(argv[2], "uart") == 0)
      {
        imu->config_.data_.uart_enabled = true;
      }
      else
      {
        LibXR::STDIO::Printf<"命令错误\r\n">();
        return -1;
      }

      imu->config_.Set(imu->config_.data_);
    }
    else if (argc == 3 && strcmp(argv[1], "disable") == 0)
    {
      if (strcmp(argv[2], "accl") == 0)
      {
        imu->config_.data_.accl_enabled = false;
      }
      else if (strcmp(argv[2], "gyro") == 0)
      {
        imu->config_.data_.gyro_enabled = false;
      }
      else if (strcmp(argv[2], "quat") == 0)
      {
        imu->config_.data_.quat_enabled = false;
      }
      else if (strcmp(argv[2], "eulr") == 0)
      {
        imu->config_.data_.eulr_enabled = false;
      }
      else if (strcmp(argv[2], "canfd") == 0)
      {
        imu->config_.data_.canfd_enabled = false;
      }
      else if (strcmp(argv[2], "can") == 0)
      {
        imu->config_.data_.can_enabled = false;
      }
      else if (strcmp(argv[2], "uart") == 0)
      {
        imu->config_.data_.uart_enabled = false;
      }
      else
      {
        LibXR::STDIO::Printf<"命令错误\r\n">();
        return -1;
      }

      imu->config_.Set(imu->config_.data_);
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

      imu->config_.data_.id = id;

      LibXR::STDIO::Printf<"can_id:%d\r\n">(id);

      imu->config_.Set(imu->config_.data_);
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

  LibXR::RamFS::File cmd_file_;

  static constexpr uint32_t kUartWriteTimeoutMs = 5U;
  LibXR::Thread thread_uart_;
  LibXR::Thread thread_can_;
  LibXR::SyncTimed<&LibXR::UART::Write> sync_write_;
  LibXR::Mutex data_mutex_;

  LibXR::Quaternion<float> quat_ = {1.0f, 0.0f, 0.0f, 0.0f};
  LibXR::EulerAngle<float> eulr_ = {0.0f, 0.0f, 0.0f};
  Eigen::Matrix<float, 3, 1> gyro_ = {0.0f, 0.0f, 0.0f};
  Eigen::Matrix<float, 3, 1> accl_ = {0.0f, 0.0f, 0.0f};

  static void ThreadUart(CanfdIMU* self)
  {
    self->uart_->SetConfig({.baudrate = 1000000,
                            .parity = LibXR::UART::Parity::NO_PARITY,
                            .data_bits = 8,
                            .stop_bits = 1});

    auto tp_accl =
        LibXR::Topic::CreateTopic<decltype(self->accl_)>(self->accl_topic_name_);
    auto tp_gyro =
        LibXR::Topic::CreateTopic<decltype(self->gyro_)>(self->gyro_topic_name_);
    auto tp_quat =
        LibXR::Topic::CreateTopic<decltype(self->quat_)>(self->quat_topic_name_);
    auto tp_eulr =
        LibXR::Topic::CreateTopic<decltype(self->eulr_)>(self->eulr_topic_name_);

    auto sub_accl = LibXR::Topic::ASyncSubscriber<Eigen::Matrix<float, 3, 1>>(tp_accl);
    auto sub_gyro = LibXR::Topic::ASyncSubscriber<Eigen::Matrix<float, 3, 1>>(tp_gyro);
    auto sub_quat = LibXR::Topic::ASyncSubscriber<LibXR::Quaternion<float>>(tp_quat);
    auto sub_eulr = LibXR::Topic::ASyncSubscriber<LibXR::EulerAngle<float>>(tp_eulr);

    sub_accl.StartWaiting();
    sub_gyro.StartWaiting();
    sub_quat.StartWaiting();
    sub_eulr.StartWaiting();

    LibXR::Quaternion<float> quat = {1.0f, 0.0f, 0.0f, 0.0f};
    LibXR::EulerAngle<float> eulr = {0.0f, 0.0f, 0.0f};
    Eigen::Matrix<float, 3, 1> gyro = {0.0f, 0.0f, 0.0f};
    Eigen::Matrix<float, 3, 1> accl = {0.0f, 0.0f, 0.0f};
    Data send_buffer = {};
    bool uart_write_failed = false;

    auto last_waskup_time = LibXR::Timebase::GetMilliseconds();

    while (true)
    {
      bool updated = false;
      if (sub_accl.Available())
      {
        accl = sub_accl.GetData();
        sub_accl.StartWaiting();
        updated = true;
      }

      if (sub_gyro.Available())
      {
        gyro = sub_gyro.GetData();
        sub_gyro.StartWaiting();
        updated = true;
      }

      if (sub_quat.Available())
      {
        quat = sub_quat.GetData();
        sub_quat.StartWaiting();
        updated = true;
      }

      if (sub_eulr.Available())
      {
        eulr = sub_eulr.GetData();
        sub_eulr.StartWaiting();
        updated = true;
      }

      if (updated)
      {
        LibXR::Mutex::LockGuard lock(self->data_mutex_);
        self->accl_ = accl;
        self->gyro_ = gyro;
        self->quat_ = quat;
        self->eulr_ = eulr;
      }

      if (self->config_.data_.uart_enabled)
      {
        send_buffer.prefix = 0xA5;
        send_buffer.id = self->config_.data_.id;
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

      LibXR::Thread::SleepUntil(last_waskup_time, self->config_.data_.fb_cycle);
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

    while (true)
    {
      if (self->config_.data_.canfd_enabled || self->config_.data_.can_enabled)
      {
        LibXR::Quaternion<float> quat;
        LibXR::EulerAngle<float> eulr;
        Eigen::Matrix<float, 3, 1> gyro;
        Eigen::Matrix<float, 3, 1> accl;
        {
          LibXR::Mutex::LockGuard lock(self->data_mutex_);
          quat = self->quat_;
          eulr = self->eulr_;
          gyro = self->gyro_;
          accl = self->accl_;
        }

        if (self->config_.data_.canfd_enabled)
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
          pack.id = self->config_.data_.id;
          pack.len = sizeof(send_buffer);

          self->can_->AddMessage(pack);
        }
        else if (self->config_.data_.can_enabled)
        {
          classic_pack.type = LibXR::CAN::Type::STANDARD;

          using Encoder21 = LibXR::FloatEncoder<21>;

          if (self->config_.data_.gyro_enabled)
          {
            classic_pack.id =
                self->config_.data_.id + static_cast<uint32_t>(CanPackID::GYRO);
            Encoder21 encoder(-2000.0f * M_PI / 180.0f,
                              2000.0f * M_PI / 180.0f);  // rad/s
            can_data3->data1 = encoder.Encode(gyro.x());
            can_data3->data2 = encoder.Encode(gyro.y());
            can_data3->data3 = encoder.Encode(gyro.z());

            self->can_->AddMessage(classic_pack);
          }

          if (self->config_.data_.accl_enabled)
          {
            classic_pack.id =
                self->config_.data_.id + static_cast<uint32_t>(CanPackID::ACCL);
            Encoder21 encoder(-24.0f, 24.0f);  // ±24g
            can_data3->data1 = encoder.Encode(accl.x());
            can_data3->data2 = encoder.Encode(accl.y());
            can_data3->data3 = encoder.Encode(accl.z());

            self->can_->AddMessage(classic_pack);
          }

          if (self->config_.data_.eulr_enabled)
          {
            classic_pack.id =
                self->config_.data_.id + static_cast<uint32_t>(CanPackID::EULR);
            Encoder21 encoder(-M_PI, M_PI);  // Euler angles in rad
            can_data3->data1 = encoder.Encode(eulr.Pitch());
            can_data3->data2 = encoder.Encode(eulr.Roll());
            can_data3->data3 = encoder.Encode(eulr.Yaw());
            self->can_->AddMessage(classic_pack);
          }

          if (self->config_.data_.quat_enabled)
          {
            classic_pack.id =
                self->config_.data_.id + static_cast<uint32_t>(CanPackID::QUAT);
            constexpr float SCALE = static_cast<float>(INT16_MAX);  // int16_t scaling
            can_data4->data[0] = static_cast<int16_t>(quat.w() * SCALE);
            can_data4->data[1] = static_cast<int16_t>(quat.x() * SCALE);
            can_data4->data[2] = static_cast<int16_t>(quat.y() * SCALE);
            can_data4->data[3] = static_cast<int16_t>(quat.z() * SCALE);
            self->can_->AddMessage(classic_pack);
          }
        }
      }

      LibXR::Thread::SleepUntil(last_waskup_time, self->config_.data_.fb_cycle);
    }
  }
};
