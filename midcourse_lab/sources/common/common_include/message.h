#pragma once

/** @file message.h
 * @brief 与外部交互的报文定义：消息信封、下行/上行报文，以及跨模块共享的数据模型。
 */

#include <string>
#include <string_view>
#include <vector>

#include "geo_types.h"

namespace plane::model {

// 通信 topic（Zenoh key expression 不接受前导 '/'）
constexpr std::string_view topic_sendToStation = "sendToStation";
constexpr std::string_view topic_sendToPlane = "sendToPlane/{planeId}";
constexpr std::string_view topic_sendToAll = "sendToAll";
// 原生查询地址；返回对应 MessageType 的标准 Message 信封。
constexpr std::string_view topic_queryToPlane = "queryToPlane/{planeId}/{MessageType}";
// 地面站先订阅上行消息，再声明此存活标记，以触发机载信息补发。
constexpr std::string_view topic_stationLiveliness = "station/liveliness/{stationId}";

/// 消息类型。
enum class MessageType {
    GcsTarget,     ///< 地面站下发跟踪目标最新信息
    TaskInfo,      ///< 地面站下发任务
    Command,       ///< 地面站下发指令
    SystemParam,   ///< 系统参数配置
    Alert,         ///< 安全告警上报
    Ack,           ///< 接收确认
    TaskState,     ///< 任务状态上报
    VehicleState,  ///< 本机状态上报
    VehicleInfo,   ///< 机载信息上报或查询结果（追加，保留已有枚举值）
};

/// 消息体最外层包裹。
struct Message {
    std::string senderId;   ///< 发送方标识（GCS 或 planeId）
    std::string messageId;  ///< 消息唯一标识
    MessageType type;       ///< 消息类型，用于选择反序列化目标
    std::string payload;    ///< JSON 字符串，序列化由通信模块负责
};

/// 机载基础信息；视频仅传递地址，不采集、处理或转发视频。
struct VehicleInfo {
    std::string planeId;
    std::string boardIp;      ///< 任务板 IP，来自启动配置
    std::string podVideoUrl;  ///< 吊舱视频流地址，未配置时为空
    bool isSim = false;      ///< 是否为仿真飞机，使用机载现有的仿真判定结果
};

/// 图像中的目标框，原点为图像左上角。
struct BBox {
    float x = 0.0F;       ///< 左上角 x在图像中的比例位置(0~1)
    float y = 0.0F;       ///< 左上角 y在图像中的比例位置(0~1)
    float width = 0.0F;   ///< 宽在图像中的比例位置(0~1)
    float height = 0.0F;  ///< 高在图像中的比例位置(0~1)
};

/// 视觉目标（检测/跟踪输出）。
struct VisionTarget {
    std::string trackId;      ///< 检测阶段留空，跟踪阶段由系统填充
    std::string type;         ///< 目标类型
    float confidence = 0.0F;  ///< 置信度
    BBox bbox;                ///< 图像中的位置与尺寸
};

/// 地面站下发的跟踪目标最新信息。
struct GcsTarget {
    std::string trackId;         ///< 目标唯一标识
    GeoPoint geoPos;             ///< WGS84 位置
    float velocity_m_s = 0.0F;   ///< 速度（米/秒）
    float direction_deg = 0.0F;  ///< 方向（度）
};

/// 基础指令类型。
enum class CommandType {
    Arm,        ///< 解锁
    Disarm,     ///< 上锁
    Takeoff,    ///< 起飞
    Land,       ///< 降落
    RTL,        ///< 返航
    Waypoint,   ///< 航点飞行
    Route,      ///< 航线飞行
    Hover,      ///< 悬停
    StopMotor,  ///< 停桨，仅地面站人工触发
};

/// 地面站下发的指令。
struct Command {
    std::string commandId;            ///< 指令唯一标识
    CommandType type;                 ///< 指令类型
    float takeoffHeight_m = 0.0F;     ///< 起飞高度，Takeoff 使用
    std::vector<GeoPoint> waypoints;  ///< 航点列表，Waypoint/Route 使用
};

/// 系统参数，第一版仅安全高度。
struct SystemParam {
    double safeHeight_m = 0.0;  ///< 默认飞行安全高度（米）
};

/// 任务动作。
enum class TaskAction {
    Start,  ///< 开始任务
    Stop,   ///< 终止任务（含中止）
};

/// 任务类型。
enum class TaskCode {
    AntiUav,  ///< 自杀式反无任务
};

/// 从地面站下发的任务信息。
struct TaskInfo {
    std::string taskId;                     ///< 任务唯一标识
    TaskCode taskCode = TaskCode::AntiUav;  ///< 任务类型
    std::string targetTrackId;              ///< 关联的跟踪目标（可空）
    TaskAction taskAction;                  ///< 任务动作
};

/// 任务状态。
enum class TaskStatus {
    None,        ///< 无任务
    Pending,     ///< 待执行
    InProgress,  ///< 执行中
    Completed,   ///< 完成
    Aborted,     ///< 中止
    Failed,      ///< 失败
};

/// 上报给地面站的任务状态。
struct TaskState {
    std::string taskId;                    ///< 任务唯一标识
    TaskStatus status = TaskStatus::None;  ///< 任务状态
    std::string currentBehaviorTree;       ///< 当前执行的行为树
    std::string currentNode;               ///< 当前执行的节点
};

/// 上报给地面站的安全告警。
struct Alert {
    std::string type;    ///< 告警类型
    std::string detail;  ///< 告警详情
};

/// 接收确认，只表示「已收到」。
struct Ack {
    std::string ackId;  ///< 对应 Message.messageId
};

/// 发送给飞控的北东地速度指令。
struct NedVelocity {
    double north_m_s = 0.0;       ///< 北向速度（米/秒）
    double east_m_s = 0.0;        ///< 东向速度（米/秒）
    double down_m_s = 0.0;        ///< 地向速度（米/秒）
    double yaw_deg = 0.0;         ///< 偏航角（度）
    double yaw_rate_deg_s = 0.0;  ///< 偏航角速度（度/秒）
};

/// 上报给地面站、其他飞机的本机状态。
struct VehicleState {
    std::string planeId;        ///< 本机唯一标识
    GeoPoint geoPos;            ///< 本机经纬高（height 为相对高度，米）
    GeoPoint startPos;          ///< 起始位置点经纬高（height 为相对高度，米）
    float roll_deg = 0.0F;      ///< 横滚角（度）
    float pitch_deg = 0.0F;     ///< 俯仰角（度）
    float yaw_deg = 0.0F;       ///< 偏航角（度）
    float vn_m_s = 0.0F;        ///< 北向速度（米/秒）
    float ve_m_s = 0.0F;        ///< 东向速度（米/秒）
    float vd_m_s = 0.0F;        ///< 地向速度（米/秒）
    float airspeed_m_s = 0.0F;  ///< 空速（米/秒）
    float voltage_v = 0.0F;     ///< 电压（伏）
    std::string flightMode;     ///< 飞行模式
    std::string fcLinkState;    ///< 飞控连接状态

    std::string currentBehaviorTree;  ///< 当前在执行的行为树
    std::string currentNode;          ///< 当前在执行的节点

    float cameraAngle_roll_deg = 0.0F;   ///< 相机横滚角（度）
    float cameraAngle_pitch_deg = 0.0F;  ///< 相机俯仰角（度）
    float cameraAngle_yaw_deg = 0.0F;    ///< 相机偏航角（度）
};

}  // namespace plane::model
