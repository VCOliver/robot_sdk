/**
 * @file ros2_transport.cpp
 * @brief Production ROS 2 transport adapter implementation (hidden behind PIMPL).
 *
 * Compatible with both ROS 2 Foxy (Ubuntu 20.04) and ROS 2 Jazzy (Ubuntu 24.04).
 */

#include <robot_sdk/ros2_native.hpp>
#include <robot_sdk/transport.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <future>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>

#if defined(ROBOT_SDK_HAS_LIMO_MSGS) && ROBOT_SDK_HAS_LIMO_MSGS
#include <limo_msgs/msg/limo_status.hpp>
#endif

#if defined(ROBOT_SDK_HAS_MYCOBOT_INTERFACES) && ROBOT_SDK_HAS_MYCOBOT_INTERFACES
#include <mycobot_interfaces/srv/get_angles.hpp>
#include <mycobot_interfaces/srv/get_coords.hpp>
#include <mycobot_interfaces/srv/gripper_status.hpp>
#include <mycobot_interfaces/srv/set_angles.hpp>
#include <mycobot_interfaces/srv/set_coords.hpp>
#endif

namespace robot_sdk {

namespace {

// -----------------------------------------------------------------------------
// Dual ROS 2 Foxy / Jazzy InitOptions compatibility (SFINAE)
// -----------------------------------------------------------------------------

template <typename T, typename = void>
struct HasShutdownOnSignal : std::false_type {};

template <typename T>
struct HasShutdownOnSignal<T, std::void_t<decltype(std::declval<T&>().shutdown_on_signal)>>
    : std::true_type {};

template <typename T, typename = void>
struct HasShutdownOnSigint : std::false_type {};

template <typename T>
struct HasShutdownOnSigint<T, std::void_t<decltype(std::declval<T&>().shutdown_on_sigint)>>
    : std::true_type {};

template <typename InitOpts>
void disableRclcppSignalShutdown(InitOpts& opts) {
    if constexpr (HasShutdownOnSignal<InitOpts>::value) {
        opts.shutdown_on_signal = false;
    } else if constexpr (HasShutdownOnSigint<InitOpts>::value) {
        opts.shutdown_on_sigint = false;
    }
}

// -----------------------------------------------------------------------------
// POSIX SIGINT / SIGTERM handling (async-signal-safe)
// -----------------------------------------------------------------------------

volatile std::sig_atomic_t g_signal_received = 0;
std::mutex g_sigaction_mutex;
int g_sigaction_refcount = 0;
struct sigaction g_prev_sigint {};
struct sigaction g_prev_sigterm {};

extern "C" void robotSdkPosixSignalHandler(int signum) {
    g_signal_received = signum;
}

void installPosixSignalHandlers() {
    std::lock_guard<std::mutex> lock(g_sigaction_mutex);
    if (g_sigaction_refcount == 0) {
        g_signal_received = 0;
        struct sigaction sa {};
        sa.sa_handler = &robotSdkPosixSignalHandler;
        sigemptyset(&sa.sa_mask);
        sa.sa_flags = 0;
        sigaction(SIGINT, &sa, &g_prev_sigint);
        sigaction(SIGTERM, &sa, &g_prev_sigterm);
    }
    ++g_sigaction_refcount;
}

void uninstallPosixSignalHandlers() {
    std::lock_guard<std::mutex> lock(g_sigaction_mutex);
    if (g_sigaction_refcount > 0 && --g_sigaction_refcount == 0) {
        sigaction(SIGINT, &g_prev_sigint, nullptr);
        sigaction(SIGTERM, &g_prev_sigterm, nullptr);
    }
}

// -----------------------------------------------------------------------------
// ROS 2 -> robot_sdk message conversion helpers
// -----------------------------------------------------------------------------

inline double toTimestampSec(const builtin_interfaces::msg::Time& stamp) {
    return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
}

Odometry fromRosMsg(const nav_msgs::msg::Odometry& msg) {
    Odometry out;
    out.timestamp_sec = toTimestampSec(msg.header.stamp);
    out.frame_id = msg.header.frame_id;
    out.child_frame_id = msg.child_frame_id;
    out.pose.position = Vec3{
        msg.pose.pose.position.x,
        msg.pose.pose.position.y,
        msg.pose.pose.position.z};
    out.pose.orientation = Quaternion{
        msg.pose.pose.orientation.x,
        msg.pose.pose.orientation.y,
        msg.pose.pose.orientation.z,
        msg.pose.pose.orientation.w};
    out.twist.linear = Vec3{
        msg.twist.twist.linear.x,
        msg.twist.twist.linear.y,
        msg.twist.twist.linear.z};
    out.twist.angular = Vec3{
        msg.twist.twist.angular.x,
        msg.twist.twist.angular.y,
        msg.twist.twist.angular.z};
    return out;
}

LaserScan fromRosMsg(const sensor_msgs::msg::LaserScan& msg) {
    LaserScan out;
    out.timestamp_sec = toTimestampSec(msg.header.stamp);
    out.frame_id = msg.header.frame_id;
    out.angle_min = msg.angle_min;
    out.angle_max = msg.angle_max;
    out.angle_increment = msg.angle_increment;
    out.time_increment = msg.time_increment;
    out.scan_time = msg.scan_time;
    out.range_min = msg.range_min;
    out.range_max = msg.range_max;
    out.ranges = msg.ranges;
    out.intensities = msg.intensities;
    return out;
}

ImuData fromRosMsg(const sensor_msgs::msg::Imu& msg) {
    ImuData out;
    out.timestamp_sec = toTimestampSec(msg.header.stamp);
    out.frame_id = msg.header.frame_id;
    out.orientation = Quaternion{
        msg.orientation.x,
        msg.orientation.y,
        msg.orientation.z,
        msg.orientation.w};
    out.angular_velocity = Vec3{
        msg.angular_velocity.x,
        msg.angular_velocity.y,
        msg.angular_velocity.z};
    out.linear_acceleration = Vec3{
        msg.linear_acceleration.x,
        msg.linear_acceleration.y,
        msg.linear_acceleration.z};
    return out;
}

ImageData fromRosMsg(const sensor_msgs::msg::Image& msg) {
    ImageData out;
    out.timestamp_sec = toTimestampSec(msg.header.stamp);
    out.frame_id = msg.header.frame_id;
    out.width = msg.width;
    out.height = msg.height;
    out.step = msg.step;
    out.encoding = msg.encoding;
    out.is_bigendian = (msg.is_bigendian != 0);
    out.data = msg.data;
    return out;
}

JointState fromRosMsg(const sensor_msgs::msg::JointState& msg) {
    JointState out;
    out.timestamp_sec = toTimestampSec(msg.header.stamp);
    out.names = msg.name;
    out.positions = msg.position;
    out.velocities = msg.velocity;
    out.efforts = msg.effort;
    return out;
}

} // namespace

// -----------------------------------------------------------------------------
// Ros2Transport::Impl (PIMPL)
// -----------------------------------------------------------------------------

struct Ros2Transport::Impl {
    struct SubEntry {
        rclcpp::SubscriptionBase::SharedPtr subscription;
        std::shared_ptr<std::atomic<bool>> active;
    };

    // Shared ownership guarantees SubscriptionHandle::reset() stays safe even if
    // a handle outlives the Ros2Transport instance.
    struct SubscriptionStore {
        std::mutex mutex;
        bool alive = true;
        SubscriptionId next_id = 1;
        std::unordered_map<SubscriptionId, SubEntry> subs;
    };

    explicit Impl(const Ros2TransportOptions& options)
        : options_(options),
          sub_store_(std::make_shared<SubscriptionStore>()) {
        if (!rclcpp::ok()) {
            rclcpp::InitOptions init_opts;
            if (options_.install_signal_handlers) {
                disableRclcppSignalShutdown(init_opts);
            }
            rclcpp::init(0, nullptr, init_opts);
            we_initialized_rclcpp_ = true;
        }

        node_ = std::make_shared<rclcpp::Node>(options_.node_name, options_.node_namespace);
        executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
        executor_->add_node(node_);

        if (options_.install_signal_handlers) {
            // Install after rclcpp::init() so our POSIX handler takes precedence.
            installPosixSignalHandlers();
            installed_signals_ = true;
        }

        spin_thread_ = std::thread([this]() {
            try {
                executor_->spin();
            } catch (const std::exception&) {
                // Exit cleanly if ROS context is torn down externally.
            }
        });

        if (options_.install_signal_handlers) {
            signal_thread_ = std::thread([this]() { watchSignals(); });
        }
    }

    ~Impl() {
        shutdown();
    }

    rclcpp::Node::SharedPtr node() const {
        std::lock_guard<std::mutex> lock(pub_mutex_);
        return node_;
    }

    template <typename MsgT>
    typename rclcpp::Publisher<MsgT>::SharedPtr getOrCreatePublisher(
        std::unordered_map<std::string, typename rclcpp::Publisher<MsgT>::SharedPtr>& cache,
        const std::string& topic,
        rclcpp::Time* stamp_out = nullptr) {
        std::lock_guard<std::mutex> lock(pub_mutex_);
        if (!node_ || !rclcpp::ok()) {
            return nullptr;
        }
        if (stamp_out != nullptr) {
            *stamp_out = node_->now();
        }
        auto it = cache.find(topic);
        if (it != cache.end()) {
            return it->second;
        }
        auto pub = node_->create_publisher<MsgT>(topic, rclcpp::QoS(10));
        cache.emplace(topic, pub);
        return pub;
    }

    template <typename MsgT, typename FillFn>
    void publish(
        std::unordered_map<std::string, typename rclcpp::Publisher<MsgT>::SharedPtr>& cache,
        const std::string& topic,
        FillFn&& fill_msg) {
        auto pub = getOrCreatePublisher<MsgT>(cache, topic);
        if (pub) {
            MsgT msg;
            fill_msg(msg);
            pub->publish(msg);
        }
    }

    void publishJointState(const std::string& topic, const JointState& msg) {
        rclcpp::Time stamp(0, 0, RCL_ROS_TIME);
        auto pub = getOrCreatePublisher<sensor_msgs::msg::JointState>(joint_state_pubs_, topic, &stamp);
        if (pub) {
            sensor_msgs::msg::JointState ros_msg;
            ros_msg.header.stamp = stamp;
            ros_msg.name = msg.names;
            ros_msg.position = msg.positions;
            ros_msg.velocity = msg.velocities;
            ros_msg.effort = msg.efforts;
            pub->publish(ros_msg);
        }
    }

#if defined(ROBOT_SDK_HAS_MYCOBOT_INTERFACES) && ROBOT_SDK_HAS_MYCOBOT_INTERFACES
    template <typename SrvT>
    typename rclcpp::Client<SrvT>::SharedPtr getOrCreateClient(
        std::unordered_map<std::string, typename rclcpp::Client<SrvT>::SharedPtr>& cache,
        const std::string& service) {
        std::lock_guard<std::mutex> lock(pub_mutex_);
        if (!node_ || !rclcpp::ok() || shutdown_requested_.load(std::memory_order_acquire)) {
            return nullptr;
        }
        auto it = cache.find(service);
        if (it != cache.end()) {
            return it->second;
        }
        auto client = node_->create_client<SrvT>(service);
        cache.emplace(service, client);
        return client;
    }

    template <typename SrvT>
    typename SrvT::Response::SharedPtr callService(
        std::unordered_map<std::string, typename rclcpp::Client<SrvT>::SharedPtr>& cache,
        const std::string& service,
        const typename SrvT::Request::SharedPtr& req,
        double timeout_sec) {
        if (service.empty() || !req || !std::isfinite(timeout_sec)) {
            return nullptr;
        }
        auto client = getOrCreateClient<SrvT>(cache, service);
        if (!client) {
            return nullptr;
        }

        const auto budget = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(std::max(0.0, timeout_sec)));
        const auto deadline = std::chrono::steady_clock::now() + budget;

        while (!client->wait_for_service(std::chrono::milliseconds(50))) {
            if (!rclcpp::ok() || shutdown_requested_.load(std::memory_order_acquire)) {
                return nullptr;
            }
            if (std::chrono::steady_clock::now() >= deadline) {
                return nullptr;
            }
        }

        auto fut = client->async_send_request(req);
        while (true) {
            if (!rclcpp::ok() || shutdown_requested_.load(std::memory_order_acquire)) {
                return nullptr;
            }
            const auto now = std::chrono::steady_clock::now();
            if (now >= deadline) {
                if (fut.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready) {
                    return fut.get();
                }
                return nullptr;
            }
            const auto slice = std::min(
                deadline - now,
                std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                    std::chrono::milliseconds(50)));
            if (fut.wait_for(slice) == std::future_status::ready) {
                return fut.get();
            }
        }
    }

    bool callArmSetCoords(
        const std::string& service,
        const ArmCoords& coords,
        int speed,
        ArmMoveMode mode,
        double timeout_sec) {
        auto req = std::make_shared<mycobot_interfaces::srv::SetCoords::Request>();
        req->x = static_cast<float>(coords.x);
        req->y = static_cast<float>(coords.y);
        req->z = static_cast<float>(coords.z);
        req->rx = static_cast<float>(coords.rx);
        req->ry = static_cast<float>(coords.ry);
        req->rz = static_cast<float>(coords.rz);
        req->speed = static_cast<int8_t>(std::clamp(speed, 1, 100));
        req->model = static_cast<int8_t>(mode == ArmMoveMode::Linear ? 1 : 0);

        auto resp = callService<mycobot_interfaces::srv::SetCoords>(
            set_coords_clients_, service, req, timeout_sec);
        return resp && resp->flag;
    }

    std::optional<ArmCoords> callArmGetCoords(
        const std::string& service,
        double timeout_sec) {
        auto req = std::make_shared<mycobot_interfaces::srv::GetCoords::Request>();
        auto resp = callService<mycobot_interfaces::srv::GetCoords>(
            get_coords_clients_, service, req, timeout_sec);
        if (!resp) {
            return std::nullopt;
        }
        if (!std::isfinite(resp->x) || !std::isfinite(resp->y) || !std::isfinite(resp->z) ||
            !std::isfinite(resp->rx) || !std::isfinite(resp->ry) || !std::isfinite(resp->rz)) {
            return std::nullopt;
        }
        return ArmCoords{
            static_cast<double>(resp->x),
            static_cast<double>(resp->y),
            static_cast<double>(resp->z),
            static_cast<double>(resp->rx),
            static_cast<double>(resp->ry),
            static_cast<double>(resp->rz)
        };
    }

    bool callArmSetAngles(
        const std::string& service,
        const std::array<double, 6>& angles_deg,
        int speed,
        double timeout_sec) {
        auto req = std::make_shared<mycobot_interfaces::srv::SetAngles::Request>();
        req->joint_1 = static_cast<float>(angles_deg[0]);
        req->joint_2 = static_cast<float>(angles_deg[1]);
        req->joint_3 = static_cast<float>(angles_deg[2]);
        req->joint_4 = static_cast<float>(angles_deg[3]);
        req->joint_5 = static_cast<float>(angles_deg[4]);
        req->joint_6 = static_cast<float>(angles_deg[5]);
        req->speed = static_cast<int8_t>(std::clamp(speed, 1, 100));

        auto resp = callService<mycobot_interfaces::srv::SetAngles>(
            set_angles_clients_, service, req, timeout_sec);
        return resp && resp->flag;
    }

    std::optional<std::array<double, 6>> callArmGetAngles(
        const std::string& service,
        double timeout_sec) {
        auto req = std::make_shared<mycobot_interfaces::srv::GetAngles::Request>();
        auto resp = callService<mycobot_interfaces::srv::GetAngles>(
            get_angles_clients_, service, req, timeout_sec);
        if (!resp) {
            return std::nullopt;
        }
        if (!std::isfinite(resp->joint_1) || !std::isfinite(resp->joint_2) ||
            !std::isfinite(resp->joint_3) || !std::isfinite(resp->joint_4) ||
            !std::isfinite(resp->joint_5) || !std::isfinite(resp->joint_6)) {
            return std::nullopt;
        }
        return std::array<double, 6>{
            static_cast<double>(resp->joint_1),
            static_cast<double>(resp->joint_2),
            static_cast<double>(resp->joint_3),
            static_cast<double>(resp->joint_4),
            static_cast<double>(resp->joint_5),
            static_cast<double>(resp->joint_6)
        };
    }

    bool callArmSetGripper(
        const std::string& service,
        bool open,
        double timeout_sec) {
        auto req = std::make_shared<mycobot_interfaces::srv::GripperStatus::Request>();
        req->status = open;
        auto resp = callService<mycobot_interfaces::srv::GripperStatus>(
            set_gripper_clients_, service, req, timeout_sec);
        return resp && resp->flag;
    }
#endif

    SubscriptionHandle registerSub(
        const std::shared_ptr<SubscriptionStore>& store,
        SubscriptionId id,
        rclcpp::SubscriptionBase::SharedPtr ros_sub,
        std::shared_ptr<std::atomic<bool>> active) {
        store->subs.emplace(id, SubEntry{std::move(ros_sub), std::move(active)});
        return SubscriptionHandle(id, [store, id]() {
            std::lock_guard<std::mutex> inner_lock(store->mutex);
            if (!store->alive) {
                return;
            }
            auto it = store->subs.find(id);
            if (it != store->subs.end()) {
                if (it->second.active) {
                    it->second.active->store(false, std::memory_order_release);
                }
                store->subs.erase(it);
            }
        });
    }

    template <typename RosMsgT, typename SdkType>
    SubscriptionHandle subscribe(
        const std::string& topic,
        const rclcpp::QoS& qos,
        std::function<void(const SdkType&)> callback) {
        std::shared_ptr<std::atomic<bool>> active = std::make_shared<std::atomic<bool>>(true);
        auto store = sub_store_;

        std::lock_guard<std::mutex> lock(store->mutex);
        if (!store->alive || !node_ || !rclcpp::ok()) {
            return SubscriptionHandle{};
        }

        const SubscriptionId id = store->next_id++;
        auto ros_sub = node_->create_subscription<RosMsgT>(
            topic,
            qos,
            [active, cb = std::move(callback)](const typename RosMsgT::SharedPtr msg) {
                if (!msg || !active->load(std::memory_order_acquire) || !cb) {
                    return;
                }
                cb(fromRosMsg(*msg));
            });

        return registerSub(store, id, std::move(ros_sub), std::move(active));
    }

    SubscriptionHandle subscribeScalar(
        const std::string& topic,
        std::function<void(double)> callback) {
        std::shared_ptr<std::atomic<bool>> active = std::make_shared<std::atomic<bool>>(true);
        auto store = sub_store_;

        std::lock_guard<std::mutex> lock(store->mutex);
        if (!store->alive || !node_ || !rclcpp::ok()) {
            return SubscriptionHandle{};
        }

        const SubscriptionId id = store->next_id++;
        auto ros_sub = node_->create_subscription<std_msgs::msg::Float64>(
            topic,
            rclcpp::QoS(10),
            [active, cb = std::move(callback)](const std_msgs::msg::Float64::SharedPtr msg) {
                if (!msg || !active->load(std::memory_order_acquire) || !cb) {
                    return;
                }
                cb(msg->data);
            });

        return registerSub(store, id, std::move(ros_sub), std::move(active));
    }

    SubscriptionHandle subscribeLimoMotionMode(
        const std::string& topic,
        std::function<void(KinematicsType)> callback) {
#if defined(ROBOT_SDK_HAS_LIMO_MSGS) && ROBOT_SDK_HAS_LIMO_MSGS
        std::shared_ptr<std::atomic<bool>> active = std::make_shared<std::atomic<bool>>(true);
        auto store = sub_store_;

        std::lock_guard<std::mutex> lock(store->mutex);
        if (!store->alive || !node_ || !rclcpp::ok()) {
            return SubscriptionHandle{};
        }

        const SubscriptionId id = store->next_id++;
        auto ros_sub = node_->create_subscription<limo_msgs::msg::LimoStatus>(
            topic,
            rclcpp::QoS(10),
            [active, cb = std::move(callback)](const limo_msgs::msg::LimoStatus::SharedPtr msg) {
                if (!msg || !active->load(std::memory_order_acquire) || !cb) {
                    return;
                }
                KinematicsType mode = KinematicsType::DiffDrive;
                if (msg->motion_mode == 1) {
                    mode = KinematicsType::Ackermann;
                } else if (msg->motion_mode == 2) {
                    mode = KinematicsType::Holonomic3D;
                }
                cb(mode);
            });

        return registerSub(store, id, std::move(ros_sub), std::move(active));
#else
        (void)topic;
        (void)callback;
        return SubscriptionHandle{};
#endif
    }

    uint64_t registerRobot(std::function<void()> stop_callback) {
        std::lock_guard<std::mutex> lock(robots_mutex_);
        const uint64_t id = next_robot_id_++;
        stop_callbacks_.emplace(id, std::move(stop_callback));
        return id;
    }

    void unregisterRobot(uint64_t registration_id) {
        std::lock_guard<std::mutex> dispatch_lock(stop_dispatch_mutex_);
        std::lock_guard<std::mutex> lock(robots_mutex_);
        stop_callbacks_.erase(registration_id);
    }

    bool isShutdownRequested() const {
        return shutdown_requested_.load(std::memory_order_acquire);
    }

    void requestStopAll() {
        shutdown_requested_.store(true, std::memory_order_release);
        invokeStopCallbacksWithFlush();
    }

    Ros2TransportOptions options_;
    bool we_initialized_rclcpp_ = false;
    bool installed_signals_ = false;

    mutable std::mutex pub_mutex_;
    rclcpp::Node::SharedPtr node_;
    std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;

    std::unordered_map<std::string, rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr> twist_pubs_;
    std::unordered_map<std::string, rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr> scalar_pubs_;
    std::unordered_map<std::string, rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr> bool_pubs_;
    std::unordered_map<std::string, rclcpp::Publisher<std_msgs::msg::String>::SharedPtr> string_pubs_;
    std::unordered_map<std::string, rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr> vector3_pubs_;
    std::unordered_map<std::string, rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr> joint_state_pubs_;

#if defined(ROBOT_SDK_HAS_MYCOBOT_INTERFACES) && ROBOT_SDK_HAS_MYCOBOT_INTERFACES
    std::unordered_map<std::string, rclcpp::Client<mycobot_interfaces::srv::SetCoords>::SharedPtr> set_coords_clients_;
    std::unordered_map<std::string, rclcpp::Client<mycobot_interfaces::srv::GetCoords>::SharedPtr> get_coords_clients_;
    std::unordered_map<std::string, rclcpp::Client<mycobot_interfaces::srv::SetAngles>::SharedPtr> set_angles_clients_;
    std::unordered_map<std::string, rclcpp::Client<mycobot_interfaces::srv::GetAngles>::SharedPtr> get_angles_clients_;
    std::unordered_map<std::string, rclcpp::Client<mycobot_interfaces::srv::GripperStatus>::SharedPtr> set_gripper_clients_;
#endif

    std::shared_ptr<SubscriptionStore> sub_store_;

    std::mutex stop_dispatch_mutex_;
    std::mutex robots_mutex_;
    uint64_t next_robot_id_ = 1;
    std::unordered_map<uint64_t, std::function<void()>> stop_callbacks_;

    std::atomic<bool> shutdown_requested_{false};
    std::atomic<bool> signal_stop_done_{false};
    std::atomic<bool> stop_watcher_{false};
    std::mutex watcher_mutex_;
    std::condition_variable watcher_cv_;

    std::thread spin_thread_;
    std::thread signal_thread_;

private:
    void invokeStopCallbacksWithFlush() {
        // Repeat zero commands while DDS is still live to mitigate UDP loss.
        constexpr int kStopRepeats = 3;
        const int flush_ms = std::max(0, options_.stop_flush_ms);
        const int step_ms = flush_ms / kStopRepeats;

        std::vector<std::pair<uint64_t, std::function<void()>>> callbacks;
        bool any_invoked = false;
        for (int i = 0; i < kStopRepeats; ++i) {
            {
                std::lock_guard<std::mutex> dispatch_lock(stop_dispatch_mutex_);
                std::lock_guard<std::mutex> robots_lock(robots_mutex_);
                if (stop_callbacks_.empty()) {
                    return;
                }
                callbacks.assign(stop_callbacks_.begin(), stop_callbacks_.end());
                std::sort(
                    callbacks.begin(),
                    callbacks.end(),
                    [](const auto& a, const auto& b) { return a.first < b.first; });
                for (const auto& entry : callbacks) {
                    if (entry.second) {
                        entry.second();
                        any_invoked = true;
                    }
                }
            }
            if (i + 1 < kStopRepeats && step_ms > 0) {
                std::unique_lock<std::mutex> lock(watcher_mutex_);
                if (watcher_cv_.wait_for(
                        lock,
                        std::chrono::milliseconds(step_ms),
                        [this]() { return stop_watcher_.load(std::memory_order_acquire); })) {
                    return;
                }
            }
        }

        if (!any_invoked) {
            return;
        }
        const int remainder_ms = flush_ms - step_ms * (kStopRepeats - 1);
        if (remainder_ms > 0) {
            std::unique_lock<std::mutex> lock(watcher_mutex_);
            watcher_cv_.wait_for(
                lock,
                std::chrono::milliseconds(remainder_ms),
                [this]() { return stop_watcher_.load(std::memory_order_acquire); });
        }
    }

    void handleSignalShutdown() {
        if (!signal_stop_done_.exchange(true, std::memory_order_acq_rel)) {
            requestStopAll();
        } else {
            shutdown_requested_.store(true, std::memory_order_release);
        }
        if (executor_) {
            executor_->cancel();
        }
    }

    void watchSignals() {
        while (true) {
            if (g_signal_received != 0) {
                handleSignalShutdown();
                break;
            }
            std::unique_lock<std::mutex> lock(watcher_mutex_);
            if (watcher_cv_.wait_for(
                    lock,
                    std::chrono::milliseconds(10),
                    [this]() { return stop_watcher_.load(std::memory_order_acquire); })) {
                break;
            }
        }
    }

    void shutdown() {
        if (!signal_stop_done_.exchange(true, std::memory_order_acq_rel)) {
            requestStopAll();
        } else {
            shutdown_requested_.store(true, std::memory_order_release);
        }

        {
            std::lock_guard<std::mutex> lock(watcher_mutex_);
            stop_watcher_.store(true, std::memory_order_release);
        }
        watcher_cv_.notify_all();
        if (signal_thread_.joinable()) {
            signal_thread_.join();
        }

        if (executor_) {
            executor_->cancel();
        }
        if (spin_thread_.joinable()) {
            spin_thread_.join();
        }

        if (sub_store_) {
            std::lock_guard<std::mutex> lock(sub_store_->mutex);
            sub_store_->alive = false;
            for (auto& kv : sub_store_->subs) {
                if (kv.second.active) {
                    kv.second.active->store(false, std::memory_order_release);
                }
            }
            sub_store_->subs.clear();
        }

        rclcpp::Node::SharedPtr local_node;
        {
            std::lock_guard<std::mutex> lock(pub_mutex_);
            twist_pubs_.clear();
            scalar_pubs_.clear();
            bool_pubs_.clear();
            string_pubs_.clear();
            vector3_pubs_.clear();
            joint_state_pubs_.clear();
#if defined(ROBOT_SDK_HAS_MYCOBOT_INTERFACES) && ROBOT_SDK_HAS_MYCOBOT_INTERFACES
            set_coords_clients_.clear();
            get_coords_clients_.clear();
            set_angles_clients_.clear();
            get_angles_clients_.clear();
            set_gripper_clients_.clear();
#endif
            local_node = std::move(node_);
        }

        if (executor_ && local_node) {
            executor_->remove_node(local_node);
        }
        executor_.reset();
        local_node.reset();

        if (installed_signals_) {
            uninstallPosixSignalHandlers();
            installed_signals_ = false;
        }

        if (we_initialized_rclcpp_ && rclcpp::ok()) {
            rclcpp::shutdown();
        }
    }
};

// -----------------------------------------------------------------------------
// Ros2Transport public API
// -----------------------------------------------------------------------------

Ros2Transport::Ros2Transport(const Ros2TransportOptions& options)
    : impl_(std::make_unique<Impl>(options)) {}

Ros2Transport::Ros2Transport(const std::string& node_name)
    : Ros2Transport([&node_name]() {
          Ros2TransportOptions opts;
          opts.node_name = node_name;
          return opts;
      }()) {}

Ros2Transport::~Ros2Transport() = default;

void Ros2Transport::publishTwist(const std::string& topic, const Twist& cmd) {
    impl_->publish<geometry_msgs::msg::Twist>(
        impl_->twist_pubs_,
        topic,
        [&cmd](geometry_msgs::msg::Twist& msg) {
            msg.linear.x = cmd.linear.x;
            msg.linear.y = cmd.linear.y;
            msg.linear.z = cmd.linear.z;
            msg.angular.x = cmd.angular.x;
            msg.angular.y = cmd.angular.y;
            msg.angular.z = cmd.angular.z;
        });
}

void Ros2Transport::publishScalar(const std::string& topic, double value) {
    impl_->publish<std_msgs::msg::Float64>(
        impl_->scalar_pubs_,
        topic,
        [value](std_msgs::msg::Float64& msg) { msg.data = value; });
}

void Ros2Transport::publishBool(const std::string& topic, bool value) {
    impl_->publish<std_msgs::msg::Bool>(
        impl_->bool_pubs_,
        topic,
        [value](std_msgs::msg::Bool& msg) { msg.data = value; });
}

void Ros2Transport::publishString(const std::string& topic, const std::string& value) {
    impl_->publish<std_msgs::msg::String>(
        impl_->string_pubs_,
        topic,
        [&value](std_msgs::msg::String& msg) { msg.data = value; });
}

void Ros2Transport::publishVector3(const std::string& topic, const Vec3& value) {
    impl_->publish<geometry_msgs::msg::Vector3>(
        impl_->vector3_pubs_,
        topic,
        [&value](geometry_msgs::msg::Vector3& msg) {
            msg.x = value.x;
            msg.y = value.y;
            msg.z = value.z;
        });
}

void Ros2Transport::publishJointState(const std::string& topic, const JointState& msg) {
    impl_->publishJointState(topic, msg);
}

bool Ros2Transport::callArmSetCoords(
    const std::string& service,
    const ArmCoords& coords,
    int speed,
    ArmMoveMode mode,
    double timeout_sec) {
#if defined(ROBOT_SDK_HAS_MYCOBOT_INTERFACES) && ROBOT_SDK_HAS_MYCOBOT_INTERFACES
    return impl_->callArmSetCoords(service, coords, speed, mode, timeout_sec);
#else
    (void)service;
    (void)coords;
    (void)speed;
    (void)mode;
    (void)timeout_sec;
    return false;
#endif
}

std::optional<ArmCoords> Ros2Transport::callArmGetCoords(
    const std::string& service,
    double timeout_sec) {
#if defined(ROBOT_SDK_HAS_MYCOBOT_INTERFACES) && ROBOT_SDK_HAS_MYCOBOT_INTERFACES
    return impl_->callArmGetCoords(service, timeout_sec);
#else
    (void)service;
    (void)timeout_sec;
    return std::nullopt;
#endif
}

bool Ros2Transport::callArmSetAngles(
    const std::string& service,
    const std::array<double, 6>& angles_deg,
    int speed,
    double timeout_sec) {
#if defined(ROBOT_SDK_HAS_MYCOBOT_INTERFACES) && ROBOT_SDK_HAS_MYCOBOT_INTERFACES
    return impl_->callArmSetAngles(service, angles_deg, speed, timeout_sec);
#else
    (void)service;
    (void)angles_deg;
    (void)speed;
    (void)timeout_sec;
    return false;
#endif
}

std::optional<std::array<double, 6>> Ros2Transport::callArmGetAngles(
    const std::string& service,
    double timeout_sec) {
#if defined(ROBOT_SDK_HAS_MYCOBOT_INTERFACES) && ROBOT_SDK_HAS_MYCOBOT_INTERFACES
    return impl_->callArmGetAngles(service, timeout_sec);
#else
    (void)service;
    (void)timeout_sec;
    return std::nullopt;
#endif
}

bool Ros2Transport::callArmSetGripper(
    const std::string& service,
    bool open,
    double timeout_sec) {
#if defined(ROBOT_SDK_HAS_MYCOBOT_INTERFACES) && ROBOT_SDK_HAS_MYCOBOT_INTERFACES
    return impl_->callArmSetGripper(service, open, timeout_sec);
#else
    (void)service;
    (void)open;
    (void)timeout_sec;
    return false;
#endif
}

SubscriptionHandle Ros2Transport::subscribeOdometry(
    const std::string& topic,
    std::function<void(const Odometry&)> callback) {
    return impl_->subscribe<nav_msgs::msg::Odometry, Odometry>(
        topic, rclcpp::QoS(10), std::move(callback));
}

SubscriptionHandle Ros2Transport::subscribeLaserScan(
    const std::string& topic,
    std::function<void(const LaserScan&)> callback) {
    return impl_->subscribe<sensor_msgs::msg::LaserScan, LaserScan>(
        topic, rclcpp::SensorDataQoS(), std::move(callback));
}

SubscriptionHandle Ros2Transport::subscribeImu(
    const std::string& topic,
    std::function<void(const ImuData&)> callback) {
    return impl_->subscribe<sensor_msgs::msg::Imu, ImuData>(
        topic, rclcpp::SensorDataQoS(), std::move(callback));
}

SubscriptionHandle Ros2Transport::subscribeImage(
    const std::string& topic,
    std::function<void(const ImageData&)> callback) {
    return impl_->subscribe<sensor_msgs::msg::Image, ImageData>(
        topic, rclcpp::SensorDataQoS(), std::move(callback));
}

SubscriptionHandle Ros2Transport::subscribeJointState(
    const std::string& topic,
    std::function<void(const JointState&)> callback) {
    return impl_->subscribe<sensor_msgs::msg::JointState, JointState>(
        topic, rclcpp::QoS(10), std::move(callback));
}

SubscriptionHandle Ros2Transport::subscribeScalar(
    const std::string& topic,
    std::function<void(double)> callback) {
    return impl_->subscribeScalar(topic, std::move(callback));
}

SubscriptionHandle Ros2Transport::subscribeLimoMotionMode(
    const std::string& topic,
    std::function<void(KinematicsType)> callback) {
    return impl_->subscribeLimoMotionMode(topic, std::move(callback));
}

uint64_t Ros2Transport::registerRobot(std::function<void()> stop_callback) {
    return impl_->registerRobot(std::move(stop_callback));
}

void Ros2Transport::unregisterRobot(uint64_t registration_id) {
    impl_->unregisterRobot(registration_id);
}

bool Ros2Transport::isShutdownRequested() const {
    return impl_->isShutdownRequested();
}

void Ros2Transport::requestStopAll() {
    impl_->requestStopAll();
}

// -----------------------------------------------------------------------------
// Native ROS 2 escape hatch
// -----------------------------------------------------------------------------

namespace detail {
struct Ros2NativeAccessor {
    static rclcpp::Node::SharedPtr node(Ros2Transport& transport) {
        return transport.impl_ ? transport.impl_->node() : nullptr;
    }
};
} // namespace detail

rclcpp::Node::SharedPtr getRos2Node(Ros2Transport& transport) {
    return detail::Ros2NativeAccessor::node(transport);
}

} // namespace robot_sdk
