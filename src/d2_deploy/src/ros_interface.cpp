#include "d2/ros_interface.hpp"
#include "d2_terminal.hpp"
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <atomic>
#include <chrono>
#include <cstring>
#include <thread>

namespace d2 {
namespace {
int64_t monotonic_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}
template<size_t N> void copy(char (&out)[N],const std::string& value) {
    const auto count=std::min(N-1,value.size());std::memcpy(out,value.data(),count);out[count]=0;
}
// DDS and the executor inherit the non-control CPU set at creation. Restore
// the caller before its existing motor/policy/CAN/IMU affinity setup.
struct RosCpuScope {
    cpu_set_t saved{};bool changed=false;
    RosCpuScope() {
        if(pthread_getaffinity_np(pthread_self(),sizeof saved,&saved))return;
        cpu_set_t cpus;CPU_ZERO(&cpus);
        for(int i=0;i<4;++i)if(CPU_ISSET(i,&saved))CPU_SET(i,&cpus);
        if(CPU_COUNT(&cpus)>0)changed=pthread_setaffinity_np(pthread_self(),sizeof cpus,&cpus)==0;
    }
    ~RosCpuScope(){if(changed)pthread_setaffinity_np(pthread_self(),sizeof saved,&saved);}
};
}

std::vector<std::string> non_ros_arguments(int argc,char** argv) {
    return rclcpp::remove_ros_arguments(argc,argv);
}

struct RosInterface::Impl {
    d2_terminal::Latest<VelocityInput> commands;
    d2::Latest<BatteryInput> batteries;
    uint64_t battery_sequence=0;
    d2_terminal::Latest<RosTelemetry> telemetry;
    d2_terminal::Events<128> events;
    d2_terminal::Latest<d2_terminal::Event> last_error;
    std::atomic<unsigned> dropped{0};
    std::atomic<bool> stop{false},failed{false};
    std::shared_ptr<rclcpp::Context> context;
    std::shared_ptr<rclcpp::Node> node;
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr velocity;
    rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joints;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu;
    rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics;
    std::thread worker;
    const bool simulation,rl,joystick;
    RosTelemetry current{};
    bool have=false;

    Impl(int argc,char** argv,bool sim,bool policy,bool joy,const BatterySettings& settings):simulation(sim),rl(policy),joystick(joy) {
        RosCpuScope affinity;
        context=std::make_shared<rclcpp::Context>();
        std::vector<std::string> arguments(argv,argv+argc);
        arguments.insert(arguments.end(),{"--ros-args","--disable-stdout-logs","--disable-external-lib-logs"});
        std::vector<const char*> pointers;
        for(const auto& argument:arguments)pointers.push_back(argument.c_str());
        // Logging configuration is process-wide in Jazzy; set it on Context,
        // not only NodeOptions. Native cleanup owns SIGINT/SIGTERM.
        context->init(static_cast<int>(pointers.size()),pointers.data());
        auto options=rclcpp::NodeOptions().context(context);
        // The existing Display is the only console writer. ROS still publishes /rosout.
        options.arguments({"--ros-args","--disable-stdout-logs","--disable-external-lib-logs"});
        options.start_parameter_services(false).start_parameter_event_publisher(false);
        node=std::make_shared<rclcpp::Node>("rl_real_d2",options);
        velocity=node->create_subscription<geometry_msgs::msg::Twist>(
            "cmd_vel",rclcpp::QoS(1).reliable().durability_volatile(),
            [this](geometry_msgs::msg::Twist::ConstSharedPtr message) {
                VelocityInput input;input.received_ns=monotonic_ns();
                input.velocity={message->linear.x,message->linear.y,message->angular.z};
                input.valid=std::isfinite(message->linear.x)&&std::isfinite(message->linear.y)&&
                    std::isfinite(message->linear.z)&&std::isfinite(message->angular.x)&&
                    std::isfinite(message->angular.y)&&std::isfinite(message->angular.z);
                commands.put(input);
            });
        if(settings.enabled)battery=node->create_subscription<sensor_msgs::msg::BatteryState>(
            settings.topic,rclcpp::QoS(5).reliable().durability_volatile(),
            [this](sensor_msgs::msg::BatteryState::ConstSharedPtr message) {
                BatteryInput input;input.sequence=++battery_sequence;input.received_ns=monotonic_ns();
                input.stamp_ns=int64_t(message->header.stamp.sec)*1'000'000'000+message->header.stamp.nanosec;
                if(message->header.stamp.sec<=0||message->header.stamp.nanosec>=1'000'000'000)input.stamp_ns=0;
                input.source_age_ns=node->now().nanoseconds()-input.stamp_ns;
                input.present=message->present;input.percentage=message->percentage;
                batteries.put(input);
            });
        joints=node->create_publisher<sensor_msgs::msg::JointState>("joint_states",rclcpp::SensorDataQoS());
        if(rl)imu=node->create_publisher<sensor_msgs::msg::Imu>("imu/data",rclcpp::SensorDataQoS());
        diagnostics=node->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("diagnostics",rclcpp::QoS(1));
        rclcpp::ExecutorOptions exec_options;exec_options.context=context;
        executor=std::make_unique<rclcpp::executors::SingleThreadedExecutor>(exec_options);
        executor->add_node(node);
        worker=std::thread([this]{work();});
    }
    ~Impl() {
        stop.store(true,std::memory_order_release);
        if(worker.joinable())worker.join();
        executor->remove_node(node);
        context->shutdown("D2 motor cleanup complete");
    }
    void log_event(const d2_terminal::Event& event) {
        if(!std::strcmp(event.level,"ERROR"))RCLCPP_ERROR(node->get_logger(),"%s",event.text);
        else if(!std::strcmp(event.level,"WARNING"))RCLCPP_WARN(node->get_logger(),"%s",event.text);
        else RCLCPP_INFO(node->get_logger(),"%s",event.text);
    }
    void feedback(int64_t now) {
        if(!have||!current.running||!current.captured_ns||now-current.captured_ns>FEEDBACK_TIMEOUT_NS)return;
        const auto& s=current.feedback;
        auto oldest=now;
        for(const auto& j:s.joints) {
            if(j.stamp<=0||j.stamp>now||now-j.stamp>FEEDBACK_TIMEOUT_NS||
               !std::isfinite(j.q)||!std::isfinite(j.dq)||!std::isfinite(j.tau))return;
            oldest=std::min(oldest,j.stamp);
        }
        const auto ros_now=node->now();
        sensor_msgs::msg::JointState message;
        message.header.stamp=ros_now-rclcpp::Duration::from_nanoseconds(now-oldest);
        for(size_t i=0;i<N;++i) {
            message.name.emplace_back(JOINT_NAMES[i]);message.position.push_back(s.joints[i].q);
            message.velocity.push_back(s.joints[i].dq);message.effort.push_back(s.joints[i].tau);
        }
        joints->publish(message);
        if(!imu||!imu_fresh(s,now))return;
        double norm=0;
        for(double q:s.quaternion){if(!std::isfinite(q))return;norm+=q*q;}
        if(std::abs(std::sqrt(norm)-1)>.01)return;
        for(double g:s.gyro)if(!std::isfinite(g))return;
        sensor_msgs::msg::Imu observation;
        observation.header.stamp=ros_now-rclcpp::Duration::from_nanoseconds(now-s.imu_stamp);
        observation.header.frame_id="base_link"; // Already rotated into the body frame by the backend.
        observation.orientation.w=s.quaternion[0];observation.orientation.x=s.quaternion[1];
        observation.orientation.y=s.quaternion[2];observation.orientation.z=s.quaternion[3];
        observation.angular_velocity.x=s.gyro[0];observation.angular_velocity.y=s.gyro[1];observation.angular_velocity.z=s.gyro[2];
        observation.linear_acceleration_covariance[0]=-1; // Snapshot has no acceleration measurement.
        imu->publish(observation);
    }
    void status(int64_t now) {
        diagnostic_msgs::msg::DiagnosticArray message;message.header.stamp=node->now();
        diagnostic_msgs::msg::DiagnosticStatus status;
        status.name=node->get_fully_qualified_name()+std::string(": control");status.hardware_id=simulation?"D2/software":"D2";
        const bool stale=current.running&&(!current.captured_ns||now-current.captured_ns>100'000'000);
        status.level=current.fault[0]?status.ERROR:(!have||!current.ready||stale||current.navigation_timeout?status.WARN:status.OK);
        status.message=current.fault[0]?current.fault:stale?"Control snapshot stale":current.navigation_timeout?"Navigation command timeout":current.state;
        const auto add=[&](const char* key,const std::string& value){diagnostic_msgs::msg::KeyValue v;v.key=key;v.value=value;status.values.push_back(v);};
        add("fsm",current.state);add("ready",current.ready&&!stale?"true":"false");
        add("running",current.running?"true":"false");add("mode",rl?"rl":"stand");
        add("simulation",simulation?"true":"false");
        add("input_source",current.navigation_timeout?"external_timeout":current.navigation?"external":joystick?"joystick":"keyboard");
        add("navigation_mode",current.navigation?"true":"false");add("navigation_timeout",current.navigation_timeout?"true":"false");
        add("requested_velocity",d2_terminal::triple(current.requested));add("applied_velocity",d2_terminal::triple(current.applied));
        add("velocity_meaning","command, not measured velocity");
        add("fault",current.fault);add("ros_log_dropped",std::to_string(dropped.load()));
        message.status.push_back(status);
        const auto& b=current.battery;
        status.values.clear();status.name=node->get_fully_qualified_name()+std::string(": battery protection");
        status.level=!b.enabled?status.OK:!b.fresh?status.STALE:b.latched?status.WARN:status.OK;
        status.message=!b.enabled?"disabled":!b.fresh?"Battery unavailable or stale; runtime warning only":b.phase;
        if(!std::strcmp(b.phase,"fault_hold")) {
            status.level=status.ERROR;status.message="Battery exit fault; healthy motor damping, manual stop required";
        }
        add("percentage",std::to_string(b.percentage));add("age_seconds",std::to_string(b.age_seconds));
        add("phase",b.phase);add("low_battery_latched",b.latched?"true":"false");
        add("lie_completed",b.lie_completed?"true":"false");add("runtime_data_loss_policy","warn_only");
        add("trigger_reason",b.latched?"confirmed_low_soc":"none");
        message.status.push_back(status);diagnostics->publish(message);
    }
    void work() noexcept {
        try {
            sched_param ordinary{};
            if(pthread_setschedparam(pthread_self(),SCHED_OTHER,&ordinary))throw std::runtime_error("ROS SCHED_OTHER setup failed");
            int64_t next_feedback=0,next_status=0;
            for(;;) {
                const bool finishing=stop.load(std::memory_order_acquire);
                executor->spin_some(std::chrono::milliseconds(1));
                d2_terminal::Event event;
                for(unsigned n=0;n<128&&events.pop(event);++n)log_event(event);
                if(last_error.get(event))log_event(event);
                RosTelemetry update;
                if(telemetry.get(update)) {
                    if(std::strcmp(update.state,current.state)||std::strcmp(update.fault,current.fault)||
                       update.navigation!=current.navigation||update.navigation_timeout!=current.navigation_timeout||
                       update.running!=current.running||update.ready!=current.ready)next_status=0;
                    current=update;have=true;
                }
                const auto now=monotonic_ns();
                if(now>=next_feedback){feedback(now);next_feedback=now+20'000'000;}
                if(now>=next_status||stop.load()){status(now);next_status=now+1'000'000'000;}
                if(finishing)break;
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
        } catch(...) {failed.store(true,std::memory_order_release);}
    }
};

RosInterface::RosInterface(int argc,char** argv,bool sim,bool rl,bool joy,const BatterySettings& battery):impl_(std::make_unique<Impl>(argc,argv,sim,rl,joy,battery)){}
RosInterface::~RosInterface()=default;
bool RosInterface::take_velocity(VelocityInput& input) noexcept {return impl_->commands.get(input);}
bool RosInterface::take_battery(BatteryInput& input) noexcept {return impl_->batteries.get(input);}
void RosInterface::battery_status(const BatteryStatus& status) noexcept {last_.battery=status;impl_->telemetry.put(last_);}
bool RosInterface::healthy() const noexcept {return !impl_->failed.load(std::memory_order_acquire);}
void RosInterface::publish(const Snapshot& feedback,const std::string& state,int64_t now,bool ready,
                          const std::array<double,3>& requested,const std::array<double,3>& applied,
                          bool navigation,bool timeout,const std::string& fault) noexcept {
    last_.feedback=feedback;last_.captured_ns=now;last_.running=true;last_.ready=ready;
    last_.requested=requested;last_.applied=applied;last_.navigation=navigation;last_.navigation_timeout=timeout;
    copy(last_.state,state);copy(last_.fault,fault);impl_->telemetry.put(last_);
}
void RosInterface::event(const char* level,const std::string& message) noexcept {
    d2_terminal::Event event;std::strncpy(event.level,level,sizeof(event.level)-1);copy(event.text,message);
    if(!impl_->events.push(event)) {
        impl_->dropped.fetch_add(1,std::memory_order_relaxed);
        if(!std::strcmp(level,"ERROR"))impl_->last_error.put(event);
    }
}
void RosInterface::stopped(const std::string& fault) noexcept {
    last_.running=false;last_.ready=false;last_.requested={};last_.applied={};
    if(!fault.empty())copy(last_.fault,fault);
    impl_->telemetry.put(last_);
}
} // namespace d2
