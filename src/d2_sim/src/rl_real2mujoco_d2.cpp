#include "d2_mapping.hpp"
#include "simulate.h"
#include "glfw_adapter.h"
#include <atom_imu/reader.hpp>
#include <atom_imu/diagnostics.hpp>
#include <atom_imu/serial.hpp>
#include <csignal>
#include <sys/stat.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/file.h>
#include <sys/socket.h>
#include <fcntl.h>
#include <unistd.h>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <thread>

namespace d2_mapping {
namespace {
class DisplayAdapter : public mujoco::GlfwAdapter {
    bool preview_;
public:
    explicit DisplayAdapter(bool preview) : preview_(preview) {}
    void SetWindowTitle(const char* title) override {
        const auto label = std::string(preview_ ? "D2 OFFLINE PREVIEW | " : "D2 STOP/CAN mapping | ") + title;
        mujoco::GlfwAdapter::SetWindowTitle(label.c_str());
    }
};
volatile std::sig_atomic_t interrupted = 0;
void signal_handler(int) { interrupted = 1; }
double seconds() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
struct Fd {
    int value = -1;
    explicit Fd(int fd) : value(fd) { if (fd < 0) throw std::runtime_error(std::strerror(errno)); }
    ~Fd() { if (value >= 0) close(value); }
    Fd(const Fd&) = delete;
    Fd& operator=(const Fd&) = delete;
};
void check_controllers() {
    const std::set<std::string> blocked{"rl_real_d1", "rl_real_d1_headless", "rl_real_d2",
        "rl_real2mujoco", "rs06_bench", "d2_motor_service", "motor_service",
        "rl_real2mujoco_d2", "rl_real_d2_stand", "rl_real_bridge",
        "real_d2.sh", "real_d2_stand.sh", "set_rs06_zero.py", "set_d2_fl_zero.py",
        "set_d2_fr_zero.py", "set_d2_rear_zero.py", "set_d2_can_ids.py",
        "navbot_can_rt_run.py", "navbot_can_readonly_probe.py",
        "navbot_can_internal_loopback.py", "navbot_can_recover.py", "spin.py", "four_repeat.py"};
    for (const auto& p : std::filesystem::directory_iterator("/proc")) {
        const auto pid = p.path().filename().string();
        if (pid.empty() || pid.find_first_not_of("0123456789") != std::string::npos ||
            pid == std::to_string(getpid())) continue;
        std::ifstream cmd(p.path() / "cmdline");
        std::string arg;
        // Inspect executable and Python script position, not arbitrary command contents.
        for (int i = 0; i < 3 && std::getline(cmd, arg, '\0'); ++i) {
            if (blocked.count(std::filesystem::path(arg).filename().string()))
                throw std::runtime_error("Motor controller/tool occupied, PID " + pid + ": " + arg);
        }
    }
}
void check_links(const std::set<std::string>& buses) {
    const std::string help = "\nCAN must be classic 1 Mbps, UP and ERROR-ACTIVE. For each DOWN interface:\n"
        "  sudo ip link set canN type can bitrate 1000000 fd off restart-ms 0\n"
        "  sudo ip link set canN up\nOnly use can0/can1/can2/can3; do not reconfigure an active controller.\n";
    const auto close_pipe = [](FILE* handle) { pclose(handle); };
    std::unique_ptr<FILE, decltype(close_pipe)> pipe(popen("ip -details -json link show type can", "r"), close_pipe);
    if (!pipe) throw std::runtime_error("Cannot inspect CAN interfaces" + help);
    std::string output; char buf[1024];
    while (fgets(buf, sizeof(buf), pipe.get())) output += buf;
    const auto links = YAML::Load(output);
    for (const auto& bus : buses) {
        bool ok = false;
        for (const auto& link : links) {
            if (link["ifname"].as<std::string>() != bus) continue;
            bool up = false;
            for (const auto& flag : link["flags"]) if (flag.as<std::string>() == "UP") up = true;
            const auto can = link["linkinfo"]["info_data"];
            ok = up && link["mtu"].as<int>() == CAN_MTU &&
                can["bittiming"]["bitrate"].as<int>(0) == 1000000 &&
                can["state"].as<std::string>("") == "ERROR-ACTIVE";
        }
        if (!ok) throw std::runtime_error("Invalid CAN interface: " + bus + help);
    }
}
// One socket per bus, all three IDs demultiplexed by receive().
class Reader {
    const std::vector<Joint>& joints_;
    std::map<std::string, std::unique_ptr<Fd>> sockets_, locks_;
    bool started_ = false;
    bool realign_turn_jumps_;
    void send(const Joint& j, const robstride::Frame& frame) {
        if (!allowed_tx(frame, j.id)) throw std::runtime_error("Forbidden D2 mapping TX");
        can_frame raw{}; raw.can_id = frame.id | CAN_EFF_FLAG; raw.can_dlc = 8;
        std::copy(frame.data.begin(), frame.data.end(), raw.data);
        if (write(sockets_.at(j.bus)->value, &raw, sizeof(raw)) != sizeof(raw))
            throw std::runtime_error("CAN write failed: " + j.bus + " " + std::strerror(errno));
    }
public:
    std::vector<Sample> samples;
    explicit Reader(const std::vector<Joint>& joints, bool realign_turn_jumps)
        : joints_(joints), realign_turn_jumps_(realign_turn_jumps), samples(12) {
        check_controllers();
        std::set<std::string> buses;
        for (const auto& j : joints) buses.insert(j.bus);
        check_links(buses);
        std::set<std::filesystem::path> dirs{"/tmp/navbot-" + std::to_string(getuid())};
        if (const char* runtime = std::getenv("XDG_RUNTIME_DIR")) dirs.insert(runtime);
        const auto user_runtime = std::filesystem::path("/run/user/" + std::to_string(getuid()));
        if (std::filesystem::exists(user_runtime)) dirs.insert(user_runtime);
        for (const auto& bus : buses) {
            std::set<std::filesystem::path> paths{"/tmp/d2-can-" + bus + ".lock"};
            for (const auto& dir : dirs) {
                std::filesystem::create_directories(dir);
                paths.insert(std::filesystem::weakly_canonical(dir) / ("rs06-" + bus + ".lock"));
            }
            for (const auto& path : paths) {
                auto lock = std::make_unique<Fd>(open(path.c_str(),
                    O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600));
                struct stat info{};
                if (fstat(lock->value, &info) || !S_ISREG(info.st_mode) ||
                    flock(lock->value, LOCK_EX | LOCK_NB))
                    throw std::runtime_error("CAN interface occupied/invalid lock: " + path.string());
                locks_.emplace(path.string(), std::move(lock));
            }
        }
        check_controllers();
        for (const auto& bus : buses) {
            auto socket = std::make_unique<Fd>(::socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW));
            const can_err_mask_t errors = CAN_ERR_MASK;
            if (setsockopt(socket->value, SOL_CAN_RAW, CAN_RAW_ERR_FILTER, &errors, sizeof(errors)))
                throw std::runtime_error("Cannot enable CAN error reception");
            sockaddr_can address{}; address.can_family = AF_CAN;
            address.can_ifindex = if_nametoindex(bus.c_str());
            if (!address.can_ifindex || bind(socket->value, reinterpret_cast<sockaddr*>(&address), sizeof(address)))
                throw std::runtime_error("Cannot bind " + bus);
            sockets_.emplace(bus, std::move(socket));
        }
    }
    void stop() {
        started_ = true;
        for (const auto& j : joints_) send(j, robstride::stop(j.id, 0));
    }
    ~Reader() {
        if (started_) for (const auto& j : joints_) {
            try { send(j, robstride::stop(j.id, 0)); } catch (...) {}
        }
    }
    void poll(double now) {
        for (const auto& entry : sockets_) {
            // Bounded drain keeps shutdown responsive even with a noisy bus.
            for (int n = 0; n < 256; ++n) {
                can_frame raw{};
                const auto size = read(entry.second->value, &raw, sizeof(raw));
                if (size < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) break;
                if (size < 0 && errno == EINTR) continue;
                if (size != sizeof(raw)) throw std::runtime_error("CAN read failed: " + entry.first);
                if (raw.can_id & CAN_ERR_FLAG) throw std::runtime_error("CAN error frame: " + entry.first);
                robstride::Frame frame;
                frame.id = raw.can_id & CAN_EFF_MASK; frame.size = raw.can_dlc;
                frame.extended = raw.can_id & CAN_EFF_FLAG; frame.remote = raw.can_id & CAN_RTR_FLAG;
                std::copy(raw.data, raw.data + 8, frame.data.begin());
                receive(joints_, samples, entry.first, frame, now, realign_turn_jumps_);
            }
        }
    }
    void request(double now) {
        for (size_t i = 0; i < joints_.size(); ++i)
            if (samples[i].stopped && !samples[i].fault && now - samples[i].stop_stamp <= 1.5)
                send(joints_[i], robstride::read_parameter(joints_[i].id, 0, 0x7019));
    }
};
void print(const std::vector<Joint>& joints, const std::vector<Sample>& samples,
           const std::array<double, 4>& quat,
           double imu_stamp, double now, bool imu_valid) {
    std::cout << "\nD2 mapping ONLY / no enable / no policy\nIMU "
              << (imu_valid && imu_stamp >= 0 && now - imu_stamp <= stale_seconds ? "ONLINE" : "MISSING/STALE/INVALID")
              << " mount direction: verify in d2_mapping_imu.yaml; wxyz=";
    for (auto value : quat) std::cout << std::fixed << std::setprecision(3) << value << ' ';
    std::cout << '\n';
    for (size_t i = 0; i < joints.size(); ++i) {
        const auto& s = samples[i]; const auto& j = joints[i];
        const char* status = s.fresh(now) ? "ONLINE" :
            s.fault ? "FAULT" : !s.stopped ? "NO_STOP_ACK" : s.stamp < 0 ? "NO_SAMPLE" : "STALE/INVALID";
        std::cout << j.name << ' ' << j.bus << '/' << j.id << " raw=" << s.raw << " q=" << s.q
                  << ' ' << status << (j.calibrated ? " calibrated" : " UNCALIBRATED");
        if (s.alignment.ready()) std::cout << " turns=" << s.alignment.turns()
            << " aligned_raw=" << s.alignment.to_calibration(s.raw);
        if (s.turn_updates) std::cout << " turn_updates=" << s.turn_updates;
        if (!s.alignment_error.empty()) std::cout << " TURN_ALIGNMENT_ERROR: " << s.alignment_error;
        std::cout << limit_label(j, s.q);
        if (limit_status(j, s.q) == LimitStatus::outside)
            std::cout << " bounds=[" << j.lower << ',' << j.upper << ']';
        std::cout << '\n';
    }
    std::cout.flush();
}
// Standalone serial receiver; no ROS executor and no writes to the serial port.
class Imu {
    atom_imu::Serial serial_;
    atom_imu::Reader reader_;
    std::string device_;
    int baud_;
    std::array<double, 4> mount_;
    double retry_ = 0;
    uint64_t session_id_ = 0;
public:
    bool valid = false;
    double stamp = -1;
    std::array<double, 4> quat{1, 0, 0, 0};
    explicit Imu(const std::string& path, const std::string& override_device) {
        auto cfg = YAML::LoadFile(path);
        device_ = override_device.empty() ? cfg["device"].as<std::string>() : override_device;
        baud_ = cfg["baud"].as<int>();
        if (device_.empty() || (baud_ != 115200 && baud_ != 921600 && baud_ != 1000000 && baud_ != 2000000))
            throw std::runtime_error("Invalid IMU device/baud");
        auto rpy = cfg["mount_rpy"].as<std::array<double, 3>>();
        for (double v : rpy) if (!std::isfinite(v)) throw std::runtime_error("Invalid IMU mount_rpy");
        mount_ = atom_imu::mount_quaternion(rpy);
    }
    void log_diagnostics(const char* event) const {
        // Mapping updater uses SCHED_OTHER; never called by a realtime receiver.
        std::cout << "IMU diagnostics " << event << ' '
                  << atom_imu::reader_statistics_json(reader_.stats()) << std::endl;
    }
    ~Imu() { log_diagnostics("final"); }
    void poll(double now) {
        if (serial_.fd() < 0) {
            if (now < retry_) return;
            retry_ = now + 1;
            valid = false; stamp = -1; quat = {1, 0, 0, 0};
            reader_.begin_session(++session_id_,int64_t(seconds()*1e9));
            try { serial_.open(device_, baud_); }
            catch (const std::exception& e) { valid = false; std::cerr << "IMU unavailable: " << e.what() << '\n'; return; }
        }
        const auto result = reader_.read_once(serial_.fd(), 0);
        if (result.status == atom_imu::ReadStatus::sample) {
            auto candidate = atom_imu::transform(result.value.sample, mount_).q;
            const double candidate_stamp = result.value.stamp_ns * 1e-9;
            valid = candidate_stamp <= now + .005 && now - candidate_stamp <= stale_seconds && normalize(candidate);
            if (valid) { quat = candidate; stamp = candidate_stamp; }
        } else if (result.status != atom_imu::ReadStatus::idle) {
            valid = false;
            if (result.status != atom_imu::ReadStatus::overrun) {
                log_diagnostics("terminal"); serial_.close(); retry_ = now + 1;
            }
        }
    }
};
} // namespace

int run(const std::vector<std::string>& args) {
    try {
        std::string path = std::string(PROJECT_ROOT) + "/src/d2_sim/models/scene_flat.xml";
        std::string config = std::string(PROJECT_ROOT) + "/src/d2_deploy/config/d2_mapping.yaml";
        std::string imu_config = std::string(PROJECT_ROOT) + "/src/d2_deploy/config/d2_mapping_imu.yaml";
        std::string imu_device;
        bool preview = false, check = false, headless = false, no_imu = false, realign_turn_jumps = true;
        double duration = 0;
        for (size_t i = 1; i < args.size(); ++i) {
            const auto& a = args[i];
            auto value = [&]() -> std::string {
                if (++i >= args.size()) throw std::runtime_error("Missing value: " + a);
                return args[i];
            };
            if (a == "--scene") path = value();
            else if (a == "--mapping-config") config = value();
            else if (a == "--imu-config") imu_config = value();
            else if (a == "--imu-device") imu_device = value();
            else if (a == "--duration") {
                auto v = value(); size_t used = 0; duration = std::stod(v, &used);
                if (used != v.size() || !std::isfinite(duration) || duration <= 0)
                    throw std::runtime_error("--duration must be finite and positive");
            } else if (a == "--preview") preview = true;
            else if (a == "--auto-close") duration = 3;
            else if (a == "--check-model") check = true;
            else if (a == "--headless") headless = true;
            else if (a == "--no-imu") no_imu = true;
            else if (a == "--fixed-turns") realign_turn_jumps = false;
            else if (a == "--help") {
                std::cout << "Stopped CAN commissioning: STOP + mechPos read only; no enable/policy.\n"
                    "--mapping-config YAML --imu-config YAML --imu-device PATH --no-imu\n"
                    "--scene XML --check-model --preview --headless --duration SECONDS --auto-close\n"
                    "--fixed-turns: keep initial turn offset, expose runtime encoder turn jumps\n";
                return 0;
            } else throw std::runtime_error("Unknown option: " + a);
        }
        auto joints = read_config(config);
        char error[2048]{};
        std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(mj_loadXML(path.c_str(), nullptr, error, sizeof(error)), mj_deleteModel);
        if (!model) throw std::runtime_error(std::string("D2 model load failed: ") + error);
        const ModelMap mapping(model.get());
        mapping.set_limits(model.get(), joints);
        std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(model.get()), mj_deleteData);
        if (!data) throw std::runtime_error("Cannot allocate MuJoCo data");
        // Initial display placeholder only; never sent to motors or published as measurements.
        const double initial[] = {0.1, 0.8, -1.5, -0.1, 0.8, -1.5, 0.1, 1.0, -1.5, -0.1, 1.0, -1.5};
        for (int i = 0; i < 12; ++i) data->qpos[mapping.qpos[i]] = initial[i];
        std::array<double, 4> quat{1, 0, 0, 0};
        mapping.apply(model.get(), data.get(), std::vector<Sample>(12), quat, seconds());
        if (check) {
            std::cout << "D2 model/config OK: 12 named joints, nq=" << model->nq << ", no CAN/IMU opened\n";
            return 0;
        }
        if (!headless && !std::getenv("DISPLAY") && !std::getenv("WAYLAND_DISPLAY"))
            throw std::runtime_error("No desktop display. Connect using MobaXterm X11 forwarding; check xclock first.");
        double imu_stamp = -1;
        bool imu_valid = false;
        std::unique_ptr<Imu> imu;
        if (!preview && !no_imu) imu = std::make_unique<Imu>(imu_config, imu_device);
        // Preflight completes before creating a window or transmitting anything.
        std::unique_ptr<Reader> reader;
        if (!preview) reader = std::make_unique<Reader>(joints, realign_turn_jumps);
        if (reader) std::cout << "Encoder turn jumps: "
            << (realign_turn_jumps ? "display realignment ON (raw retained)" : "fixed startup turns") << '\n';
        mjvCamera camera; mjv_defaultCamera(&camera);
        mjvOption option; mjv_defaultOption(&option);
        mjvPerturb perturb; mjv_defaultPerturb(&perturb);
        camera.distance = 1.4; camera.lookat[2] = 0.3; camera.azimuth = 135; camera.elevation = -20;
        // Passive viewer has no physics thread, play/reset/drag model controls cannot integrate.
        std::unique_ptr<mujoco::Simulate> sim;
        if (!headless) sim = std::make_unique<mujoco::Simulate>(std::make_unique<DisplayAdapter>(preview),
                                                      &camera, &option, &perturb, true);
        if (sim) { sim->refresh_rate = 30; sim->opt.geomgroup[3] = 0; sim->scn.flags[mjRND_SHADOW] = 0; }
        std::signal(SIGINT, signal_handler); std::signal(SIGTERM, signal_handler);
        std::exception_ptr failure;
        std::thread update([&] {
            try {
                if (sim) sim->Load(model.get(), data.get(), path.c_str());
                const double start = seconds();
                double next_request = 0, next_stop = 0, next_print = 0;
                std::vector<Sample> mock(12);
                if (preview) std::cout << "OFFLINE PREVIEW: no CAN, no motor commands; IMU input ignored" << std::endl;
                while (!interrupted && (!sim || !sim->exitrequest.load())) {
                    const double now = seconds();
                    if (imu) { imu->poll(now); imu_stamp = imu->stamp; imu_valid = imu->valid; }
                    if (reader) {
                        reader->poll(now);
                        if (now >= next_stop) { reader->stop(); next_stop = now + 1.0; }
                        if (now >= next_request) { reader->request(now); next_request = now + 0.02; }
                    } else {
                        for (int i = 0; i < 12; ++i) {
                            mock[i].raw = mock[i].q = initial[i] + 0.1 * std::sin(now - start);
                            mock[i].stamp = mock[i].stop_stamp = now; mock[i].stopped = true;
                        }
                        // Known yaw rotation for a visible offline rendering check.
                        quat = {std::cos(0.1 * (now - start)), 0, 0, std::sin(0.1 * (now - start))};
                    }
                    const auto& samples = reader ? reader->samples : mock;
                    if (reader && imu_valid && imu_stamp >= 0 && now - imu_stamp <= stale_seconds) quat = imu->quat;
                    if (sim) {
                        const std::lock_guard<std::recursive_mutex> lock(sim->mtx);
                        if (sim->exitrequest.load()) break;
                        sim->Sync();
                        mapping.apply(model.get(), data.get(), samples, quat, now);
                        sim->Sync();
                        // Passive mode has no file-loading actions. Reuse the official
                        // bottom-left text overlay for commissioning validity status.
                        std::ostringstream status;
                        if (preview) status << "OFFLINE PREVIEW: synthetic pose, CAN/IMU not opened";
                        else {
                            status << "STOP + mechPos read ONLY; fixed base; IMU "
                                << (imu_valid && now - imu_stamp <= stale_seconds ? "ONLINE" : "MISSING/STALE") << '\n';
                            for (size_t i = 0; i < joints.size(); ++i) {
                                status << joints[i].name << ' ' << joints[i].bus << '/' << joints[i].id << ' '
                                    << (samples[i].fresh(now) ? "ONLINE" : samples[i].fault ? "FAULT" : "MISSING/STALE/INVALID")
                                    << (joints[i].calibrated ? " calibrated" : " UNCALIBRATED")
                                    << limit_label(joints[i], samples[i].q) << '\n';
                            }
                        }
                        std::snprintf(sim->load_error, sizeof(sim->load_error), "%s", status.str().c_str());
                    } else mapping.apply(model.get(), data.get(), samples, quat, now);
                    if (reader && now >= next_print) {
                        print(joints, samples, quat, imu_stamp, now, imu_valid);
                        if (imu) imu->log_diagnostics("periodic");
                        next_print = now + 0.5;
                    }
                    if (duration > 0 && now - start >= duration) break;
                    std::this_thread::sleep_for(std::chrono::milliseconds(5));
                }
            } catch (...) { failure = std::current_exception(); }
            if (sim) sim->exitrequest.store(1);
        });
        try { if (sim) sim->RenderLoop(); }
        catch (...) { sim->exitrequest.store(1); update.join(); throw; }
        if (sim) sim->exitrequest.store(1);
        update.join();
        sim.reset(); // Model/data remain alive until renderer AND updater have stopped.
        reader.reset();
        std::cout << "Kinematic time=" << data->time << " (no physics integration)\n";
        if (failure) std::rethrow_exception(failure);
        std::cout << "D2 mapping exited, CAN locks released\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "D2 mapping: " << e.what() << '\n';
        return 1;
    }
}
} // namespace d2_mapping

int main(int argc, char** argv) { return d2_mapping::run({argv, argv + argc}); }
