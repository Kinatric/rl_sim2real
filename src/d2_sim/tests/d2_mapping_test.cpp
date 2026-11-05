#include "d2_mapping.hpp"
#include <iostream>
#include <memory>
#include <cstring>
#include <atom_imu/reader.hpp>
#include <fcntl.h>
#include <unistd.h>

using namespace d2_mapping;
namespace {
int checks = 0;
void require(bool condition, const std::string& message) {
    ++checks; if (!condition) throw std::runtime_error(message);
}
void near(double actual, double expected, const std::string& message) {
    require(std::abs(actual - expected) < 1e-6, message);
}
robstride::Frame ack(int motor, int mode = 0, int flags = 0) {
    robstride::Frame f; f.id = (2u << 24) | (unsigned(mode) << 22) |
        (unsigned(flags) << 16) | (unsigned(motor) << 8); return f;
}
robstride::Frame angle(int motor, float value) {
    auto f = robstride::read_parameter(motor, 0, 0x7019);
    f.id = (17u << 24) | (unsigned(motor) << 8);
    uint32_t bits; std::memcpy(&bits, &value, 4);
    for (int k = 0; k < 4; ++k) f.data[4 + k] = (bits >> (8 * k)) & 255;
    return f;
}
}
int main(int argc, char** argv) {
    try {
        require(argc == 3, "usage: d2_mapping_test mapping.yaml scene.xml");
        auto joints = read_config(argv[1]);
        // Synthetic transport fixtures are independent of the deployed calibration.
        const auto configured_joints = joints;
        for (auto& j : joints) { j.direction=1; j.offset=0; j.ratio=1; j.lower=-1.5; j.upper=1.5; }
        std::vector<Sample> samples(12);
        receive(joints, samples, joints[0].bus, angle(1, 1.0), 1.0);
        require(samples[0].stamp < 0, "no angles before STOP ACK");
        for (size_t i = 0; i < 12; ++i) {
            const auto& j = joints[i];
            require(allowed_tx(robstride::stop(j.id, 0), j.id), "ordinary stop allowed");
            require(allowed_tx(robstride::read_parameter(j.id, 0, 0x7019), j.id), "mechPos read allowed");
            require(!allowed_tx(robstride::enable(j.id, 0), j.id), "enable blocked");
            require(!allowed_tx(robstride::control(j.id, {}), j.id), "zero MIT blocked too");
            auto zero = robstride::stop(j.id, 0); zero.id = (6u << 24) | j.id; zero.data[0] = 1;
            require(!allowed_tx(zero, j.id), "mechanical zero blocked");
            require(!allowed_tx(robstride::write_parameter(j.id, 0, 0x7005, 0), j.id), "parameter writes blocked");
            require(!allowed_tx(robstride::read_parameter(j.id, 0, 0x7005), j.id), "other parameter reads blocked");
            auto bad = robstride::stop(j.id, 0); bad.data[0] = 1;
            require(!allowed_tx(bad, j.id), "fault-clear STOP blocked");
            bad = robstride::stop(j.id, 0); bad.extended = false;
            require(!allowed_tx(bad, j.id), "standard frames blocked");
            receive(joints, samples, j.bus, ack(j.id), 1.0);
            receive(joints, samples, j.bus, angle(j.id, float(i) / 10), 1.01);
        }
        for (size_t i = 0; i < 12; ++i) {
            near(samples[i].q, double(i) / 10, "same ID on different CAN buses stays independent");
            require(samples[i].fresh(1.02), "fresh measurement");
            require(!samples[i].fresh(1.22), "200 ms stale detection");
        }
        joints[0].direction = -1; joints[0].offset = 0.5; joints[0].ratio = 2;
        samples[0].alignment = robstride::PositionAlignment{};
        receive(joints, samples, joints[0].bus, angle(1, 1.5), 1.02);
        near(samples[0].q, -0.5, "direction offset and external ratio");
        auto wrong_host = angle(1, 8.0); wrong_host.id |= 1;
        receive(joints, samples, joints[0].bus, wrong_host, 1.03);
        near(samples[0].q, -0.5, "foreign host ignored");
        receive(joints, samples, joints[0].bus, angle(1, std::numeric_limits<float>::quiet_NaN()), 1.04);
        require(!samples[0].fresh(1.04), "NaN flagged");
        near(samples[0].q, -0.5, "NaN preserves last measurement");
        receive(joints, samples, joints[0].bus, ack(1, 2), 1.05);
        receive(joints, samples, joints[0].bus, angle(1, 9.0), 1.06);
        near(samples[0].q, -0.5, "running motor sample not accepted");
        receive(joints, samples, joints[0].bus, ack(1, 0, 1), 1.07);
        require(!samples[0].fresh(1.07), "fault detected");
        receive(joints, samples, joints[0].bus, ack(1), 2.0);
        receive(joints, samples, joints[0].bus, angle(1, 1.5), 2.01);
        require(samples[0].fresh(2.02), "stopped motor recovers display");
        receive(joints, samples, joints[0].bus, angle(1, 9.0), 3.6);
        near(samples[0].q, -0.5, "expired stopped state rejects angle");

        // Native Atom input path used by this viewer: decode, receipt/stamp,
        // duplicate rejection and the one mounting transform, without ROS.
        int pipes[2]; require(pipe2(pipes, O_NONBLOCK | O_CLOEXEC) == 0, "IMU fixture pipe");
        std::array<uint8_t,64> packet{}; packet[0]=0xa5; packet[1]=0x34; packet[2]=0x12;
        const float values[13]{1,0,0,0,1,2,3,0,0,1,0,0,0};
        for (int i=0;i<13;++i) {
            uint32_t bits; std::memcpy(&bits,&values[i],4);
            for (int k=0;k<4;++k) packet[11+i*4+k]=uint8_t(bits>>(8*k));
        }
        packet[63]=atom_imu::crc8(packet.data(),63);
        atom_imu::Reader imu_reader;
        require(write(pipes[1],packet.data(),packet.size())==64,"IMU fixture write");
        const auto imu=imu_reader.read_once(pipes[0],5);
        require(imu.status==atom_imu::ReadStatus::sample && imu.value.stamp_ns>0,"native IMU timed sample");
        const auto mounted=atom_imu::transform(imu.value.sample,atom_imu::mount_quaternion({0,0,robstride::PositionAlignment::turn/4}));
        near(mounted.q[0],std::sqrt(.5),"mount quaternion scalar");
        near(mounted.q[3],-std::sqrt(.5),"body attitude applies inverse mounting once");
        require(write(pipes[1],packet.data(),packet.size())==64,"duplicate fixture write");
        require(imu_reader.read_once(pipes[0],5).status!=atom_imu::ReadStatus::sample,"duplicate IMU clock cannot refresh pose");
        packet[20]^=1;
        require(write(pipes[1],packet.data(),packet.size())==64,"corrupt fixture write");
        require(imu_reader.read_once(pipes[0],5).status!=atom_imu::ReadStatus::sample,"bad IMU CRC rejected");
        close(pipes[0]); close(pipes[1]);

        char error[2048]{};
        std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(mj_loadXML(argv[2], nullptr, error, sizeof(error)), mj_deleteModel);
        require(bool(model), error);
        std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(model.get()), mj_deleteData);
        ModelMap map(model.get());
        auto real_joints = configured_joints;
        map.set_limits(model.get(), real_joints);
        std::vector<Sample> replay(12);
        for (size_t i=0;i<12;++i) {
            const auto& j=real_joints[i];
            const double expected=(j.lower+j.upper)/2;
            const double raw=j.offset+j.direction*j.ratio*expected+robstride::PositionAlignment::turn;
            receive(real_joints,replay,j.bus,ack(j.id),4);
            receive(real_joints,replay,j.bus,angle(j.id,float(raw)),4.01);
            require(replay[i].fresh(4.02),"startup multi-turn sample aligned");
            require(replay[i].alignment.turns()==1,"startup turn selected once");
            near(replay[i].q,expected,"project calibration directions and offsets");
        }
        const auto prior=replay[3].q;
        receive(real_joints,replay,real_joints[3].bus,angle(real_joints[3].id,float(replay[3].raw-robstride::PositionAlignment::turn)),4.03);
        require(replay[3].alignment.turns()==1,"runtime discontinuity cannot change startup turn");
        require(std::abs(replay[3].q-prior)>6,"runtime discontinuity remains visible, never clipped");
        require(!replay[3].fresh(4.3),"aligned samples expire");

        // Recorded D1 D2 power-cycle fixture, verified against LAN commit
        // 910626ceee9620acf41a66b76f68d862afee19c3. Same calibration, native can0..3.
        const double raw_degrees[]{30.2197246053,105.2734461302,.0415032643,
            328.9306815968,254.3139794807,.0146484796,330.1147631913,188.3373983627,.0585931580,
            29.4165046042,164.6948351545,-.0659189161};
        const int expected_turns[]{0,0,0,1,1,0,1,0,0,0,1,0};
        const double expected_degrees[]{17.7802754,62.2265539,-156.0415033,
            -16.9306816,61.8139795,-155.9853515,18.1147632,69.1626016,-156.0585932,
            -18.5834954,62.1948352,-156.0659189};
        std::vector<Sample> recorded(12);
        for (size_t i=0;i<12;++i) {
            const auto& j=real_joints[i];
            receive(real_joints,recorded,j.bus,ack(j.id),6);
            receive(real_joints,recorded,j.bus,angle(j.id,float(raw_degrees[i]*robstride::PositionAlignment::turn/360)),6.01);
            require(recorded[i].fresh(6.02),"D1 recorded feedback is valid");
            require(recorded[i].alignment.turns()==expected_turns[i],"D1 recorded startup turns");
            near(recorded[i].q,expected_degrees[i]*robstride::PositionAlignment::turn/360,"D1 recorded pose with current offsets");
        }
        auto runtime=recorded;
        const auto& runtime_joint=real_joints[3];
        const double original_raw=runtime[3].raw, original_q=runtime[3].q;
        const double turn=robstride::PositionAlignment::turn;
        receive(real_joints,runtime,runtime_joint.bus,angle(runtime_joint.id,float(original_raw-turn)),6.03,true);
        near(runtime[3].q,original_q,"negative encoder turn jump preserves display pose");
        require(runtime[3].alignment.turns()==0 && runtime[3].turn_updates==1,"negative turn correction is explicit");
        near(runtime[3].raw,original_raw-turn,"negative jump raw is retained");
        receive(real_joints,runtime,runtime_joint.bus,angle(runtime_joint.id,float(original_raw)),6.05,true);
        near(runtime[3].q,original_q,"positive encoder turn jump preserves display pose");
        require(runtime[3].alignment.turns()==1 && runtime[3].turn_updates==2,"positive turn correction is explicit");
        receive(real_joints,runtime,runtime_joint.bus,angle(runtime_joint.id,float(original_raw+2*turn+.03)),6.07,true);
        near(runtime[3].q,original_q-.03,"multi-turn jump retains small actual displacement and direction");
        require(runtime[3].alignment.turns()==3 && runtime[3].turn_updates==3,"multi-turn correction selected by joint limits");
        auto stale=recorded;
        receive(real_joints,stale,runtime_joint.bus,angle(runtime_joint.id,float(original_raw-turn)),6.5,true);
        require(stale[3].turn_updates==0 && std::abs(stale[3].q-original_q)>6,"stale reference cannot hide a turn discontinuity");
        auto continuous=recorded;
        for (int k=1;k<=64;++k) {
            const double stamp=6.01+k*.01;
            receive(real_joints,continuous,runtime_joint.bus,ack(runtime_joint.id),stamp);
            receive(real_joints,continuous,runtime_joint.bus,angle(runtime_joint.id,float(original_raw+k*.1)),stamp,true);
        }
        require(continuous[3].turn_updates==0,"actual gradual physical revolution is not treated as encoder jump");
        near(continuous[3].q,original_q-6.4,"actual gradual physical revolution remains measurable");
        for (size_t i : {2u,5u,8u,11u}) {
            const auto& j=real_joints[i];
            require(limit_status(j,j.position(0))==LimitStatus::in_tolerance,"zero calf feedback inside 0.01 rad tolerance");
            require(limit_status(j,j.lower-j.feedback_tolerance-.001)==LimitStatus::outside,"real calf overtravel remains a warning");
        }
        const auto& fr=real_joints[4];
        const double reported=fr.position(.930);
        require(limit_status(fr,reported)==LimitStatus::outside,"reported FR thigh is beyond model bounds");
        require(limit_status(fr,reported-robstride::PositionAlignment::turn)==LimitStatus::outside,"subtracting 2pi cannot repair FR thigh pose");
        require(limit_status(fr,reported+robstride::PositionAlignment::turn)==LimitStatus::outside,"adding 2pi cannot repair FR thigh pose");
        auto probe=std::vector<Sample>(12);
        receive(real_joints,probe,fr.bus,ack(fr.id),7);
        receive(real_joints,probe,fr.bus,angle(fr.id,.930f),7.01);
        require(!probe[4].fresh(7.02) && !probe[4].alignment_error.empty(),"invalid startup pose is not silently wrapped");
        std::set<int> addresses(map.qpos.begin(), map.qpos.end());
        require(addresses.size() == 12, "12 unique joint qpos addresses");
        std::array<double, 4> q{2, 0, 0, 0}; require(normalize(q), "unit quaternion normalization");
        near(q[0], 1, "wxyz scalar first");
        const auto original_names = joints;
        for (size_t i = 0; i < 12; ++i) {
            samples[i].stopped = true; samples[i].fault = samples[i].read_error = false;
            samples[i].stamp = samples[i].stop_stamp = 5;
            samples[i].q = 0.01 * i;
        }
        map.apply(model.get(), data.get(), samples, q, 5.01);
        for (size_t i = 0; i < 12; ++i)
            near(data->qpos[map.qpos[i]], 0.01 * i, "every named joint updated");
        samples[0].q = 100;
        map.apply(model.get(), data.get(), samples, q, 5.02);
        near(data->qpos[map.qpos[0]], 100, "out-of-limit angle is NOT clipped");
        samples[0].q = 200; // Stale incoming state must not overwrite last rendered sample.
        map.apply(model.get(), data.get(), samples, q, 5.3);
        near(data->qpos[map.qpos[0]], 100, "stale sample freezes last rendered position");
        mj_resetData(model.get(), data.get());
        map.apply(model.get(), data.get(), samples, q, 5.3);
        near(data->qpos[map.qpos[0]], 100, "viewer reset cannot fabricate a fresh pose for stale joints");
        near(data->qpos[map.base + 2], 0.4, "base height fixed");
        near(data->time, 0, "no integration");
        const int base_body = mj_name2id(model.get(), mjOBJ_BODY, "base");
        const double half = std::sqrt(0.5);
        for (int axis = 0; axis < 3; ++axis) {
            q = {half, 0, 0, 0}; q[axis + 1] = half;
            map.apply(model.get(), data.get(), samples, q, 5.3);
            const auto* rotation = data->xmat + 9 * base_body;
            const double expected[3][9] = {{1,0,0, 0,0,-1, 0,1,0},
                                          {0,0,1, 0,1,0, -1,0,0},
                                          {0,-1,0, 1,0,0, 0,0,1}};
            for (int k = 0; k < 9; ++k) near(rotation[k], expected[axis][k], "positive 90-degree body rotation");
        }
        q = {0,0,0,0}; require(!normalize(q), "zero quaternion rejected");
        q = {1,0,std::numeric_limits<double>::quiet_NaN(),0}; require(!normalize(q), "NaN quaternion rejected");
        std::cout << "PASS " << checks << " checks: protocol, 12-bus/ID mapping, freshness, model and IMU axes\n";
        return 0;
    } catch (const std::exception& e) { std::cerr << "FAIL: " << e.what() << '\n'; return 1; }
}
