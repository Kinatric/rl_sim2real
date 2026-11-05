#pragma once
#include "d2/concurrency.hpp"
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <thread>
#include <chrono>

namespace d2 {
// Logging is best effort. A full queue, failed disk or slow writer never waits
// in the producer and never changes the motor controller's state.
template<class Row,std::size_t Capacity=512> class AsyncCsv {
    struct Data {
        std::ofstream file;SpscQueue<Row,Capacity> rows;
        std::atomic<bool> stop{false},done{false},failed{false};
        std::atomic<uint64_t> dropped{0};
    };
    std::shared_ptr<Data> data_=std::make_shared<Data>();
    std::thread worker_;
public:
    using Header=std::function<void(std::ostream&)>;
    using Write=std::function<void(std::ostream&,const Row&)>;
    AsyncCsv(const std::filesystem::path& path,Header header,Write write) {
        try {
            if(!path.parent_path().empty())std::filesystem::create_directories(path.parent_path());
            data_->file.open(path);
            if(!data_->file)throw std::runtime_error("CSV open failed");
            header(data_->file);
            auto data=data_;
            worker_=std::thread([data,write=std::move(write)] {
                try {
                    for(;;) {
                        Row row;
                        if(!data->rows.pop(row)) {
                            if(data->stop)break;
                            std::this_thread::sleep_for(std::chrono::milliseconds(1));continue;
                        }
                        write(data->file,row);
                        if(!data->file){data->failed=true;break;}
                    }
                    data->file.flush();if(!data->file)data->failed=true;
                } catch(...) {data->failed=true;}
                data->done=true;
            });
        } catch(...) {data_->failed=true;data_->done=true;}
    }
    ~AsyncCsv(){close();}
    bool push(const Row& row) noexcept {
        try {
            if(!data_->failed&&!data_->stop&&data_->rows.push(row))return true;
        } catch(...) {data_->failed=true;}
        ++data_->dropped;return false;
    }
    uint64_t dropped()const{return data_->dropped.load();}
    bool failed()const{return data_->failed.load();}
    bool close() {
        data_->stop=true;
        for(int i=0;i<100&&!data_->done;++i)std::this_thread::sleep_for(std::chrono::milliseconds(1));
        if(worker_.joinable()){if(data_->done)worker_.join();else worker_.detach();}
        return data_->done&&!data_->failed;
    }
};
} // namespace d2
