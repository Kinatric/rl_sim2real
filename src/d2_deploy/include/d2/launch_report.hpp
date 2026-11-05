#pragma once
#include <cstdlib>
#include <fstream>
#include <string>

namespace d2 {
// Written only after native motor cleanup (or a hardware-free config check).
inline void write_exit_report(int code,const std::string& message) noexcept {
    const char* path=std::getenv("D2_LAUNCH_EXIT_REPORT");
    if(!path||!*path)return;
    try {
        std::ofstream report(path,std::ios::trunc);
        report<<"exit_code="<<code<<'\n'<<(code?"[ERROR] ":"[INFO] ")<<message<<'\n';
    } catch(...) {}
}
} // namespace d2
