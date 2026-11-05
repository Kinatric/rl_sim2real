#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>

namespace d2 {

class Sha256 {
public:
    void update(const uint8_t* data, std::size_t size) {
        bit_count_ += static_cast<uint64_t>(size) * 8U;
        while(size) {
            const auto count=std::min(size,buffer_.size()-buffer_size_);
            std::copy_n(data,count,buffer_.begin()+buffer_size_);
            data+=count; size-=count; buffer_size_+=count;
            if(buffer_size_==buffer_.size()) { transform(buffer_.data()); buffer_size_=0; }
        }
    }

    std::string finish() {
        buffer_[buffer_size_++]=0x80;
        if(buffer_size_>56) {
            std::fill(buffer_.begin()+buffer_size_,buffer_.end(),0);
            transform(buffer_.data()); buffer_size_=0;
        }
        std::fill(buffer_.begin()+buffer_size_,buffer_.begin()+56,0);
        for(int i=0;i<8;++i) buffer_[63-i]=uint8_t(bit_count_>>(8*i));
        transform(buffer_.data());
        std::ostringstream output;
        output<<std::hex<<std::setfill('0');
        for(const auto value:state_) output<<std::setw(8)<<value;
        return output.str();
    }

private:
    static uint32_t rotate(uint32_t value,uint32_t count) {
        return (value>>count)|(value<<(32-count));
    }
    void transform(const uint8_t* block) {
        static constexpr std::array<uint32_t,64> k{
            0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,
            0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
            0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,
            0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
            0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,
            0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
            0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,
            0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2};
        std::array<uint32_t,64> words{};
        for(int i=0;i<16;++i)
            words[i]=(uint32_t(block[4*i])<<24)|(uint32_t(block[4*i+1])<<16)|
                     (uint32_t(block[4*i+2])<<8)|uint32_t(block[4*i+3]);
        for(int i=16;i<64;++i) {
            const auto s0=rotate(words[i-15],7)^rotate(words[i-15],18)^(words[i-15]>>3);
            const auto s1=rotate(words[i-2],17)^rotate(words[i-2],19)^(words[i-2]>>10);
            words[i]=words[i-16]+s0+words[i-7]+s1;
        }
        auto a=state_[0],b=state_[1],c=state_[2],d=state_[3];
        auto e=state_[4],f=state_[5],g=state_[6],h=state_[7];
        for(int i=0;i<64;++i) {
            const auto s1=rotate(e,6)^rotate(e,11)^rotate(e,25);
            const auto choose=(e&f)^((~e)&g);
            const auto t1=h+s1+choose+k[i]+words[i];
            const auto s0=rotate(a,2)^rotate(a,13)^rotate(a,22);
            const auto majority=(a&b)^(a&c)^(b&c);
            const auto t2=s0+majority;
            h=g; g=f; f=e; e=d+t1; d=c; c=b; b=a; a=t1+t2;
        }
        state_[0]+=a; state_[1]+=b; state_[2]+=c; state_[3]+=d;
        state_[4]+=e; state_[5]+=f; state_[6]+=g; state_[7]+=h;
    }

    std::array<uint32_t,8> state_{0x6a09e667,0xbb67ae85,0x3c6ef372,0xa54ff53a,
                                  0x510e527f,0x9b05688c,0x1f83d9ab,0x5be0cd19};
    std::array<uint8_t,64> buffer_{};
    std::size_t buffer_size_=0;
    uint64_t bit_count_=0;
};

inline std::string sha256_file(const std::filesystem::path& path) {
    std::ifstream input(path,std::ios::binary);
    if(!input) throw std::runtime_error("Unable to open integrity input: "+path.string());
    Sha256 digest;
    std::array<uint8_t,64*1024> block{};
    while(input) {
        input.read(reinterpret_cast<char*>(block.data()),block.size());
        const auto count=input.gcount();
        if(count>0) digest.update(block.data(),static_cast<std::size_t>(count));
    }
    if(!input.eof()) throw std::runtime_error("Unable to read integrity input: "+path.string());
    return digest.finish();
}

inline std::string sha256_text(const std::string& value) {
    Sha256 hash;
    hash.update(reinterpret_cast<const uint8_t*>(value.data()),value.size());
    return hash.finish();
}

} // namespace d2
