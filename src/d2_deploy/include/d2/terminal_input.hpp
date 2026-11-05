#pragma once
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <stdexcept>
#include <termios.h>
#include <unistd.h>

namespace d2 {
// launch owns stdin. Open the controlling terminal directly, including inside tmux.
class TerminalInput {
    int fd_=-1,flags_=-1;
    bool owned_=false,changed_=false;
    termios saved_{};
public:
    TerminalInput(bool enabled,bool required) {
        if(!enabled)return;
        fd_=::open("/dev/tty",O_RDWR|O_NONBLOCK|O_CLOEXEC|O_NOCTTY);
        owned_=fd_>=0;
        if(fd_<0) {
            if(required)throw std::runtime_error("Keyboard requires a controlling TTY; launch from SSH -t or tmux, or select joystick input");
            fd_=STDIN_FILENO; // Software acceptance can feed a pipe, or /dev/null.
        }
        flags_=fcntl(fd_,F_GETFL);
        if(isatty(fd_)) {
            if(tcgetattr(fd_,&saved_)<0) {close_owned();throw std::runtime_error("Cannot read keyboard terminal settings");}
            auto raw=saved_;raw.c_lflag&=~(ICANON|ECHO);raw.c_cc[VMIN]=0;raw.c_cc[VTIME]=0;
            if(tcsetattr(fd_,TCSANOW,&raw)<0) {close_owned();throw std::runtime_error("Cannot configure keyboard terminal");}
            changed_=true;
        }
        if(flags_>=0)fcntl(fd_,F_SETFL,flags_|O_NONBLOCK);
    }
    ~TerminalInput() {
        if(changed_)tcsetattr(fd_,TCSANOW,&saved_);
        if(!owned_&&flags_>=0)fcntl(fd_,F_SETFL,flags_);
        close_owned();
    }
    TerminalInput(const TerminalInput&)=delete;
    TerminalInput& operator=(const TerminalInput&)=delete;
    ssize_t read(char* data,size_t size) {
        if(fd_<0)return 0;
        pollfd state{fd_,POLLIN,0};
        const int result=::poll(&state,1,0);
        if(result<0&&errno!=EINTR)throw std::runtime_error("Terminal poll failed");
        // Let the native loop run its healthy-feedback damping/STOP path.
        if(state.revents&(POLLERR|POLLNVAL|POLLHUP))return -1;
        const auto count=::read(fd_,data,size);
        if(count<0&&(errno==EAGAIN||errno==EWOULDBLOCK||errno==EINTR))return 0;
        if(count<0)throw std::runtime_error("Terminal read failed");
        return count;
    }
private:
    void close_owned(){if(owned_&&fd_>=0)::close(fd_);fd_=-1;}
};
} // namespace d2
