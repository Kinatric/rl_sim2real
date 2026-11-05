#include "d2_terminal.hpp"
#include <iostream>
#include <poll.h>
#include <sys/socket.h>

namespace {
void require(bool ok,const char* message) {
    if(!ok)throw std::runtime_error(message);
}
struct Pair {
    int fd[2]{-1,-1};
    explicit Pair(bool socket) {
        require((socket?::socketpair(AF_UNIX,SOCK_STREAM|SOCK_CLOEXEC,0,fd) : ::pipe2(fd,O_CLOEXEC))==0,
                "Cannot create output fixture");
    }
    ~Pair(){for(int descriptor:fd)if(descriptor>=0)::close(descriptor);}
};
std::string read_line(int fd) {
    pollfd watched{fd,POLLIN,0};
    require(::poll(&watched,1,2000)>0,"Timed out waiting for display event");
    char data[4096];const auto count=::read(fd,data,sizeof(data));
    require(count>0,"No display event received");
    return std::string(data,std::size_t(count));
}
void readable_output(bool socket) {
    Pair pair(socket);
    const auto flags=::fcntl(pair.fd[1],F_GETFL);
    {
        d2_terminal::Display display(pair.fd[1]);
        require(::fcntl(pair.fd[1],F_GETFL)==flags,"Display changed shared stdout flags");
        display.event("INFO","output fixture ready");
        require(read_line(pair.fd[0]).find("output fixture ready")!=std::string::npos,"Missing output marker");
        display.finish();
    }
    require(::fcntl(pair.fd[1],F_GETFL)==flags,"Display closed or changed caller stdout");
}
void regular_file() {
    char name[]="/tmp/d2-terminal-XXXXXX";
    const int fd=::mkstemp(name);require(fd>=0,"Cannot create file fixture");
    ::unlink(name);
    const auto flags=::fcntl(fd,F_GETFL);
    {
        d2_terminal::Display display(fd);
        display.event("INFO","file fixture ready");display.finish();
    }
    char data[4096]{};const auto count=::pread(fd,data,sizeof(data),0);
    require(count>0&&std::string(data,std::size_t(count)).find("file fixture ready")!=std::string::npos,"Missing file output");
    require(::fcntl(fd,F_GETFL)==flags,"File flags changed");::close(fd);
}
void full_socket_does_not_block() {
    Pair pair(true);int buffer=4096;
    require(::setsockopt(pair.fd[1],SOL_SOCKET,SO_SNDBUF,&buffer,sizeof(buffer))==0,"Cannot set socket buffer");
    char bytes[4096]{};
    while(::send(pair.fd[1],bytes,sizeof(bytes),MSG_DONTWAIT|MSG_NOSIGNAL)>0){}
    require(errno==EAGAIN||errno==EWOULDBLOCK,"Socket fixture not full");
    const auto flags=::fcntl(pair.fd[1],F_GETFL);
    {
        d2_terminal::Display display(pair.fd[1]);
        for(int i=0;i<1000;++i)display.event("INFO","backpressure fixture");
        const auto began=d2_terminal::Clock::now();display.finish();
        require(d2_terminal::Clock::now()-began<std::chrono::milliseconds(800),"Socket backpressure blocked shutdown");
    }
    require(::fcntl(pair.fd[1],F_GETFL)==flags,"Full socket changed shared stdout flags");
}
void closed_peer_does_not_kill_process() {
    Pair pair(true);
    ::close(pair.fd[0]);pair.fd[0]=-1;
    d2_terminal::Display display(pair.fd[1]);
    display.event("ERROR","closed socket fixture");display.finish();
}
}
int main() {
    try {
        ::unsetenv("D2_LAUNCH_TTY");::signal(SIGPIPE,SIG_DFL);
        readable_output(true);readable_output(false);regular_file();
        full_socket_does_not_block();closed_peer_does_not_kill_process();
        std::cout<<"terminal output PASS: journal socket, pipe, file, backpressure, closed peer; shared flags unchanged\n";
        return 0;
    } catch(const std::exception& error) {std::cerr<<error.what()<<'\n';return 1;}
}
