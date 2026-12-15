// v2v.cpp - UDP 소켓 (QNX도 POSIX 소켓 그대로. 빌드할 때 LIBS에 socket 추가)
#include "v2v.hpp"

#include <arpa/inet.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <cstring>

V2VSocket::~V2VSocket() { close(); }

void V2VSocket::close()
{
    if (fd_ >= 0) { ::close(fd_); fd_ = -1; }
}

bool V2VSocket::openTx(const char* peer, int port)
{
    fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) { std::perror("[v2v] socket"); return false; }
    const int on = 1;
    setsockopt(fd_, SOL_SOCKET, SO_BROADCAST, &on, sizeof(on));   // 브로드캐스트 주소도 쓸 수 있게

    std::memset(&dst_, 0, sizeof(dst_));
    dst_.sin_family = AF_INET;
    dst_.sin_port   = htons((uint16_t)port);
    if (inet_pton(AF_INET, peer, &dst_.sin_addr) != 1) {
        std::fprintf(stderr, "[v2v] bad peer address: %s\n", peer);
        close();
        return false;
    }
    return true;
}

bool V2VSocket::openRx(int port, int timeoutMs)
{
    fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) { std::perror("[v2v] socket"); return false; }
    const int on = 1;
    setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));

    timeval tv;
    tv.tv_sec  = timeoutMs / 1000;
    tv.tv_usec = (timeoutMs % 1000) * 1000;
    setsockopt(fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    sockaddr_in a;
    std::memset(&a, 0, sizeof(a));
    a.sin_family      = AF_INET;
    a.sin_port        = htons((uint16_t)port);
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    if (::bind(fd_, (sockaddr*)&a, sizeof(a)) < 0) {
        std::perror("[v2v] bind");
        close();
        return false;
    }
    return true;
}

bool V2VSocket::send(const V2VMsg& m)
{
    if (fd_ < 0) return false;
    const ssize_t n = ::sendto(fd_, &m, sizeof(m), 0, (const sockaddr*)&dst_, sizeof(dst_));
    return n == (ssize_t)sizeof(m);
}

int V2VSocket::recv(V2VMsg& m)
{
    if (fd_ < 0) return -1;
    const ssize_t n = ::recvfrom(fd_, &m, sizeof(m), 0, nullptr, nullptr);
    if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) return 0;
        return -1;
    }
    if (n != (ssize_t)sizeof(m) || m.magic != V2V_MAGIC) return -2;
    return 1;
}
