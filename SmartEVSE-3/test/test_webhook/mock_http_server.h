/*
;    Project: Smart EVSE v3
;
;    test/webhook/mock_http_server.h - minimal TCP mock HTTP server + client
;    for the native webhook tests (POSIX sockets, no external dependencies).
;
;    Permission is hereby granted, free of charge, to any person obtaining a copy
;    of this software and associated documentation files (the "Software"), to deal
;    in the Software without restriction, including without limitation the rights
;    to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
;    copies of the Software, and to permit persons to whom the Software is
;    furnished to do so, subject to the following conditions:
;
;    The above copyright notice and this permission notice shall be included in
;    all copies or substantial portions of the Software.
;
;    THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
;    IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
;    FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
;    AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
;    LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
;    OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
;    THE SOFTWARE.
 */

#ifndef MOCK_HTTP_SERVER_H
#define MOCK_HTTP_SERVER_H

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstdlib>
#include <cstring>
#include <cstdio>
#include <cstdint>
#include <string>
#include <vector>
#include <utility>
#include <mutex>
#include <thread>

struct MockRequest {
    std::string method;
    std::string path;
    std::string authorization;
    std::string body;
};

// Accepts connections on 127.0.0.1, records every request and answers with the
// queued responses (FIFO; 200 "{}" when the queue is empty).
class MockHttpServer {
  public:
    MockHttpServer() = default;
    ~MockHttpServer() { stop(); }
    MockHttpServer(const MockHttpServer &) = delete;
    MockHttpServer &operator=(const MockHttpServer &) = delete;

    bool start(uint16_t port = 0) {    // 0 = pick a free port
        fd_ = socket(AF_INET, SOCK_STREAM, 0);
        if (fd_ < 0) return false;
        int one = 1;
        setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
        sockaddr_in addr;
        memset(&addr, 0, sizeof(addr));
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        addr.sin_port = htons(port);
        if (bind(fd_, (sockaddr *)&addr, sizeof(addr)) != 0 || listen(fd_, 8) != 0) {
            stop();
            return false;
        }
        if (port == 0) {
            socklen_t len = sizeof(addr);
            if (getsockname(fd_, (sockaddr *)&addr, &len) != 0) {
                stop();
                return false;
            }
            port_ = ntohs(addr.sin_port);
        } else {
            port_ = port;
        }
        running_ = true;
        thread_ = std::thread(&MockHttpServer::serve, this);
        return true;
    }

    void stop(void) {
        if (!running_) return;
        running_ = false;
        if (fd_ >= 0) {
            shutdown(fd_, SHUT_RDWR);
            close(fd_);
            fd_ = -1;
        }
        if (thread_.joinable()) thread_.join();
    }

    uint16_t port(void) const { return port_; }

    void enqueueResponse(int status, const std::string &body = "{}") {
        std::lock_guard<std::mutex> guard(mtx_);
        responses_.push_back(std::make_pair(status, body));
    }

    std::vector<MockRequest> requests(void) {
        std::lock_guard<std::mutex> guard(mtx_);
        return requests_;
    }

  private:
    void serve(void) {
        while (running_) {
            int c = accept(fd_, nullptr, nullptr);
            if (c < 0) break;
            handle(c);
            close(c);
        }
    }

    void handle(int c) {
        std::string req;
        char buf[1024];
        size_t header_end = std::string::npos;
        while (header_end == std::string::npos) {
            ssize_t n = recv(c, buf, sizeof(buf), 0);
            if (n <= 0) return;
            req.append(buf, (size_t)n);
            header_end = req.find("\r\n\r\n");
        }

        size_t content_length = 0;
        size_t pos = req.find("Content-Length:");
        if (pos != std::string::npos) content_length = (size_t)strtoul(req.c_str() + pos + 15, nullptr, 10);
        while (req.size() < header_end + 4 + content_length) {
            ssize_t n = recv(c, buf, sizeof(buf), 0);
            if (n <= 0) return;
            req.append(buf, (size_t)n);
        }

        std::string head = req.substr(0, header_end);
        std::string body = req.substr(header_end + 4, content_length);

        MockRequest mr;
        size_t sp = head.find(' ');
        size_t sp2 = head.find(' ', sp + 1);
        if (sp != std::string::npos && sp2 != std::string::npos) {
            mr.method = head.substr(0, sp);
            mr.path = head.substr(sp + 1, sp2 - sp - 1);
        }
        size_t auth = head.find("Authorization:");
        if (auth != std::string::npos) {
            size_t eol = head.find("\r\n", auth);
            size_t begin = auth + sizeof("Authorization:") - 1;
            while (begin < head.size() && head[begin] == ' ') begin++;
            mr.authorization = head.substr(begin, (eol == std::string::npos ? head.size() : eol) - begin);
        }
        mr.body = body;
        {
            std::lock_guard<std::mutex> guard(mtx_);
            requests_.push_back(mr);
        }

        int status = 200;
        std::string rbody = "{}";
        {
            std::lock_guard<std::mutex> guard(mtx_);
            if (!responses_.empty()) {
                status = responses_.front().first;
                rbody = responses_.front().second;
                responses_.erase(responses_.begin());
            }
        }
        const char *text = (status == 200) ? "OK" : (status == 201) ? "Created" : (status == 409) ? "Conflict" : "Error";
        char hdr[192];
        int n = snprintf(hdr, sizeof(hdr),
                         "HTTP/1.1 %d %s\r\n"
                         "Content-Type: application/json\r\n"
                         "Content-Length: %zu\r\n"
                         "Connection: close\r\n\r\n",
                         status, text, rbody.size());
        if (n > 0) sendAll(c, hdr, (size_t)n);
        sendAll(c, rbody.data(), rbody.size());
    }

    static void sendAll(int c, const char *data, size_t len) {
        while (len > 0) {
            ssize_t n = send(c, data, len, 0);
            if (n <= 0) return;
            data += n;
            len -= (size_t)n;
        }
    }

    int fd_ = -1;
    uint16_t port_ = 0;
    bool running_ = false;
    std::thread thread_;
    std::mutex mtx_;
    std::vector<std::pair<int, std::string>> responses_;
    std::vector<MockRequest> requests_;
};

// Minimal blocking HTTP/1.1 client.
// Returns the HTTP status code, or -1 on connection/IO failure
// (the same failure class as an ESP32 HTTPClient timeout).
inline int mockHttpPost(uint16_t port, const std::string &path, const std::string &payload,
                        const std::string &token, std::string &response) {
    (void)response;
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return -1;

    sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons(port);
    if (connect(fd, (sockaddr *)&addr, sizeof(addr)) != 0) {
        close(fd);
        return -1;
    }

    std::string req = "POST " + path + " HTTP/1.1\r\n"
                      "Host: 127.0.0.1\r\n"
                      "Content-Type: application/json\r\n";
    if (!token.empty()) req += "Authorization: Bearer " + token + "\r\n";
    req += "Content-Length: " + std::to_string(payload.size()) + "\r\n"
           "Connection: close\r\n\r\n";
    req += payload;

    const char *p = req.data();
    size_t len = req.size();
    while (len > 0) {
        ssize_t n = send(fd, p, len, 0);
        if (n <= 0) {
            close(fd);
            return -1;
        }
        p += n;
        len -= (size_t)n;
    }

    std::string resp;
    char buf[1024];
    for (;;) {
        ssize_t n = recv(fd, buf, sizeof(buf), 0);
        if (n <= 0) break;
        resp.append(buf, (size_t)n);
    }
    close(fd);

    size_t sp = resp.find(' ');
    if (sp == std::string::npos) return -1;
    return atoi(resp.c_str() + sp + 1);
}

#endif
