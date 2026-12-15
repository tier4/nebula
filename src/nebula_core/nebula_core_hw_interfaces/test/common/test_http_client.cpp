// Copyright 2026 TIER IV, Inc.

#include "nebula_core_hw_interfaces/connections/http_client.hpp"
#include "nebula_core_hw_interfaces/connections/socket_utils.hpp"

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace nebula::drivers::connections
{

using std::chrono_literals::operator""ms;

static const char * const g_localhost_ip = "127.0.0.1";
static const uint16_t g_server_port = 8081;

class HttpServer
{
public:
  explicit HttpServer(uint16_t port)
  {
    fd_ = socket(AF_INET, SOCK_STREAM, 0);
    if (fd_ == -1) throw std::runtime_error("Failed to create server socket");

    int opt = 1;
    setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR | SO_REUSEPORT, &opt, sizeof(opt));

    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = INADDR_ANY;
    address.sin_port = htons(port);

    if (bind(fd_, (struct sockaddr *)&address, sizeof(address)) < 0) {
      throw std::runtime_error("Bind failed");
    }

    if (listen(fd_, 3) < 0) {
      throw std::runtime_error("Listen failed");
    }

    running_ = true;
    thread_ = std::thread([this]() {
      while (running_) {
        sockaddr_in client_addr{};
        int addrlen = sizeof(client_addr);
        int new_socket = accept(
          fd_, reinterpret_cast<struct sockaddr *>(&client_addr),
          reinterpret_cast<socklen_t *>(&addrlen));
        if (new_socket < 0) {
          if (running_)
            continue;
          else
            break;
        }

        char buffer[1024] = {0};
        ssize_t valread = read(new_socket, buffer, 1024);
        if (valread > 0) {
          std::string request(buffer, valread);
          std::string response;
          if (request.find("GET") == 0) {
            if (request.find("/strict") != std::string::npos) {
              const bool has_header_terminator = request.find("\r\n\r\n") != std::string::npos;
              const bool has_connection_close =
                request.find("Connection: close") != std::string::npos;
              if (!has_header_terminator || !has_connection_close) {
                std::this_thread::sleep_for(std::chrono::milliseconds(200));
                ::close(new_socket);
                continue;
              }
              response = "HTTP/1.1 200 OK\r\nContent-Length: 9\r\n\r\nStrict-OK";
            } else if (request.find("/chunked") != std::string::npos) {
              response = "HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\n\r\n";
              response += "5\r\nHello\r\n";
              response += "1\r\n \r\n";
              response += "6\r\nWorld!\r\n";
              response += "0\r\n\r\n";
            } else if (request.find("/slow") != std::string::npos) {
              std::this_thread::sleep_for(std::chrono::milliseconds(200));
              response = "HTTP/1.1 200 OK\r\nContent-Length: 4\r\n\r\nSlow";
            } else if (request.find("/large") != std::string::npos) {
              response = "HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\n\r\n";
              std::string large_chunk(5000, 'A');
              char len_buf[24];
              snprintf(len_buf, sizeof(len_buf), "%zx\r\n", large_chunk.length());
              response += len_buf;
              response += large_chunk;
              response += "\r\n";
              response += len_buf;
              response += large_chunk;
              response += "\r\n";
              response += "0\r\n\r\n";
            } else if (request.find("/error") != std::string::npos) {
              response = "HTTP/1.1 500 Internal Server Error\r\nContent-Length: 9\r\n\r\nErrorBody";
            } else if (request.find("/drop") != std::string::npos) {
              response = "HTTP/1.1 200 OK\r\nContent-Length: 100\r\n\r\nPartial";
              send(new_socket, response.c_str(), response.length(), 0);
              ::close(new_socket);
              continue;
            } else {
              response = "HTTP/1.1 200 OK\r\nContent-Length: 13\r\n\r\nHello, World!";
            }
          } else if (request.find("POST") == 0) {
            auto body_pos = request.find("\r\n\r\n");
            std::string body = (body_pos != std::string::npos) ? request.substr(body_pos + 4) : "";
            response = "HTTP/1.1 200 OK\r\nContent-Length: " + std::to_string(body.length()) +
                       "\r\n\r\n" + body;
          }
          send(new_socket, response.c_str(), response.length(), 0);
        }
        ::close(new_socket);
      }
    });
  }

  ~HttpServer()
  {
    running_ = false;
    shutdown(fd_, SHUT_RDWR);
    ::close(fd_);
    if (thread_.joinable()) thread_.join();
  }

private:
  int fd_;
  std::atomic_bool running_;
  std::thread thread_;
};

TEST(TestHttpClient, TestGet)
{
  HttpServer server(g_server_port);
  HttpClient client(g_localhost_ip, g_server_port);
  auto response = client.get("/test");
  ASSERT_EQ(response, "Hello, World!");
}

TEST(TestHttpClient, TestPost)
{
  HttpServer server(g_server_port);
  HttpClient client(g_localhost_ip, g_server_port);
  std::string body = "test_body";
  auto response = client.post("/test", body);
  ASSERT_EQ(response, body);
}

TEST(TestHttpClient, TestChunkedResponse)
{
  HttpServer server(g_server_port);
  HttpClient client(g_localhost_ip, g_server_port);
  try {
    client.get("/chunked");
    FAIL() << "Expected exception";
  } catch (const SocketError & e) {
    EXPECT_STREQ(e.what(), "Invalid HTTP response: chunked transfer encoding is not supported");
  }
}

TEST(TestHttpClient, TestTimeout)
{
  HttpClient client(g_localhost_ip, 9998);
  try {
    client.get("/test", 100);
    FAIL() << "Expected exception";
  } catch (const SocketError & e) {
    EXPECT_STREQ(e.what(), "Connection refused");
  }
}

TEST(TestHttpClient, TestConnectionFailure)
{
  HttpClient client(g_localhost_ip, 9997);
  try {
    client.get("/test");
    FAIL() << "Expected exception";
  } catch (const SocketError & e) {
    EXPECT_STREQ(e.what(), "Connection refused");
  }
}

TEST(TestHttpClient, TestInvalidHost)
{
  ASSERT_THROW(HttpClient("invalid_ip", 80), UsageError);
  ASSERT_THROW(HttpClient("256.0.0.1", 80), UsageError);
}

TEST(TestHttpClient, TestRobustHeaderParsing)
{
  uint16_t port = 8082;
  std::thread server_thread([port]() {
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    int opt = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port = htons(port);
    if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) == 0) {
      listen(fd, 1);
      int client = accept(fd, nullptr, nullptr);
      if (client >= 0) {
        char buf[1024];
        if (read(client, buf, 1024) > 0) {
          // Send weird header: Content-Length:5 (no space)
          std::string resp = "HTTP/1.1 200 OK\r\nContent-Length:5\r\n\r\nHello";
          send(client, resp.c_str(), resp.length(), 0);
        }
        close(client);
      }
      close(fd);
    }
  });

  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  HttpClient client(g_localhost_ip, port);
  auto resp = client.get("/robust");
  ASSERT_EQ(resp, "Hello");
  if (server_thread.joinable()) server_thread.join();
}

TEST(TestHttpClient, TestEmptyResponse)
{
  HttpServer server(g_server_port);
  HttpClient client(g_localhost_ip, g_server_port);
  auto response = client.get("/anything");
  ASSERT_EQ(response, "Hello, World!");
}

TEST(TestHttpClient, TestSlowServer)
{
  HttpServer server(g_server_port);
  HttpClient client(g_localhost_ip, g_server_port);
  try {
    client.get("/slow", 50);
    FAIL() << "Expected exception";
  } catch (const SocketError & e) {
    EXPECT_STREQ(e.what(), "HTTP receive timeout");
  }
}

TEST(TestHttpClient, TestLargeChunkedResponse)
{
  HttpServer server(g_server_port);
  HttpClient client(g_localhost_ip, g_server_port);
  try {
    client.get("/large");
    FAIL() << "Expected exception";
  } catch (const SocketError & e) {
    EXPECT_STREQ(e.what(), "Invalid HTTP response: chunked transfer encoding is not supported");
  }
}

TEST(TestHttpClient, TestEndpointNormalization)
{
  HttpServer server(g_server_port);
  HttpClient client(g_localhost_ip, g_server_port);
  // Missing leading slash, client should prefix it automatically.
  // Should hit fallback Hello World
  auto response = client.get("normalize");
  EXPECT_EQ(response, "Hello, World!");
}

TEST(TestHttpClient, TestGetRequestFraming)
{
  HttpServer server(g_server_port);
  HttpClient client(g_localhost_ip, g_server_port);
  auto response = client.get("/strict", 500);
  EXPECT_EQ(response, "Strict-OK");
}

TEST(TestHttpClient, TestServerError)
{
  HttpServer server(g_server_port);
  HttpClient client(g_localhost_ip, g_server_port);
  auto response = client.get("/error");
  // Our HttpClient presently extracts body regardless of status code if parsable
  EXPECT_EQ(response, "ErrorBody");
}

TEST(TestHttpClient, TestConnectionDropMidResponse)
{
  HttpServer server(g_server_port);
  HttpClient client(g_localhost_ip, g_server_port);
  try {
    client.get("/drop");
    FAIL() << "Expected exception";
  } catch (const SocketError & e) {
    EXPECT_STREQ(e.what(), "Connection closed");
  }
}

/// A server on an ephemeral port that sends scripted bytes to the first client and records its
/// request. After the script, the connection is closed or held open.
class ScriptedServer
{
public:
  struct Step
  {
    std::string bytes;
    std::chrono::milliseconds delay_after{0};
  };

  ScriptedServer(std::vector<Step> script, bool hold_open_after_script = false)
  : script_(std::move(script)), hold_open_(hold_open_after_script)
  {
    fd_ = socket(AF_INET, SOCK_STREAM, 0);
    if (fd_ == -1) throw std::runtime_error("Failed to create server socket");

    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = 0;
    if (bind(fd_, reinterpret_cast<sockaddr *>(&address), sizeof(address)) < 0) {
      throw std::runtime_error("Bind failed");
    }
    socklen_t len = sizeof(address);
    getsockname(fd_, reinterpret_cast<sockaddr *>(&address), &len);
    port_ = ntohs(address.sin_port);

    if (listen(fd_, 1) < 0) throw std::runtime_error("Listen failed");

    thread_ = std::thread([this]() {
      int client = accept(fd_, nullptr, nullptr);
      if (client < 0) return;

      // Read the request up to the end of the headers (and the body, if announced)
      std::string request;
      char buffer[1024];
      while (request.find("\r\n\r\n") == std::string::npos) {
        ssize_t n = read(client, buffer, sizeof(buffer));
        if (n <= 0) break;
        request.append(buffer, static_cast<size_t>(n));
      }
      {
        std::lock_guard lock(mutex_);
        request_ = request;
      }

      for (const auto & step : script_) {
        send(client, step.bytes.data(), step.bytes.size(), MSG_NOSIGNAL);
        std::this_thread::sleep_for(step.delay_after);
      }

      if (hold_open_) {
        // Wait until the client is done (closes) or the server is destroyed
        while (!stop_) {
          pollfd pfd{client, POLLIN, 0};
          if (poll(&pfd, 1, 20) > 0) {
            char c;
            if (read(client, &c, 1) <= 0) break;
          }
        }
      }
      ::close(client);
    });
  }

  ~ScriptedServer()
  {
    stop_ = true;
    shutdown(fd_, SHUT_RDWR);
    if (thread_.joinable()) thread_.join();
    ::close(fd_);
  }

  [[nodiscard]] uint16_t port() const { return port_; }

  [[nodiscard]] std::string request()
  {
    std::lock_guard lock(mutex_);
    return request_;
  }

private:
  std::vector<Step> script_;
  bool hold_open_;
  int fd_{-1};
  uint16_t port_{0};
  std::atomic_bool stop_{false};
  std::thread thread_;
  std::mutex mutex_;
  std::string request_;
};

/// Run a GET against a server that answers with `response` and return the error message, or the
/// body prefixed with "BODY:" on success
std::string get_from(const std::string & response, int timeout_ms = 1000)
{
  ScriptedServer server({{response}});
  HttpClient client(g_localhost_ip, server.port());
  try {
    return "BODY:" + client.get("/x", timeout_ms);
  } catch (const SocketError & e) {
    return e.what();
  }
}

TEST(TestHttpClientScripted, RequestsAreFramedAsHttp11)
{
  {
    ScriptedServer server({{"HTTP/1.1 200 OK\r\nContent-Length: 2\r\n\r\nOK"}});
    HttpClient client(g_localhost_ip, server.port());
    EXPECT_EQ(client.get("/api/status"), "OK");
    EXPECT_EQ(
      server.request(), "GET /api/status HTTP/1.1\r\nHost: 127.0.0.1\r\nConnection: close\r\n\r\n");
  }
  {
    ScriptedServer server({{"HTTP/1.1 200 OK\r\nContent-Length: 2\r\n\r\nOK"}});
    HttpClient client(g_localhost_ip, server.port());
    EXPECT_EQ(client.post("cmd", "a=1&b=2"), "OK");
    EXPECT_EQ(
      server.request().substr(0, server.request().find("\r\n\r\n") + 4),
      "POST /cmd HTTP/1.1\r\nHost: 127.0.0.1\r\n"
      "Content-Type: application/x-www-form-urlencoded\r\n"
      "Content-Length: 7\r\nConnection: close\r\n\r\n");
  }
}

TEST(TestHttpClientScripted, NegativeTimeoutIsRejected)
{
  HttpClient client(g_localhost_ip, 1);
  try {
    client.get("/x", -1);
    FAIL() << "expected an exception";
  } catch (const UsageError & e) {
    EXPECT_STREQ(e.what(), "timeout_ms must be non-negative");
  }
  EXPECT_THROW(client.post("/x", "", -5), UsageError);
  EXPECT_THROW(client.request("GET / HTTP/1.1\r\n\r\n", -1), UsageError);
}

TEST(TestHttpClientScripted, ZeroTimeoutDoesNotWaitForTheResponse)
{
  // Characterization: with a timeout of 0, the connection is made without a connect timeout, but
  // the receive deadline has already passed when the response is awaited.
  ScriptedServer server({{"HTTP/1.1 200 OK\r\nContent-Length: 2\r\n\r\nOK"}});
  HttpClient client(g_localhost_ip, server.port());
  try {
    client.get("/x", 0);
    FAIL() << "expected an exception";
  } catch (const SocketError & e) {
    EXPECT_STREQ(e.what(), "HTTP receive timeout");
  }
}

TEST(TestHttpClientScripted, HeaderAndBodyMayArriveInSeveralPieces)
{
  ScriptedServer server({
    {"HTTP/1.1 200 OK\r\nContent-Le", std::chrono::milliseconds(50)},
    {"ngth: 10\r\n\r", std::chrono::milliseconds(50)},  // cspell:ignore ngth
    {"\nHello", std::chrono::milliseconds(50)},
    {"Wor", std::chrono::milliseconds(50)},
    {"ld"},
  });
  HttpClient client(g_localhost_ip, server.port());
  // The header terminator itself is split across two pieces ("\r\n\r" and "\n")
  EXPECT_EQ(client.get("/pieces", 2000), "HelloWorld");
}

TEST(TestHttpClientScripted, BodyIsCutAtContentLength)
{
  EXPECT_EQ(get_from("HTTP/1.1 200 OK\r\nContent-Length: 3\r\n\r\nabcdef"), "BODY:abc");
}

TEST(TestHttpClientScripted, EmptyBodyIsReturnedWithoutWaiting)
{
  ScriptedServer server({{"HTTP/1.1 204 No Content\r\nContent-Length: 0\r\n\r\n"}}, true);
  HttpClient client(g_localhost_ip, server.port());
  EXPECT_EQ(client.get("/empty", 1000), "");
}

TEST(TestHttpClientScripted, ContentLengthIsParsedLeniently)
{
  EXPECT_EQ(get_from("HTTP/1.1 200 OK\r\ncontent-LENGTH:   \t4 \t\r\n\r\nbody"), "BODY:body");
  EXPECT_EQ(
    get_from("HTTP/1.1 200 OK\r\nServer: x\r\nContent-Length: 2\r\nX-Other: 5\r\n\r\nhi"),
    "BODY:hi");
}

TEST(TestHttpClientScripted, MalformedResponsesAreRejectedWithAnExplanation)
{
  EXPECT_EQ(get_from("HTTP/1.1 200 OK\r\n\r\n"), "Invalid HTTP response: malformed status line");
  EXPECT_EQ(
    get_from("FTP/1.1 200 OK\r\nContent-Length: 1\r\n\r\nx"),
    "Invalid HTTP response: status line does not start with HTTP/");
  EXPECT_EQ(
    get_from("HTTP/1.1 200 OK\r\nServer: x\r\n\r\nx"),
    "Invalid HTTP response: missing Content-Length");
  EXPECT_EQ(
    get_from("HTTP/1.1 200 OK\r\nContent-Length:\r\nServer: x\r\n\r\nx"),
    "Invalid HTTP response: malformed Content-Length");
  EXPECT_EQ(
    get_from("HTTP/1.1 200 OK\r\nContent-Length:  \t \r\n\r\nx"),
    "Invalid HTTP response: malformed Content-Length");
  EXPECT_EQ(
    get_from("HTTP/1.1 200 OK\r\nContent-Length: abc\r\n\r\nx"),
    "Invalid HTTP response: non-numeric Content-Length");
  EXPECT_EQ(
    get_from("HTTP/1.1 200 OK\r\nContent-Length: -1\r\n\r\nx"),
    "Invalid HTTP response: non-numeric Content-Length");
  EXPECT_EQ(
    get_from("HTTP/1.1 200 OK\r\nContent-Length: 12 34\r\n\r\nx"),
    "Invalid HTTP response: non-numeric Content-Length");
  EXPECT_EQ(
    get_from("HTTP/1.1 200 OK\r\nTRANSFER-Encoding: Chunked\r\n\r\n0\r\n\r\n"),
    "Invalid HTTP response: chunked transfer encoding is not supported");
}

TEST(TestHttpClientScripted, ContentLengthBeyondTheRangeIsRejected)
{
  const std::string message =
    get_from("HTTP/1.1 200 OK\r\nContent-Length: 99999999999999999999999999\r\n\r\nx");
  EXPECT_EQ(message.rfind("Invalid HTTP response: Content-Length out of range: ", 0), 0U)
    << message;
}

TEST(TestHttpClientScripted, ServerThatSendsNothingAndClosesIsAnError)
{
  ScriptedServer server({});
  HttpClient client(g_localhost_ip, server.port());
  EXPECT_THROW(client.get("/x", 500), SocketError);
}

TEST(TestHttpClientScripted, ServerThatStopsMidBodyTimesOut)
{
  // The connection stays open but the body never completes
  ScriptedServer server({{"HTTP/1.1 200 OK\r\nContent-Length: 10\r\n\r\nabc"}}, true);
  HttpClient client(g_localhost_ip, server.port());
  const auto start = std::chrono::steady_clock::now();
  try {
    client.get("/x", 200);
    FAIL() << "expected an exception";
  } catch (const SocketError & e) {
    EXPECT_STREQ(e.what(), "HTTP receive timeout");
  }
  const auto elapsed = std::chrono::steady_clock::now() - start;
  EXPECT_GE(elapsed, 190ms);
  EXPECT_LT(elapsed, 2000ms);
}

TEST(TestHttpClientScripted, RawRequestsAreSentAsIs)
{
  ScriptedServer server({{"HTTP/1.1 200 OK\r\nContent-Length: 4\r\n\r\npong"}});
  HttpClient client(g_localhost_ip, server.port());
  const std::string raw = "PING /raw HTTP/1.1\r\nHost: custom\r\n\r\n";
  EXPECT_EQ(client.request(raw, 1000), "pong");
  EXPECT_EQ(server.request(), raw);
}

}  // namespace nebula::drivers::connections

int main(int argc, char * argv[])
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
