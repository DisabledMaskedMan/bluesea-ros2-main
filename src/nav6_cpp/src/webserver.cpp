#include "nav6_cpp/webserver.hpp"
#include <boost/asio.hpp>
#include <boost/beast.hpp>
#include <chrono>
#include <fstream>
#include <map>
#include <sstream>
#include <thread>

namespace nav6_cpp {
namespace asio = boost::asio;
namespace beast = boost::beast;
namespace http = beast::http;
using tcp = asio::ip::tcp;
namespace {
struct Router {
  Config::Web config;
  WebServer::State state;
  WebServer::Health health;
  std::map<std::string, std::pair<std::string, std::string>> files;
  http::response<http::string_body> route(const http::request<http::string_body> &req) const {
    http::response<http::string_body> result{http::status::ok, req.version()};
    result.set(http::field::server, "nav6_cpp");
    result.set(http::field::cache_control, "no-store");
    result.set(http::field::content_type, "application/json; charset=utf-8");
    result.set("X-Content-Type-Options", "nosniff");
    result.keep_alive(false);
    try {
    if (req.method() != http::verb::get && req.method() != http::verb::head) {
      result.result(http::status::method_not_allowed);
      result.set(http::field::allow, "GET, HEAD");
      result.body() = "{\"error\":\"read_only\"}";
    } else {
      const std::string target(req.target());
      if (target == "/api/state" || target == "/api/snapshot") result.body() = state(target == "/api/snapshot");
      else if (target == "/api/health") {
        const bool ok = health();
        result.result(ok ? http::status::ok : http::status::service_unavailable);
        result.body() = std::string("{\"process_alive\":true,\"scan_healthy\":") + (ok ? "true" : "false") +
          "}";
      } else {
        auto it = files.find(target);
        if (it == files.end()) {
          result.result(http::status::not_found);
          result.body() = "{\"error\":\"not_found\"}";
        } else {
          result.set(http::field::content_type, it->second.first);
          result.body() = it->second.second;
        }
      }
    }
    } catch(const std::exception &e) {
      result.result(http::status::internal_server_error);
      result.set(http::field::content_type,"application/json; charset=utf-8");
      result.body()="{\"error\":\"state_unavailable\"}";
    }
    result.prepare_payload();
    if (req.method() == http::verb::head) result.body().clear();
    return result;
  }
};
class Session : public std::enable_shared_from_this<Session> {
  beast::tcp_stream stream_;
  beast::flat_buffer buffer_;
  http::request_parser<http::string_body> parser_;
  std::shared_ptr<const Router> router_;
 public:
  Session(tcp::socket socket, std::shared_ptr<const Router> router) : stream_(std::move(socket)), router_(std::move(router)) {
    parser_.body_limit(1024);
    parser_.header_limit(8192);
  }
  void run() {
    stream_.expires_after(std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(router_->config.request_timeout_s)));
    http::async_read(stream_, buffer_, parser_, [self = shared_from_this()](beast::error_code ec, std::size_t) {
      if (ec) return;
      auto response = std::make_shared<http::response<http::string_body>>(self->router_->route(self->parser_.get()));
      self->stream_.expires_after(std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(self->router_->config.request_timeout_s)));
      http::async_write(self->stream_, *response, [self, response](beast::error_code, std::size_t) {
        beast::error_code ignored;
        self->stream_.socket().shutdown(tcp::socket::shutdown_both, ignored);
      });
    });
  }
};
}
struct WebServer::Impl {
  asio::io_context context{1};
  tcp::acceptor acceptor{context};
  std::shared_ptr<Router> router;
  std::thread thread;
  Impl(const Config::Web &config, State state, Health health) : router(std::make_shared<Router>()) {
    router->config = config;
    router->state = std::move(state);
    router->health = std::move(health);
    for (const auto &item : std::map<std::string, std::pair<std::string, std::string>>{
        {"/", {"index.html", "text/html; charset=utf-8"}}, {"/index.html", {"index.html", "text/html; charset=utf-8"}},
        {"/monitor.js", {"monitor.js", "text/javascript; charset=utf-8"}}, {"/monitor.css", {"monitor.css", "text/css; charset=utf-8"}}}) {
      std::ifstream input(config.static_root + "/" + item.second.first, std::ios::binary);
      if (!input) throw std::runtime_error("缺少网页文件: " + config.static_root + "/" + item.second.first);
      std::ostringstream text;
      text << input.rdbuf();
      router->files.emplace(item.first, std::make_pair(item.second.second, text.str()));
    }
    const tcp::endpoint endpoint{asio::ip::make_address(config.bind_address), config.port};
    acceptor.open(endpoint.protocol());
    acceptor.set_option(asio::socket_base::reuse_address(true));
    acceptor.bind(endpoint);
    acceptor.listen();
    accept();
    thread = std::thread([this] { context.run(); });
  }
  void accept() {
    acceptor.async_accept([this](beast::error_code ec, tcp::socket socket) {
      if (!ec) std::make_shared<Session>(std::move(socket), router)->run();
      if (acceptor.is_open()) accept();
    });
  }
  ~Impl() {
    context.stop();
    if (thread.joinable()) thread.join();
  }
};
WebServer::WebServer(const Config::Web &config, State state, Health health) {
  if (config.enabled) impl_ = std::make_unique<Impl>(config, std::move(state), std::move(health));
}
WebServer::~WebServer() = default;
}
