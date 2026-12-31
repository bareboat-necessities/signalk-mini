// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include <chrono>
#include <curl/curl.h>
#include <vector>
#include "signalk_input.hpp"

namespace signalk_mini {

struct SignalKEndpoint {
    std::string discovery; // e.g. https://boat.example/signalk
    std::string api, stream; // alternatively supply both URLs directly
    std::string bearer_token;
    std::vector<std::string> paths{"*"};
    long timeout_ms = 5000;
    uint64_t retry_us = 1000000;
    size_t max_message = 4 * 1024 * 1024;
};

// Owner-thread state machine. Keep CONNECT_ONLY handles on the multi
// handle until the WebSocket is closed (required by libcurl).
template<class Real>
class SignalKClient {
public:
    SignalKClient(SignalKInput<Real>& input, const SignalKEndpoint& endpoint)
        : input_(input), endpoint_(endpoint) {}
    SignalKClient(const SignalKClient&) = delete;
    SignalKClient& operator=(const SignalKClient&) = delete;
    ~SignalKClient() { cancel(); }

    void cancel() {
        if (stage_ == Stage::Cancelled) return;
        close();
        stage_ = Stage::Cancelled;
        input_.disconnected(monotonic());
    }

    bool connected() const { return stage_ == Stage::Streaming; }
    uint64_t failures() const { return failures_; }
    void poll() {
        if (stage_ == Stage::Cancelled) return;
        if (stage_ == Stage::Idle) {
            if (monotonic() < next_) return;
            if (!start()) { retry(); return; }
        }
        if (!connected()) {
            int running = 0, remaining = 0;
            if (curl_multi_perform(multi_, &running) != CURLM_OK) { retry(); return; }
            auto* msg = curl_multi_info_read(multi_, &remaining);
            if (!msg) return;
            if (msg->msg != CURLMSG_DONE || msg->data.result != CURLE_OK || !advance()) retry();
            return;
        }
        for (unsigned i = 0; i < 32; ++i) {
            char bytes[8192];
            size_t n = 0;
            const curl_ws_frame* frame = nullptr;
            const auto result = curl_ws_recv(handle_, bytes, sizeof(bytes), &n, &frame);
            if (result == CURLE_AGAIN) return;
            if (result != CURLE_OK || !frame || (frame->flags & CURLWS_CLOSE)) { retry(); return; }
            if (frame->flags & (CURLWS_PING | CURLWS_PONG)) continue;
            if ((frame->flags & CURLWS_BINARY) || message_.size() + n > endpoint_.max_message) { retry(); return; }
            message_.append(bytes,n);
            if (!frame->bytesleft && !(frame->flags & CURLWS_CONT)) {
                if (!input_.delta(message_, monotonic(), utc())) { retry(); return; }
                message_.clear();
            }
        }
    }

private:
    SignalKInput<Real>& input_;
    SignalKEndpoint endpoint_;
    enum class Stage { Idle, Discovery, Rest, Upgrade, Streaming, Cancelled };
    Stage stage_ = Stage::Idle;
    CURLM* multi_ = nullptr;
    CURL* handle_ = nullptr;
    std::string api_, stream_;
    std::string message_;
    uint64_t failures_ = 0, next_ = 0;

    static uint64_t monotonic() {
        using namespace std::chrono;
        return duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count();
    }
    static int64_t utc() {
        using namespace std::chrono;
        return duration_cast<microseconds>(system_clock::now().time_since_epoch()).count();
    }
    void close() {
        if (handle_) {
            curl_multi_remove_handle(multi_, handle_);
            curl_easy_cleanup(handle_);
            handle_ = nullptr;
        }
        if (multi_) curl_multi_cleanup(multi_);
        multi_ = nullptr;
        stage_ = Stage::Idle;
        message_.clear();
    }
    void retry() {
        close();
        ++failures_;
        const auto delay = endpoint_.retry_us;
        next_ = monotonic() + (delay < 10000 ? 10000 : delay > 60000000 ? 60000000 : delay);
        input_.disconnected(monotonic());
    }
    static size_t receive(char* bytes, size_t size, size_t count, void* data) {
        auto& client = *static_cast<SignalKClient*>(data);
        const size_t n = size * count;
        if (n > client.endpoint_.max_message - client.message_.size()) return 0;
        client.message_.append(bytes,n);
        return n;
    }
    void configure(CURL* handle, const std::string& url) {
        curl_easy_setopt(handle, CURLOPT_URL, url.c_str());
        curl_easy_setopt(handle, CURLOPT_NOSIGNAL, 1L);
        // Closing a request must not join a still-blocked system resolver.
        curl_easy_setopt(handle, CURLOPT_QUICK_EXIT, 1L);
        curl_easy_setopt(handle, CURLOPT_TIMEOUT_MS, endpoint_.timeout_ms);
        if (!endpoint_.bearer_token.empty()) {
            curl_easy_setopt(handle, CURLOPT_HTTPAUTH, static_cast<long>(CURLAUTH_BEARER));
            curl_easy_setopt(handle, CURLOPT_XOAUTH2_BEARER, endpoint_.bearer_token.c_str());
        }
    }
    bool request(Stage stage, const std::string& url) {
        if (stage == Stage::Upgrade) {
            if (url.find("ws://") != 0 && url.find("wss://") != 0) return false;
        } else if (url.find("https://") != 0 && url.find("http://") != 0) return false;
        message_.clear();
        stage_ = stage;
        handle_ = curl_easy_init();
        if (!handle_) return false;
        configure(handle_, url);
        curl_easy_setopt(handle_, CURLOPT_WRITEFUNCTION, &receive);
        curl_easy_setopt(handle_, CURLOPT_WRITEDATA, this);
        if (stage == Stage::Upgrade) curl_easy_setopt(handle_, CURLOPT_CONNECT_ONLY, 2L);
        return curl_multi_add_handle(multi_, handle_) == CURLM_OK;
    }
    bool start() {
        if (endpoint_.timeout_ms <= 0 || endpoint_.bearer_token.find_first_of("\r\n") != std::string::npos)
            return false;
        const auto* version = curl_version_info(CURLVERSION_NOW);
        if (!version || version->version_num < 0x080e00 || !(version->features & CURL_VERSION_ASYNCHDNS))
            return false;
        bool ws = false;
        for (auto p = version->protocols; p && *p; ++p)
            if (strcmp(*p, "ws") == 0) ws = true;
        if (!ws) return false;
        multi_ = curl_multi_init();
        if (!multi_) return false;
        api_ = endpoint_.api;
        stream_ = endpoint_.stream;
        return endpoint_.discovery.empty() ? request(Stage::Rest, api_) : request(Stage::Discovery, endpoint_.discovery);
    }
    bool advance() {
        if (stage_ == Stage::Upgrade) {
            message_.clear();
            JsonDocument request;
            request["context"] = "vessels.*";
            auto paths = request["subscribe"].to<JsonArray>();
            for (const auto& path : endpoint_.paths) paths.add<JsonObject>()["path"] = path;
            std::string text;
            serializeJson(request, text);
            size_t sent = 0;
            if (curl_ws_send(handle_, text.data(), text.size(), &sent, 0, CURLWS_TEXT) != CURLE_OK ||
                sent != text.size()) return false;
            stage_ = Stage::Streaming;
            return true;
        }
        long code = 0;
        curl_easy_getinfo(handle_, CURLINFO_RESPONSE_CODE, &code);
        if (code != 200 || curl_multi_remove_handle(multi_, handle_) != CURLM_OK) return false;
        curl_easy_cleanup(handle_);
        handle_ = nullptr;
        if (stage_ == Stage::Discovery) {
            JsonDocument root;
            if (deserializeJson(root, message_)) return false;
            const JsonObjectConst v1 = root["endpoints"]["v1"].as<JsonObjectConst>();
            if (v1["signalk-http"].is<const char*>()) api_ = v1["signalk-http"].as<const char*>();
            if (v1["signalk-ws"].is<const char*>()) stream_ = v1["signalk-ws"].as<const char*>();
            // Discovery must not redirect credentials or downgrade TLS.
            const auto end = endpoint_.discovery.find('/', endpoint_.discovery.find("://")+3);
            const auto origin = endpoint_.discovery.substr(0,end) + "/";
            if (api_.find(origin) != 0 || stream_.find("ws" + origin.substr(4)) != 0) return false;
            return request(Stage::Rest, api_);
        }
        if (!input_.initial(message_, monotonic(), utc())) return false;
        stream_ += stream_.find('?') == std::string::npos ? "?subscribe=none" : "&subscribe=none";
        return request(Stage::Upgrade, stream_);
    }
};
} // namespace signalk_mini
