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

// Call from the owner I/O thread. Discovery, initial state and upgrade are
// synchronous with a timeout. Subsequent reads are nonblocking and bounded.
template<class Real>
class SignalKClient {
public:
    SignalKClient(SignalKInput<Real>& input, const SignalKEndpoint& endpoint)
        : input_(input), endpoint_(endpoint) {}
    SignalKClient(const SignalKClient&) = delete;
    SignalKClient& operator=(const SignalKClient&) = delete;
    ~SignalKClient() { close(); }

    bool connected() const { return ws_ != nullptr; }
    uint64_t failures() const { return failures_; }
    void poll() {
        const auto now = monotonic();
        if (!ws_) {
            if (now < next_) return;
            if (!connect()) { retry(); return; }
        }
        for (unsigned i = 0; i < 32; ++i) {
            char bytes[8192];
            size_t n = 0;
            const curl_ws_frame* frame = nullptr;
            const auto result = curl_ws_recv(ws_, bytes, sizeof(bytes), &n, &frame);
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
    CURL* ws_ = nullptr;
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
        if (ws_) curl_easy_cleanup(ws_);
        ws_ = nullptr;
        message_.clear();
    }
    void retry() {
        close();
        ++failures_;
        next_ = monotonic() + endpoint_.retry_us;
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
        curl_easy_setopt(handle, CURLOPT_TIMEOUT_MS, endpoint_.timeout_ms);
        if (!endpoint_.bearer_token.empty()) {
            curl_easy_setopt(handle, CURLOPT_HTTPAUTH, static_cast<long>(CURLAUTH_BEARER));
            curl_easy_setopt(handle, CURLOPT_XOAUTH2_BEARER, endpoint_.bearer_token.c_str());
        }
    }
    bool get(const std::string& url) {
        if (url.find("https://") != 0 && url.find("http://") != 0) return false;
        CURL* http = curl_easy_init();
        if (!http) return false;
        configure(http,url);
        message_.clear();
        curl_easy_setopt(http, CURLOPT_WRITEFUNCTION, &receive);
        curl_easy_setopt(http, CURLOPT_WRITEDATA, this);
        long code = 0;
        const auto result = curl_easy_perform(http);
        curl_easy_getinfo(http, CURLINFO_RESPONSE_CODE, &code);
        curl_easy_cleanup(http);
        return result == CURLE_OK && code == 200;
    }
    bool connect() {
        std::string api = endpoint_.api, stream = endpoint_.stream;
        if (endpoint_.bearer_token.find_first_of("\r\n") != std::string::npos) return false;
        if (!endpoint_.discovery.empty()) {
            if (!get(endpoint_.discovery)) return false;
            JsonDocument root;
            if (deserializeJson(root,message_)) return false;
            const JsonObjectConst v1 = root["endpoints"]["v1"].as<JsonObjectConst>();
            if (v1["signalk-http"].is<const char*>()) api = v1["signalk-http"].as<const char*>();
            if (v1["signalk-ws"].is<const char*>()) stream = v1["signalk-ws"].as<const char*>();
            // Discovery must not redirect credentials or downgrade TLS.
            const auto end = endpoint_.discovery.find('/', endpoint_.discovery.find("://")+3);
            const auto origin = endpoint_.discovery.substr(0,end) + "/";
            if (api.find(origin) != 0 || stream.find("ws" + origin.substr(4)) != 0) return false;
        }
        if ((stream.find("ws://") != 0 && stream.find("wss://") != 0) ||
            !get(api) || !input_.initial(message_,monotonic(),utc())) return false;
        message_.clear();
        ws_ = curl_easy_init();
        if (!ws_) return false;
        stream += stream.find('?') == std::string::npos ? "?subscribe=none" : "&subscribe=none";
        configure(ws_,stream);
        curl_easy_setopt(ws_, CURLOPT_CONNECT_ONLY, 2L);
        if (curl_easy_perform(ws_) != CURLE_OK) return false;
        JsonDocument request;
        request["context"] = "vessels.*";
        auto paths = request["subscribe"].to<JsonArray>();
        for (const auto& path : endpoint_.paths) paths.add<JsonObject>()["path"] = path;
        std::string text;
        serializeJson(request,text);
        size_t sent = 0;
        return curl_ws_send(ws_, text.data(), text.size(), &sent, 0, CURLWS_TEXT) == CURLE_OK && sent == text.size();
    }
};
} // namespace signalk_mini
