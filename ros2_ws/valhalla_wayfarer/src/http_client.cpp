#include "http_client.hpp"
#include <stdexcept>

size_t HttpClient::WriteCallback(void *contents, size_t size, size_t nmemb, std::string *output)
{
    size_t total_size = size * nmemb;
    output->append((char *)contents, total_size);
    return total_size;
}

HttpClient::HttpClient()
{
    curl_global_init(CURL_GLOBAL_ALL);

    this->curl_ = curl_easy_init();
    if (!this->curl_)
    {
        throw std::runtime_error("Failed to initialize libcurl");
    }

    curl_easy_setopt(this->curl_, CURLOPT_TCP_KEEPALIVE, 1L);
    curl_easy_setopt(this->curl_, CURLOPT_TCP_KEEPIDLE, 60L);
    curl_easy_setopt(this->curl_, CURLOPT_TCP_KEEPINTVL, 10L);
}

HttpClient::~HttpClient()
{
    if (this->curl_)
    {
        curl_easy_cleanup(this->curl_);
    }
    curl_global_cleanup();
}

std::string HttpClient::post(const std::string &url, const std::string &data)
{
    std::lock_guard<std::mutex> lock(this->mutex_);
    std::string response;
    curl_easy_setopt(this->curl_, CURLOPT_URL, url.c_str());
    curl_easy_setopt(this->curl_, CURLOPT_POSTFIELDS, data.c_str());
    curl_easy_setopt(this->curl_, CURLOPT_WRITEFUNCTION, this->WriteCallback);
    curl_easy_setopt(this->curl_, CURLOPT_WRITEDATA, &response);
    CURLcode res = curl_easy_perform(this->curl_);
    if (res != CURLE_OK)
    {
        throw std::runtime_error("HTTP reqeust failed: " + std::string(curl_easy_strerror(res)));
    }

    return response;
}