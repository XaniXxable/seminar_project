#ifndef HTTP_CLIENT_HPP
#define HTTP_CLIENT_HPP

#include <string>
#include <mutex>
#include <curl/curl.h>

class HttpClient
{
public:
    HttpClient();
    ~HttpClient();
    std::string post(const std::string &url, const std::string &data);

private:
    static size_t WriteCallback(void *contents, size_t size, size_t nmemb, std::string *output);
    CURL *curl_;
    std::mutex mutex_;
};

#endif // HTTP_CLIENT_APP