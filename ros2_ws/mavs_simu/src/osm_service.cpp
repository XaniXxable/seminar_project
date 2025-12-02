#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.h>
#include <sensor_msgs/msg/nav_sat_fix.h>
#include <opencv4/opencv2/opencv.hpp>
#include <cv_bridge/cv_bridge.h>

#include <curl/curl.h>
#include <string>
#include <vector>
#include <cmath>

#include "mavs_simu/srv/trace_attributes.hpp"

class TraceServiceNode : public rclcpp::Node
{
public:
    TraceServiceNode() : Node("trace_service_node"), headers_(nullptr)
    {
        curl_global_init(CURL_GLOBAL_ALL);
        this->curl_ = curl_easy_init();
        this->osm_url = this->declare_parameter<std::string>("osm_url",
                                                             "http://127.0.0.1:8002/trace_attributes");

        char *url = nullptr;
        curl_easy_setopt(this->curl_, CURLOPT_URL, this->osm_url.c_str());

        curl_easy_getinfo(this->curl_, CURLINFO_EFFECTIVE_URL, &url);
        RCLCPP_INFO(this->get_logger(), "CURL using URL: %s", url);

        this->headers_ = curl_slist_append(nullptr, "Content-Type: application/json");
        curl_easy_setopt(this->curl_, CURLOPT_HTTPHEADER, headers_);
        curl_easy_setopt(this->curl_, CURLOPT_WRITEFUNCTION, WriteCallback);

        this->service_ = this->create_service<mavs_simu::srv::TraceAttributes>(
            "trace_attributes",
            std::bind(
                &TraceServiceNode::fetch_trace,
                this,
                std::placeholders::_1,
                std::placeholders::_2));

        RCLCPP_INFO(this->get_logger(), "OSM service started.");
    }

    ~TraceServiceNode()
    {
        curl_slist_free_all(this->headers_);
        curl_easy_cleanup(this->curl_);
        curl_global_cleanup();
    }

private:
    void fetch_trace(const std::shared_ptr<mavs_simu::srv::TraceAttributes::Request> req,
                     std::shared_ptr<mavs_simu::srv::TraceAttributes::Response> res)
    {
        std::string json_payload = this->buildJson(req->lat1, req->lon1, req->lat2, req->lon2);
        auto curl = curl_easy_init();
        if (!curl)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to initialize curl\n");
        }

        // ----- Prepare response buffer -----
        std::string response_body;
        response_body.reserve(8192);

        // ----- Configure curl for this request -----
        curl_easy_setopt(this->curl_, CURLOPT_POSTFIELDS, json_payload.c_str());
        curl_easy_setopt(this->curl_, CURLOPT_POSTFIELDSIZE_LARGE, json_payload.size());
        curl_easy_setopt(this->curl_, CURLOPT_WRITEDATA, &response_body);

        auto rc = curl_easy_perform(this->curl_);
        if (rc != CURLE_OK)
        {
            res->result_json = std::string("curl error: ") + curl_easy_strerror(rc);
            return;
        }
        res->result_json = response_body;
        return;
    }

    std::string buildJson(double lat1, double lon1, double lat2, double lon2)
    {
        std::string json = R"({
        "shape": [
            { "lat": LAT1, "lon": LON1 },
            { "lat": LAT2, "lon": LON2 }
        ],
        "costing": "auto",
        "shape_match": "map_snap",
        "filters": {
            "attributes": [
                    "edge.way_id",
                    "edge.names",
                    "edge.speed",
                    "edge.lane_count",
                    "edge.surface",
                    "shape"
                ]
            }
        })";

        auto replace = [&](const std::string &from, double value)
        {
            size_t pos = json.find(from);
            json.replace(pos, from.length(), std::to_string(value));
        };

        replace("LAT1", lat1);
        replace("LON1", lon1);
        replace("LAT2", lat2);
        replace("LON2", lon2);

        return json;
    }

    static size_t WriteCallback(void *contents, size_t size, size_t nmemb, void *userp)
    {
        size_t totalSize = size * nmemb;
        std::string *response = static_cast<std::string *>(userp);
        response->append(static_cast<char *>(contents), totalSize);
        return totalSize;
    }

private:
    std::string osm_url;
    rclcpp::Service<mavs_simu::srv::TraceAttributes>::SharedPtr service_;
    struct curl_slist *headers_;
    CURL *curl_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<TraceServiceNode>());
    rclcpp::shutdown();
    return 0;
}